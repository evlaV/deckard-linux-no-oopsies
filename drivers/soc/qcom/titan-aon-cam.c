// SPDX-License-Identifier: GPL-2.0
/*
 * AON camera routing for the ADSP.
 *
 * The camera CPAS_TOP mux selects whether a CSIPHY and its MCLK pin are
 * driven by the main camera subsystem or by the always-on (LPASS) side.
 * The ADSP drives the eye tracking cameras through this mux.
 *
 * The mux lives in the Titan power domain, and reaching it needs the camera
 * clocks, so the domain and the clocks have to be held for as long as the
 * ADSP may use the cameras. This component owns that: the hexagon (ADSP)
 * driver keeps its own device, DT resources and PM hooks, and hands the
 * references over here.
 */

#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/mfd/syscon.h>
#include <linux/minmax.h>
#include <linux/of.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "titan-aon-cam.h"

/*
 * Camera CPAS_TOP mux registers, one per AON camera slot. Each one selects
 * whether the main camera subsystem or the always-on (LPASS) one drives a
 * CSIPHY and its MCLK pin. Indexed by slot number minus one.
 */
static const u32 cpas_top_aon_cam_sel[] = {
	0x1e0, /* AON_CAM1: CSIPHY4, MCLK4 */
	0x1e4, /* AON_CAM2: CSIPHY2, MCLK2 */
};

#define CPAS_TOP_AON_CAM_SEL_PHY BIT(0)
#define CPAS_TOP_AON_CAM_SEL_MCLK BIT(8)
#define CPAS_TOP_AON_CAM_SEL_MASK (CPAS_TOP_AON_CAM_SEL_PHY | \
				   CPAS_TOP_AON_CAM_SEL_MCLK)

/*
 * Clocks needed to access CPAS_TOP. They are only enabled while the ADSP is
 * booted, every other clock of the node stays enabled from probe onwards.
 */
static const char * const titan_aon_cam_clk_names[] = {
	"camnoc_axi",
	"cpas_ahb",
};

/**
 * struct titan_aon_cam - resources to route the AON cameras to the ADSP
 * @dev: the ADSP device, for error messages and managed resources
 * @cpas_top: camera CPAS_TOP syscon, NULL if the ADSP owns no camera
 * @slots: AON camera slots handed to the ADSP, bit n for slot n + 1
 * @pd: Titan top power domain
 * @clks: clocks needed to access @cpas_top, in titan_aon_cam_clk_names order
 * @on: the power domain is held and the clocks are prepared for the ADSP
 * @clks_enabled: the clocks are enabled, false while suspended
 */
struct titan_aon_cam {
	struct device *dev;
	struct regmap *cpas_top;
	unsigned long slots;
	struct device *pd;
	struct clk_bulk_data clks[ARRAY_SIZE(titan_aon_cam_clk_names)];
	bool on;
	bool clks_enabled;
};

static void titan_aon_cam_select_one(struct titan_aon_cam *cam, u32 reg)
{
	struct regmap *cpas_top = cam->cpas_top;
	u32 val;
	int ret;

	ret = regmap_set_bits(cpas_top, reg, CPAS_TOP_AON_CAM_SEL_MASK);
	if (!ret)
		ret = regmap_read(cpas_top, reg, &val);
	if (ret) {
		dev_err(cam->dev,
			"failed to switch AON camera mux 0x%x: %d\n", reg, ret);
		return;
	}

	if ((val & CPAS_TOP_AON_CAM_SEL_MASK) != CPAS_TOP_AON_CAM_SEL_MASK)
		dev_err(cam->dev,
			"AON camera mux 0x%x did not switch: 0x%x\n", reg, val);
}

/* The Titan power domain and the clocks must be on */
static void titan_aon_cam_select(struct titan_aon_cam *cam)
{
	unsigned int i;

	for_each_set_bit(i, &cam->slots, ARRAY_SIZE(cpas_top_aon_cam_sel))
		titan_aon_cam_select_one(cam, cpas_top_aon_cam_sel[i]);
}

/*
 * qcom,aon-cameras lists the AON camera slots (1-based) that the ADSP drives.
 * Slots that are not listed stay with the main camera subsystem.
 */
static int titan_aon_cam_parse_slots(struct device *dev, unsigned long *slots)
{
	u32 ids[ARRAY_SIZE(cpas_top_aon_cam_sel)];
	int i, n;

	*slots = 0;

	n = of_property_count_u32_elems(dev->of_node, "qcom,aon-cameras");
	if (n == -EINVAL)
		return 0;
	if (n <= 0 || n > ARRAY_SIZE(ids))
		return dev_err_probe(dev, -EINVAL,
				     "invalid qcom,aon-cameras: %d entries\n", n);

	of_property_read_u32_array(dev->of_node, "qcom,aon-cameras", ids, n);

	for (i = 0; i < n; i++) {
		if (ids[i] < 1 || ids[i] > ARRAY_SIZE(cpas_top_aon_cam_sel) ||
		    *slots & BIT(ids[i] - 1))
			return dev_err_probe(dev, -EINVAL,
					     "invalid AON camera slot %u\n", ids[i]);
		*slots |= BIT(ids[i] - 1);
	}

	return 0;
}

/*
 * The mux lives in the Titan power domain, so the domain has to stay on for as
 * long as the ADSP may use the cameras, not only while the mux is written.
 */
int titan_aon_cam_enable(struct titan_aon_cam *cam)
{
	int ret;

	if (!cam || !cam->cpas_top)
		return 0;

	ret = pm_runtime_resume_and_get(cam->pd);
	if (ret < 0)
		return ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(cam->clks), cam->clks);
	if (ret)
		goto out_put_pd;

	titan_aon_cam_select(cam);
	cam->clks_enabled = true;
	cam->on = true;

	return 0;

out_put_pd:
	pm_runtime_put(cam->pd);
	return ret;
}

void titan_aon_cam_disable(struct titan_aon_cam *cam)
{
	if (!cam || !cam->on)
		return;

	cam->on = false;
	if (cam->clks_enabled)
		clk_bulk_disable(ARRAY_SIZE(cam->clks), cam->clks);
	cam->clks_enabled = false;
	clk_bulk_unprepare(ARRAY_SIZE(cam->clks), cam->clks);
	pm_runtime_put(cam->pd);
}

void titan_aon_cam_noirq_suspend(struct titan_aon_cam *cam)
{
	if (!cam || !cam->clks_enabled)
		return;

	clk_bulk_disable(ARRAY_SIZE(cam->clks), cam->clks);
	cam->clks_enabled = false;
}

void titan_aon_cam_noirq_resume(struct titan_aon_cam *cam)
{
	int ret;

	if (!cam || !cam->on)
		return;

	ret = clk_bulk_enable(ARRAY_SIZE(cam->clks), cam->clks);
	if (ret) {
		/*
		 * clk_bulk_enable() already disabled what it enabled. Keep the
		 * prepare and the power domain reference taken at boot: the
		 * next resume tries again, and titan_aon_cam_disable() releases
		 * both.
		 */
		dev_err(cam->dev, "failed to restore the AON cameras: %d\n", ret);
	} else {
		cam->clks_enabled = true;
		titan_aon_cam_select(cam);
	}
}

int titan_aon_cam_init(struct device *dev, struct clk_bulk_data *clks,
		       unsigned int *num_clks, struct titan_aon_cam **out)
{
	static const char * const pd_names[] = { "titan_top" };
	const struct dev_pm_domain_attach_data pd_data = {
		.pd_names = pd_names,
		.num_pd_names = ARRAY_SIZE(pd_names),
	};
	struct titan_aon_cam *cam;
	struct dev_pm_domain_list *pds;
	struct regmap *cpas_top;
	unsigned int found = 0;
	unsigned int i, n = 0;
	int ret;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	cam->dev = dev;

	/*
	 * Keep the camera clocks out of the always-on list, whether or not this
	 * board uses them: they would keep Titan powered.
	 */
	for (i = 0; i < *num_clks; i++) {
		ret = clks[i].id ?
		      match_string(titan_aon_cam_clk_names,
				   ARRAY_SIZE(titan_aon_cam_clk_names),
				   clks[i].id) : -EINVAL;
		if (ret >= 0) {
			cam->clks[ret] = clks[i];
			found |= BIT(ret);
		} else {
			/* Only reorders the array, devres still puts every clock */
			swap(clks[n], clks[i]);
			n++;
		}
	}
	*num_clks = n;

	ret = titan_aon_cam_parse_slots(dev, &cam->slots);
	if (ret || !cam->slots) {
		*out = cam;
		return ret;
	}

	if (found != GENMASK(ARRAY_SIZE(titan_aon_cam_clk_names) - 1, 0))
		return dev_err_probe(dev, -EINVAL,
				     "missing AON camera clocks\n");

	/*
	 * CPAS_TOP belongs to the whole camera subsystem, so it is shared
	 * through a syscon rather than claimed here.
	 */
	cpas_top = syscon_regmap_lookup_by_phandle(dev->of_node, "qcom,cpas-top");
	if (IS_ERR(cpas_top))
		return dev_err_probe(dev, PTR_ERR(cpas_top),
				     "failed to get the camera CPAS_TOP\n");

	/*
	 * This also links the domain as a supplier of the DSP, so that it is
	 * back on before the noirq hooks of the DSP run.
	 */
	ret = devm_pm_domain_attach_list(dev, &pd_data, &pds);
	if (ret <= 0)
		return dev_err_probe(dev, ret ? : -ENODEV,
				     "failed to attach the Titan power domain\n");

	cam->pd = pds->pd_devs[0];
	cam->cpas_top = cpas_top;
	*out = cam;

	return 0;
}
