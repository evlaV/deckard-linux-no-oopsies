// SPDX-License-Identifier: GPL-2.0
/*
 * Basic driver to enable power and clock to Efinix valve FPGA.
 * QSPI interactions are handled via user space application
 *
 *  Copyright (C) Valve Corporation
 */
#include <linux/io.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/pm.h>
#include <linux/fpga/fpga-mgr.h>
#include <linux/of_device.h>
#include <linux/gpio/consumer.h>
#include <linux/clk.h>
#include <linux/kstrtox.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/regulator/of_regulator.h>

/**
 * struct valve_fpga - driver state
 * @clk: FPGA input clock
 * @pwren_gpio: FPGA power enable, set right after @v1v1
 * @v1v1: 1.1V supply
 * @lock: serializes power changes and protects @enabled
 * @enabled: true while the driver holds its clock and regulator references
 */
struct valve_fpga {
	struct clk *clk;
	struct gpio_desc *pwren_gpio;
	struct regulator *v1v1;
	struct mutex lock;
	bool enabled;
};

static int valve_fpga_power_on(struct valve_fpga *valve)
{
	int ret;

	ret = regulator_enable(valve->v1v1);
	if (ret)
		return ret;

	/* pwren must follow the 1.1V supply within 10 ms */
	gpiod_set_value(valve->pwren_gpio, 1);

	ret = clk_prepare_enable(valve->clk);
	if (ret)
		goto out_power_off;

	return 0;

out_power_off:
	regulator_disable(valve->v1v1);
	gpiod_set_value(valve->pwren_gpio, 0);
	return ret;
}

static int valve_fpga_power_off(struct valve_fpga *valve)
{
	int ret;

	clk_disable_unprepare(valve->clk);

	ret = regulator_disable(valve->v1v1);
	if (ret) {
		/* Still powered: take the clock back so the state stays "on" */
		clk_prepare_enable(valve->clk);
		return ret;
	}

	gpiod_set_value(valve->pwren_gpio, 0);

	return 0;
}

/*
 * Regulator and clock enables are reference counted, so only touch them when
 * the requested state differs from the current one.
 */
static int valve_fpga_set_power(struct valve_fpga *valve, bool enable)
{
	int ret = 0;

	mutex_lock(&valve->lock);
	if (enable != valve->enabled) {
		ret = enable ? valve_fpga_power_on(valve) :
			       valve_fpga_power_off(valve);
		if (!ret)
			valve->enabled = enable;
	}
	mutex_unlock(&valve->lock);

	return ret;
}

static ssize_t 
enable_show(struct device *dev, struct device_attribute *attr,
    char *buf)
{
    struct valve_fpga *valve = dev_get_drvdata(dev);
	buf[0] = gpiod_get_value(valve->pwren_gpio) + '0';
	buf[1] = '\n';
	return 2;
}

static ssize_t
enable_store(struct device *dev, struct device_attribute *attr,
	  const char *buf, size_t count)
{
	struct valve_fpga *valve = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	ret = valve_fpga_set_power(valve, enable);
	if (ret) {
		dev_err(dev, "failed to power %s: %d\n",
			enable ? "on" : "off", ret);
		return ret;
	}

	return count;
}
static DEVICE_ATTR_RW(enable);

static struct attribute *valve_attrs[] = {
    &dev_attr_enable.attr,
	NULL,
};

static const struct attribute_group valve_attr_group = {
	.name = "valve",
    .attrs = valve_attrs,
};

static int valve_fpga_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
    struct valve_fpga *valve;
    int ret;

	valve = devm_kzalloc(&pdev->dev, sizeof(*valve), GFP_KERNEL);
    if (!valve){
        return -ENOMEM;
    }

	mutex_init(&valve->lock);

	valve->pwren_gpio = devm_gpiod_get(dev, "pwren", GPIOD_OUT_LOW);
	if (IS_ERR(valve->pwren_gpio)) {
		dev_err(dev, "cannot get power enable gpio %ld\n",
			PTR_ERR(valve->pwren_gpio));
		return PTR_ERR(valve->pwren_gpio);
	};

    valve->clk = devm_clk_get(&pdev->dev, "fpga_clk");
	if (IS_ERR(valve->clk)) {
        dev_err(dev, "cannot get clock %ld\n", PTR_ERR(valve->clk));
		return PTR_ERR(valve->clk);
	}

	valve->v1v1 = devm_regulator_get(dev, "v1v1");
	if (IS_ERR(valve->v1v1))
		return PTR_ERR(valve->v1v1);

    dev_set_drvdata(dev, valve);

    ret = sysfs_create_group(&pdev->dev.kobj, &valve_attr_group);
    if (ret < 0) {
        dev_err(&pdev->dev, "failed to create valve sysfs files\n");
        return ret;
    }

    printk("valve,fpga probe done\n");

    return 0;
}

static void valve_fpga_remove(struct platform_device *pdev)
{
	struct valve_fpga *valve = platform_get_drvdata(pdev);
	int ret;

	sysfs_remove_group(&pdev->dev.kobj, &valve_attr_group);

	ret = valve_fpga_set_power(valve, false);
	if (ret)
		dev_err(&pdev->dev, "failed to power off: %d\n", ret);
}

static const struct of_device_id valve_fpga_of_match[] = {
	{ .compatible = "valve,fpga", },
	{},
};

MODULE_DEVICE_TABLE(of, valve_fpga_of_match);

static struct platform_driver valve_fpga_driver = {
	.probe = valve_fpga_probe,
	.remove = valve_fpga_remove,
	.driver = {
		.name	= "valve_fpga_pwr",
		.of_match_table = of_match_ptr(valve_fpga_of_match),
	},
};

module_platform_driver(valve_fpga_driver);

MODULE_DESCRIPTION("Valve FPGA Power and clock");
MODULE_LICENSE("GPL v2");
