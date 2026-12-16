/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __TITAN_AON_CAM_H__
#define __TITAN_AON_CAM_H__

struct device;
struct clk_bulk_data;
struct titan_aon_cam;

/*
 * Set up the AON camera resources of the device @dev (the ADSP): pull the
 * camera clocks out of @clks in place, shrinking *num_clks, parse
 * qcom,aon-cameras, and attach the Titan power domain as a supplier of @dev,
 * so that it is back on before the noirq hooks of @dev run.
 *
 * Must run before the caller enables its remaining clocks. On success *out
 * is set even if the board routes no camera to the device, in which case the
 * result is inert. Returns a negative errno on failure.
 */
int titan_aon_cam_init(struct device *dev, struct clk_bulk_data *clks,
		       unsigned int *num_clks, struct titan_aon_cam **out);

/* Hold the Titan power domain and the camera clocks, route the mux. */
int titan_aon_cam_enable(struct titan_aon_cam *cam);

/* Release what titan_aon_cam_enable() took; tolerates a no-op enable. */
void titan_aon_cam_disable(struct titan_aon_cam *cam);

/*
 * noirq-safe: gate the camera clocks off. The Titan power domain is still on
 * here, genpd turns it off once all of its users have suspended.
 */
void titan_aon_cam_noirq_suspend(struct titan_aon_cam *cam);

/*
 * noirq-safe: restore the camera clocks and the mux, so that the caller can
 * wake its firmware up afterwards. A failure is reported, but the resume is
 * not aborted.
 */
void titan_aon_cam_noirq_resume(struct titan_aon_cam *cam);

#endif /* __TITAN_AON_CAM_H__ */
