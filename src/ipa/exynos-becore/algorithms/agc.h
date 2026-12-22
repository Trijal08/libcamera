/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core auto exposure
 */

#pragma once

#include <vector>

#include <libcamera/control_ids.h>

#include <libcamera/base/utils.h>

#include <libipa/agc_mean_luminance.h>
#include <libipa/histogram.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

namespace algorithms {

class Agc : public Algorithm, public AgcMeanLuminance
{
public:
	Agc() = default;
	~Agc() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     ExynosBECoreParams *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const exynos_ispfe_stats_buffer *stats,
		     ControlList &metadata) override;
	void collectMetadata(IPAContext &context,
			     const IPAFrameContext &frameContext,
			     ControlList &metadata) override;

private:
	double estimateLuminance(const double gain) const;

	bool meter(const exynos_ispfe_stats_ae &ae);
	void buildWeights(unsigned int rows, unsigned int columns) const;
	void registerControls(IPAContext &context) const;
	void setFrameLimits(IPAContext &context, utils::Duration minDuration,
			    utils::Duration maxDuration);

	/*
	 * The per-region luma of the frame the statistics describe, in grid
	 * units, and the weight of each. estimateLuminance() is the only reader
	 * and it is asked repeatedly with different gains, so both are held
	 * rather than recomputed.
	 *
	 * `metered_` says which of them is a measurement at all. A region the
	 * hardware counted no sample in has no luma, and averaging it in as
	 * zero is averaging in a black region that was never seen.
	 */
	std::vector<double> means_;
	std::vector<bool> metered_;
	mutable std::vector<double> weights_;
	mutable unsigned int weightRows_ = 0;
	mutable unsigned int weightColumns_ = 0;
	mutable int32_t weightMode_ = -1;

	utils::Duration flickerFloor(IPAContext &context,
				     const IPAFrameContext &frameContext,
				     utils::Duration exposureTime,
				     double &analogueGain) const;

	int32_t mode_ = controls::AeMeteringModeMatrix;
	double fullScale_ = 32727.0;
	bool enabled_ = true;

	double shadowRatio(const IPAContext &context,
			   const IPAFrameContext &frameContext);
	/* See the tuning file: what the shadows are, where they should sit. */
	double shadowQuantile_ = 0.25;
	double shadowTarget_ = 0.208;
	double shadowExponent_ = 0.433;
	double shadowMaxRatio_ = 8.0;
	double shadowDamping_ = 0.75;
	double longRatio_ = 1.0;

	/*
	 * The flicker period this camera starts with, and whether it starts
	 * avoiding it. Both are the tuning file's, because the mains frequency
	 * is a property of where the phone is rather than of the sensor -- so
	 * the default is FlickerOff and an application that knows says so.
	 */
	int32_t flickerMode_ = controls::AeFlickerModeOff;
	utils::Duration flickerPeriod_;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
