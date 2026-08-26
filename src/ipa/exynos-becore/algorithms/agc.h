/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core auto exposure
 */

#pragma once

#include <vector>

#include <libcamera/control_ids.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

namespace algorithms {

class Agc : public Algorithm
{
public:
	Agc() = default;
	~Agc() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     ExynosBECoreParams *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const exynos_ispfe_stats_buffer *stats,
		     ControlList &metadata) override;

	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;

private:
	double meter(const exynos_ispfe_stats_ae &ae) const;
	void buildWeights(unsigned int rows, unsigned int columns) const;
	void registerControls(IPAContext &context) const;

	/*
	 * A weight per metering region, rebuilt when the mode or the grid
	 * changes. Mutable because metering is logically const and this is a
	 * cache of what the mode means at this grid size.
	 */
	mutable std::vector<double> weights_;
	mutable unsigned int weightRows_ = 0;
	mutable unsigned int weightColumns_ = 0;
	mutable int32_t weightMode_ = -1;

	int32_t mode_ = controls::MeteringMatrix;
	double target_ = 0.34;
	double damping_ = 0.35;
	double fullScale_ = 16383.0;
	bool enabled_ = true;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
