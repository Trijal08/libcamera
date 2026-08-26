/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core auto exposure
 */

#pragma once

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

private:
	double meter(const exynos_ispfe_stats_ae &ae) const;

	double target_ = 0.34;
	double damping_ = 0.35;
	double fullScale_ = 16383.0;
	bool enabled_ = true;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
