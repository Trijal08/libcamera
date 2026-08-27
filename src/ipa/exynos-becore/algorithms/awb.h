/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core auto white balance
 */

#pragma once

#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

/* One calibrated illuminant: the raw chromaticity a neutral surface gives. */
struct Illuminant {
	int32_t cct;
	double rg;
	double bg;
};

namespace algorithms {

class Awb : public Algorithm
{
public:
	Awb() = default;
	~Awb() = default;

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
	double project(double rg, double bg) const;
	double temperatureOf(const WhiteBalanceGains &gains) const;
	WhiteBalanceGains gainsFor(double cct) const;

	std::vector<Illuminant> locus_;
	double damping_ = 0.5;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
