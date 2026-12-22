/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core auto white balance
 */

#pragma once

#include <optional>
#include <utility>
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

/*
 * A raw R/G and B/G, which is what a point on the locus is and also what one
 * metered region reduces to.  The same type for both is deliberate: the whole
 * estimate is the question of how far one is from the other.
 */
struct Chromaticity {
	double rg;
	double bg;
};

/*
 * How likely each illuminant is at one scene brightness, as a polyline over
 * colour temperature.  This is the half of the estimate that does not come
 * from the picture.
 */
struct Prior {
	double bv;
	std::vector<std::pair<double, double>> likelihood;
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
	int readPriors(const ValueNode &tuningData);
	double project(double rg, double bg) const;
	Chromaticity chromaticityFor(double cct) const;
	double temperatureOf(const WhiteBalanceGains &gains) const;
	WhiteBalanceGains gainsFor(double cct) const;
	bool votes(const Chromaticity &zone) const;
	double colourError(const std::vector<Chromaticity> &zones, double cct) const;
	double priorAt(double bv, double cct) const;
	double search(const std::vector<Chromaticity> &zones, double bv) const;

	std::vector<Illuminant> locus_;
	std::vector<Prior> priors_;
	double damping_ = 0.5;
	/* Where a stream starts without a white balance of its own */
	double startTemperature_ = 5000.0;
	/* The white balance the last stream of this camera ended with */
	std::optional<WhiteBalanceGains> lastGains_;
	/* The first estimate of a stream is taken whole */
	bool settled_ = false;
	double deltaLimit_ = 0.2;
	double priorWeight_ = 1.0;
	double minUsableFraction_ = 0.5;
	double maxDarkFraction_ = 0.1;
	unsigned int minZones_ = 8;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
