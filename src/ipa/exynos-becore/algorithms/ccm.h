/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core colour correction
 */

#pragma once

#include <array>
#include <optional>
#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

/*
 * The vendor's colour correction table: brightness bands, each holding colour
 * temperature regions, each holding one 3x3 matrix whose rows sum to 1.
 *
 * Both axes overlap and both are stored from the bottom up, which is what the
 * search relies on and what parsing checks.
 */
struct Region {
	int32_t low;
	int32_t high;
	std::array<float, EXYNOS_BECORE_CCM_COEFFICIENTS> matrix;
};

struct Band {
	int32_t low;
	int32_t high;
	std::vector<Region> regions;
};

namespace algorithms {

class Ccm : public Algorithm
{
public:
	Ccm();
	~Ccm() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     ExynosBECoreParams *params) override;
	void collectMetadata(IPAContext &context,
			     const IPAFrameContext &frameContext,
			     ControlList &metadata) override;

private:
	double brightnessValue(const IPAContext &context,
			       const IPAFrameContext &frameContext) const;
	Matrix select(double bv, double cct) const;

	std::vector<Band> bands_;
	std::optional<Matrix> override_;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
