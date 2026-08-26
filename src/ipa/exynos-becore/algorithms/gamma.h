/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core output tone curve
 */

#pragma once

#include <array>
#include <optional>

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

using ToneCurve = std::array<std::array<uint16_t, EXYNOS_BECORE_GAMMA_POINTS>,
			     EXYNOS_BECORE_GAMMA_CHANNELS>;

namespace algorithms {

class Gamma : public Algorithm
{
public:
	Gamma();
	~Gamma() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     ExynosBECoreParams *params) override;

private:
	std::optional<ToneCurve> curve_;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
