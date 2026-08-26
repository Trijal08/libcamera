/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core local tone mapping
 */

#pragma once

#include <array>
#include <optional>

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

using ToneAdjust = std::array<uint16_t, EXYNOS_BECORE_LTM_TONE_ADJUST_POINTS>;

namespace algorithms {

class Ltm : public Algorithm
{
public:
	Ltm();
	~Ltm() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     ExynosBECoreParams *params) override;

private:
	std::optional<ToneAdjust> curve_;
	bool enabled_ = true;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
