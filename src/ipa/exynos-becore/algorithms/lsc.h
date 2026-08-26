/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro front end lens shading correction
 */

#pragma once

#include <array>
#include <optional>

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

constexpr unsigned int kShadingRowValues =
	EXYNOS_ISPFE_LSC_COLUMNS * EXYNOS_ISPFE_WB_GAINS;

using ShadingGrid = std::array<uint16_t,
			       EXYNOS_ISPFE_LSC_ROWS * kShadingRowValues>;

namespace algorithms {

class Lsc : public Algorithm
{
public:
	Lsc() = default;
	~Lsc() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     ExynosBECoreParams *params) override;

private:
	std::optional<ShadingGrid> grid_;
	bool sent_ = false;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
