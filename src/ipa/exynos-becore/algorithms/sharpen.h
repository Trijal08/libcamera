/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core sharpening
 */

#pragma once

#include "tree.h"

namespace libcamera {

namespace ipa::exynos_becore {

namespace algorithms {

constexpr size_t kSharpenValues =
	blockValues<struct exynos_becore_params_sharpen>();

static_assert(sizeof(struct exynos_becore_params_sharpen) ==
	      sizeof(struct v4l2_isp_params_block_header) +
	      kSharpenValues * sizeof(__s32));

class Sharpen : public TreeAlgorithm
{
public:
	Sharpen();
	~Sharpen() = default;

	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     ExynosBECoreParams *params) override;

protected:
	std::vector<double> position(IPAContext &context,
				     IPAFrameContext &frameContext) override;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
