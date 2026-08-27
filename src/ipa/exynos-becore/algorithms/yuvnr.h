/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core noise reduction
 */

#pragma once

#include "tree.h"

namespace libcamera {

namespace ipa::exynos_becore {

namespace algorithms {

constexpr size_t kYuvnrValues =
	blockValues<struct exynos_becore_params_yuvnr>();

static_assert(sizeof(struct exynos_becore_params_yuvnr) ==
	      sizeof(struct v4l2_isp_params_block_header) +
	      kYuvnrValues * sizeof(__s32));

class Yuvnr : public TreeAlgorithm
{
public:
	Yuvnr();
	~Yuvnr() = default;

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
