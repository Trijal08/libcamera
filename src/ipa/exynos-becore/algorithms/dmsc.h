/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core demosaic
 */

#pragma once

#include <stddef.h>
#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

/*
 * The block behind its header is a flat sequence of __s32 with no padding, the
 * same shape as the sharpener's and asserted the same way -- a member whose
 * type brought alignment with it stops compiling here rather than shifting a
 * picture.
 */
constexpr size_t kDmscValues =
	(sizeof(struct exynos_becore_params_dmsc) -
	 sizeof(struct v4l2_isp_params_block_header)) / sizeof(__s32);

static_assert(sizeof(struct exynos_becore_params_dmsc) ==
	      sizeof(struct v4l2_isp_params_block_header) +
	      kDmscValues * sizeof(__s32));

/* The two switches, named by the first member that is not one. */
constexpr size_t kDmscEnables =
	(offsetof(struct exynos_becore_params_dmsc, hpf_power) -
	 offsetof(struct exynos_becore_params_dmsc, enable)) / sizeof(__s32);

constexpr size_t kDmscDynamic = kDmscValues - kDmscEnables;

namespace algorithms {

class Dmsc : public Algorithm
{
public:
	Dmsc();
	~Dmsc() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     ExynosBECoreParams *params) override;

private:
	struct Node {
		double low;
		double high;
		std::vector<int32_t> values;
	};

	std::vector<Node> nodes_;
	std::vector<int32_t> enables_;
	bool enabled_ = true;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
