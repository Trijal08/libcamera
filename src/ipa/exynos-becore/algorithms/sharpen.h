/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core sharpening
 */

#pragma once

#include <stddef.h>
#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

/*
 * The block behind its header is a flat sequence of __s32 with no padding
 * anywhere in it, which is what lets the tuning file carry it as a list of
 * numbers. The kernel's generated encode table asserts the same thing; this is
 * the other end of that claim, and a member whose type brought alignment with
 * it stops compiling here rather than shifting a picture.
 */
constexpr size_t kSharpenValues =
	(sizeof(struct exynos_becore_params_sharpen) -
	 sizeof(struct v4l2_isp_params_block_header)) / sizeof(__s32);

static_assert(sizeof(struct exynos_becore_params_sharpen) ==
	      sizeof(struct v4l2_isp_params_block_header) +
	      kSharpenValues * sizeof(__s32));

/*
 * How many of them are the tuning's `static_param`, which the vendor's
 * interpolator never touches. Named by the first member that is not one, so
 * that adding an enable moves this without anyone remembering to.
 */
constexpr size_t kSharpenEnables =
	(offsetof(struct exynos_becore_params_sharpen, edge_index_dir_multiplier) -
	 offsetof(struct exynos_becore_params_sharpen, enable_low_power)) /
	sizeof(__s32);

constexpr size_t kSharpenDynamic = kSharpenValues - kSharpenEnables;

namespace algorithms {

class Sharpen : public Algorithm
{
public:
	Sharpen();
	~Sharpen() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     ExynosBECoreParams *params) override;

private:
	/*
	 * One node of the shipped tuning tree's gain axis. A node is a *range*
	 * rather than a point, and the gap between two of them is where the
	 * interpolation happens -- the vendor's own `InterpolateTree` walks it
	 * that way, and the ranges here are 1% wide with octaves between them.
	 */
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
