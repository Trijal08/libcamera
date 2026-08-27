/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core tree-driven blocks
 */

#pragma once

#include <stdlib.h>
#include <vector>

#include <libcamera/base/log.h>

#include "../tuning_tree.h"
#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

namespace algorithms {

/*
 * What the four tree-driven blocks have in common, which is everything except
 * which block they fill and what they index it by.
 *
 * The vendor drives these four the same way -- a shipped tuning tree
 * interpolated per frame against a handful of scalars a 3A loop already has --
 * so they share the walk, the tuning-file parse, the size check against the
 * UAPI struct and the bring-up switch. What a subclass supplies is its axes,
 * the values it reads them from, and the two lines that reach for its block.
 */
class TreeAlgorithm : public Algorithm
{
public:
	TreeAlgorithm(const char *name, const char *env,
		      Span<const char *const> axes, size_t values)
		: name_(name), axes_(axes), values_(values)
	{
		/* Every block here lives in the back end's buffer, and a raw
		 * stream has none. */
		backEndOnly_ = true;

		/*
		 * A bring-up switch, and the only way to measure what a block
		 * is worth: with it set nothing is sent and the driver's own
		 * default shows through.
		 */
		enabled_ = !getenv(env);
	}

	int init([[maybe_unused]] IPAContext &context,
		 const ValueNode &tuningData) override
	{
		int ret = tree_.parse(name_, tuningData, axes_, values_);
		if (ret)
			return ret;

		LOG(ExynosBECoreTuningTree, Info)
			<< name_ << ": " << tree_.describe()
			<< (enabled_ ? "" : ", switched off by the environment");

		return 0;
	}

protected:
	/* Where this frame sits on the tree, in the axes' own units. */
	virtual std::vector<double> position(IPAContext &context,
					     IPAFrameContext &frameContext) = 0;

	bool active() const { return enabled_ && !tree_.empty(); }

	TuningTree tree_;

private:
	const char *name_;
	Span<const char *const> axes_;
	size_t values_;
	bool enabled_ = true;
};

/*
 * How many __s32 a block carries behind its header.
 *
 * Every one of these structs is a flat sequence with no padding in it, which
 * is what lets the tuning file carry a leaf as a list of numbers and what the
 * kernel's own generated encode tables assert from the other side. A member
 * whose type brought alignment with it stops compiling at the static_assert
 * each user writes beside this.
 */
template<typename T>
constexpr size_t blockValues()
{
	return (sizeof(T) - sizeof(struct v4l2_isp_params_block_header)) /
	       sizeof(__s32);
}

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
