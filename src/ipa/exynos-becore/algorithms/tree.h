/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core tree-driven blocks
 */

#pragma once

#include <stdlib.h>
#include <string>
#include <vector>

#include <libcamera/base/log.h>

#include "../brightness.h"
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
 * UAPI struct and the bring-up switch. What a subclass supplies is the two
 * lines that reach for its block.
 *
 * **Which axes a tree has is the camera's, not the block's.** The vendor tunes
 * each camera separately and gives the same block different axes on different
 * ones: this phone's noise reducer is `SCALER_RATIO` over `GAIN` on the
 * ultrawide and `GAIN` over `BV` on the front camera. So the file names them
 * and this puts a number on each, which is why every one of the three lives
 * here rather than in a subclass.
 */
class TreeAlgorithm : public Algorithm
{
public:
	TreeAlgorithm(const char *name, const char *env, size_t values)
		: name_(name), values_(values)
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
		int ret = tree_.parse(name_, tuningData, kAxes, values_);
		if (ret)
			return ret;

		LOG(ExynosBECoreTuningTree, Info)
			<< name_ << ": " << tree_.describe()
			<< (enabled_ ? "" : ", switched off by the environment");

		return 0;
	}

protected:
	/* Where this frame sits on the tree, in the axes' own units. */
	std::vector<double> position(IPAContext &context,
				     IPAFrameContext &frameContext) const
	{
		std::vector<double> out;
		out.reserve(tree_.keys().size());
		for (const std::string &key : tree_.keys())
			out.push_back(axisValue(key, context, frameContext));
		return out;
	}

	bool active() const { return enabled_ && !tree_.empty(); }

	TuningTree tree_;

private:
	/*
	 * Every scalar a shipped tree is indexed by, and where the loop
	 * already has it. `EXP_RATIO` is not among them: it is 1 on this
	 * single-exposure readout by the vendor's own arithmetic, and the
	 * tuning file has already collapsed it.
	 *
	 * `bv` is in plain stops, which is the colour LUT's encoding of the
	 * same quantity rather than the colour matrices' `(bv + 32) * 32`; the
	 * trees' own nodes run -10 to 20, so it is the LUT's.
	 */
	static constexpr const char *kAxes[] = { "gain", "bv", "scaler_ratio" };

	static double axisValue(const std::string &key, IPAContext &context,
				IPAFrameContext &frameContext)
	{
		if (key == "gain")
			return context.camHelper->gain(frameContext.sensor.gainCode);
		if (key == "bv")
			return brightnessValue(context, frameContext);
		if (key == "scaler_ratio")
			return context.configuration.chain.scalerRatio;

		/*
		 * parse() only accepts kAxes, so this is unreachable -- and it
		 * is here rather than as a fallback because the fallback is
		 * what would silently read a fourth axis as the scaler ratio
		 * the day somebody adds one to the list above.
		 */
		LOG(ExynosBECoreTuningTree, Error)
			<< "no value for tuning axis " << key;
		return 0.0;
	}

	const char *name_;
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
