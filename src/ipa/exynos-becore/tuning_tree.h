/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core tuning trees
 */

#pragma once

#include <stdint.h>
#include <linux/types.h>
#include <string>
#include <utility>
#include <vector>

#include <libcamera/base/log.h>
#include <libcamera/base/span.h>

#include "libcamera/internal/yaml_parser.h"

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DECLARE_CATEGORY(ExynosBECoreTuningTree)

/*
 * A shipped tuning tree, as the grid that crosses the kernel boundary.
 *
 * Four of BE-core's block types take their per-frame values this way, and the
 * vendor's own mechanism is the same for all of them:
 * `apcamera::InterpolateTree` walks a tree keyed on one scalar per level,
 * binary-searches each level for the bracketing pair, blends the two leaves
 * field by field and recurses. So a block's per-frame values are a multilinear
 * interpolation over a small grid, not a lookup.
 *
 * Two things about the shape are worth stating because they are what make this
 * a grid rather than a tree.
 *
 * **A node is a range, and the gap between two of them is where the blend
 * happens.** A value inside a node's range takes that node; a value in the gap
 * takes a linear blend of the two either side; either end clamps. The nodes
 * are typically 1% wide with octaves between them, so all but a hair of the
 * axis is blend.
 *
 * **The leaves carry every value of the block, not just the ones that move.**
 * The vendor's `static_param` is not interpolated and is not contiguous in any
 * of these structs -- YUVNR's holds 26 of 194 values including two whole
 * arrays -- so splitting it out would not generalise. The generator's `--check`
 * is what says those values are identical in every leaf.
 */
class TuningTree
{
public:
	/*
	 * `axes` is what the algorithm will pass to interpolate(), in order,
	 * and the file has to name exactly those and in that order: an axis
	 * silently read as another is a picture tuned for the wrong scene.
	 */
	int parse(const char *what, const ValueNode &data,
		  Span<const char *const> axes, size_t values);

	void interpolate(Span<const double> position, __s32 *out) const;

	bool empty() const { return nodes_.empty(); }
	size_t values() const { return values_; }
	std::string describe() const;

private:
	struct Axis {
		std::string key;
		std::vector<std::pair<double, double>> ranges;
	};

	/* (low node, high node, blend) for one value on one axis. */
	struct Position {
		size_t low;
		size_t high;
		double weight;
	};

	Position locate(const Axis &axis, double value) const;

	std::vector<Axis> axes_;
	std::vector<std::vector<int32_t>> nodes_;
	size_t values_ = 0;
};

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
