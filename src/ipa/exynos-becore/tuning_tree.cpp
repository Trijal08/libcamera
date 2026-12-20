/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core tuning trees
 */

#include "tuning_tree.h"

#include <algorithm>
#include <errno.h>
#include <sstream>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreTuningTree)

namespace {

/* round(x), ties away from zero -- what the vendor's own translators do. */
int32_t toNearest(double value)
{
	return static_cast<int32_t>(value >= 0.0 ? value + 0.5 : value - 0.5);
}

} /* namespace */

int TuningTree::parse(const char *what, const ValueNode &data,
		      std::span<const char *const> known, size_t values)
{
	values_ = values;
	axes_.clear();
	keys_.clear();
	nodes_.clear();

	const ValueNode &list = data["axes"];
	if (!list.size()) {
		LOG(ExynosBECoreTuningTree, Error) << what << " names no axes";
		return -EINVAL;
	}

	if (list.size() > kMaxAxes) {
		LOG(ExynosBECoreTuningTree, Error)
			<< what << " names " << list.size()
			<< " axes, more than the " << kMaxAxes
			<< " a grid is walked with";
		return -EINVAL;
	}

	unsigned int index = 0;
	for (const auto &entry : list.asList()) {
		/*
		 * Exactly one key, and it has to be one the caller can put a
		 * number on. A second key -- a known one, or a typo beside a
		 * known one -- would leave which axis this is to the parser,
		 * and an axis silently read as another is a picture tuned for
		 * the wrong scene.
		 */
		if (entry.size() != 1) {
			LOG(ExynosBECoreTuningTree, Error)
				<< what << "'s axis " << index << " names "
				<< entry.size() << " things, not one";
			return -EINVAL;
		}

		const char *expected = nullptr;
		for (const char *candidate : known) {
			if (entry.contains(candidate)) {
				expected = candidate;
				break;
			}
		}
		index++;

		if (!expected) {
			std::ostringstream names;
			for (const char *candidate : known)
				names << (names.tellp() ? ", " : "") << candidate;
			LOG(ExynosBECoreTuningTree, Error)
				<< what << "'s axis " << index - 1
				<< " is none of " << names.str();
			return -EINVAL;
		}

		/*
		 * And each of them once. A repeated name is a two-dimensional
		 * walk over one value, which is not a failure anything else
		 * here would notice.
		 */
		if (std::find(keys_.begin(), keys_.end(), expected) != keys_.end()) {
			LOG(ExynosBECoreTuningTree, Error)
				<< what << " names " << expected << " twice";
			return -EINVAL;
		}

		Axis axis;
		axis.key = expected;

		for (const auto &range : entry[expected].asList()) {
			if (range.size() != 2) {
				LOG(ExynosBECoreTuningTree, Error)
					<< what << "'s " << expected
					<< " has a node that is not two numbers";
				return -EINVAL;
			}

			double low = range[0].get<double>(0.0);
			double high = range[1].get<double>(0.0);

			if (high < low) {
				LOG(ExynosBECoreTuningTree, Error)
					<< what << "'s " << expected << " node ["
					<< low << ", " << high
					<< "] is not a range";
				return -EINVAL;
			}

			/*
			 * Ascending and disjoint, because the walk assumes
			 * both: a node out of order becomes unreachable, and
			 * two that overlap have no answer in between.
			 */
			if (!axis.ranges.empty() && low <= axis.ranges.back().second) {
				LOG(ExynosBECoreTuningTree, Error)
					<< what << "'s " << expected << " node at "
					<< low << " does not start above the one"
					   " before it";
				return -EINVAL;
			}

			axis.ranges.emplace_back(low, high);
		}

		if (axis.ranges.empty()) {
			LOG(ExynosBECoreTuningTree, Error)
				<< what << "'s " << expected << " has no nodes";
			return -EINVAL;
		}

		keys_.push_back(axis.key);
		axes_.push_back(std::move(axis));
	}

	size_t expected = 1;
	for (const Axis &axis : axes_)
		expected *= axis.ranges.size();

	for (const auto &node : data["nodes"].asList()) {
		if (node.size() != values_) {
			LOG(ExynosBECoreTuningTree, Error)
				<< what << " leaf " << nodes_.size() << " has "
				<< node.size() << " values, expected " << values_;
			return -EINVAL;
		}

		std::vector<int32_t> leaf;
		leaf.reserve(values_);
		for (const auto &value : node.asList())
			leaf.push_back(value.get<int32_t>(0));

		nodes_.push_back(std::move(leaf));
	}

	if (nodes_.size() != expected) {
		LOG(ExynosBECoreTuningTree, Error)
			<< what << " has " << nodes_.size()
			<< " leaves where its axes want " << expected;
		return -EINVAL;
	}

	return 0;
}

/*
 * The vendor's own walk on one axis: inside a node's range take that node, in
 * the gap between two take a linear blend, either end clamps.
 */
TuningTree::Position TuningTree::locate(const Axis &axis, double value) const
{
	const auto &ranges = axis.ranges;

	for (size_t i = 0; i < ranges.size(); i++) {
		if (value > ranges[i].second)
			continue;

		if (value >= ranges[i].first || i == 0)
			return { i, i, 0.0 };

		double span = ranges[i].first - ranges[i - 1].second;
		return { i - 1, i, (value - ranges[i - 1].second) / span };
	}

	return { ranges.size() - 1, ranges.size() - 1, 0.0 };
}

/*
 * Multilinear over however many axes the file names: each axis contributes a
 * pair of nodes and a weight, and the leaves are the 2^N corners of the cell
 * that pair bounds. N is one or two in every shipped tree.
 *
 * The blend is of the *encoded* values, because that is what the file carries.
 * For the sharpener that costs at most one count and does so on 5% of the
 * values over the whole gain range, which its generator measures; for the
 * others the leaves are further apart and the same argument holds.
 */
void TuningTree::interpolate(std::span<const double> position, __s32 *out) const
{
	if (nodes_.empty() || position.size() != axes_.size())
		return;

	std::vector<Position> found;
	found.reserve(axes_.size());
	for (size_t i = 0; i < axes_.size(); i++)
		found.push_back(locate(axes_[i], position[i]));

	for (size_t v = 0; v < values_; v++) {
		double sum = 0.0;

		for (unsigned int corner = 0; corner < (1u << axes_.size()); corner++) {
			double weight = 1.0;
			size_t index = 0;

			for (size_t axis = 0; axis < axes_.size(); axis++) {
				bool high = corner & (1u << axis);
				const Position &at = found[axis];

				weight *= high ? at.weight : 1.0 - at.weight;
				index = index * axes_[axis].ranges.size() +
					(high ? at.high : at.low);
			}

			if (weight > 0.0)
				sum += weight * nodes_[index][v];
		}

		out[v] = toNearest(sum);
	}
}

std::string TuningTree::describe() const
{
	std::ostringstream out;

	for (const Axis &axis : axes_)
		out << axis.key << " " << axis.ranges.size() << " ("
		    << axis.ranges.front().first << ".."
		    << axis.ranges.back().second << "), ";

	out << nodes_.size() << " leaves of " << values_ << " values";

	return out.str();
}

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
