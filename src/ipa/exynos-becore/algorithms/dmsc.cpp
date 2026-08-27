/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core demosaic
 *
 * `BYR_DMSC` is the block that makes RGB out of the mosaic, and it is the one
 * block in this graph whose neutral default is not a bypass. Bypassing it
 * leaves the Bayer pattern itself -- ten times the Nyquist energy and a
 * grayscale picture -- so the driver's default is the block *running* with
 * every directional weight, high-pass gain and desaturation threshold at zero.
 * That is a plain interpolation: a real picture, and a measurably softer one
 * than the vendor's tuning gives.
 *
 * How much softer is measured. Against the same frame the vendor's tuning
 * restores about 1.56x the 2x2 checkerboard energy a plain interpolation
 * leaves, and a mainline frame today carries about 1.5x less high-frequency
 * detail than the fully replayed vendor recipe did before any of this moved to
 * userspace. Sharpening cannot make that back -- the detail is lost at the
 * mosaic, upstream of everything -- which is why this block matters more than
 * its 28 values suggest.
 *
 * The tree is one `GAIN` axis of seven nodes, so this is the sharpener's walk
 * with one axis and no exposure ratio. Seven of its 26 per-frame values move
 * along it at all; the rest are one number the vendor uses at every gain.
 */

#include "dmsc.h"

#include <algorithm>
#include <array>
#include <stdlib.h>
#include <utility>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreDmsc)

namespace {

#define ENABLE(name)                                                          \
	std::pair<const char *, size_t>                                       \
	{                                                                     \
		#name,                                                        \
		(offsetof(struct exynos_becore_params_dmsc, name) -            \
		 offsetof(struct exynos_becore_params_dmsc, enable)) /         \
			sizeof(__s32)                                         \
	}

constexpr std::array<std::pair<const char *, size_t>, kDmscEnables> kEnables = {
	ENABLE(enable),
	ENABLE(enable_low_power),
};

#undef ENABLE

/* round(x), ties away from zero -- what the vendor's own translator does. */
int32_t toNearest(double value)
{
	return static_cast<int32_t>(value >= 0.0 ? value + 0.5 : value - 0.5);
}

} /* namespace */

namespace algorithms {

Dmsc::Dmsc()
{
	backEndOnly_ = true;

	/*
	 * A bring-up knob: with it set nothing is sent and the driver's plain
	 * interpolation shows through, which is what the picture looked like
	 * before this algorithm existed.
	 */
	enabled_ = !getenv("EXYNOS_BECORE_DMSC_OFF");
}

int Dmsc::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	const ValueNode &enables = tuningData["enables"];

	if (enables.size() != kDmscEnables) {
		LOG(ExynosBECoreDmsc, Error)
			<< "Dmsc wants " << kDmscEnables << " enables, not "
			<< enables.size();
		return -EINVAL;
	}

	enables_.assign(kDmscEnables, 0);

	for (const auto &[name, index] : kEnables) {
		if (!enables.contains(name)) {
			LOG(ExynosBECoreDmsc, Error)
				<< "Dmsc has no enable named " << name;
			return -EINVAL;
		}

		auto value = enables[name].get<int32_t>();
		if (!value || (*value != 0 && *value != 1)) {
			LOG(ExynosBECoreDmsc, Error) << name << " is not 0 or 1";
			return -EINVAL;
		}

		enables_[index] = *value;
	}

	for (const auto &entry : tuningData["nodes"].asList()) {
		const ValueNode &gain = entry["gain"];

		if (gain.size() != 2) {
			LOG(ExynosBECoreDmsc, Error)
				<< "a node's gain is not two numbers";
			return -EINVAL;
		}

		Node node = { gain[0].get<double>(0.0), gain[1].get<double>(0.0), {} };

		if (!(node.low > 0.0) || node.high < node.low) {
			LOG(ExynosBECoreDmsc, Error)
				<< "a node's gain [" << node.low << ", "
				<< node.high << "] is not a range above zero";
			return -EINVAL;
		}

		const ValueNode &values = entry["values"];
		if (values.size() != kDmscDynamic) {
			LOG(ExynosBECoreDmsc, Error)
				<< "the node at gain " << node.low << " has "
				<< values.size() << " values, expected "
				<< kDmscDynamic;
			return -EINVAL;
		}

		node.values.reserve(kDmscDynamic);
		for (const auto &value : values.asList())
			node.values.push_back(value.get<int32_t>(0));

		if (!nodes_.empty() && node.low <= nodes_.back().high) {
			LOG(ExynosBECoreDmsc, Error)
				<< "the node at gain " << node.low
				<< " does not start above the one before it";
			return -EINVAL;
		}

		nodes_.push_back(std::move(node));
	}

	if (nodes_.empty()) {
		LOG(ExynosBECoreDmsc, Error) << "Dmsc has no nodes";
		return -EINVAL;
	}

	LOG(ExynosBECoreDmsc, Info)
		<< "Demosaic: " << nodes_.size() << " gain nodes over "
		<< nodes_.front().low << ".." << nodes_.back().high << ", "
		<< kDmscDynamic << " values each"
		<< (enabled_ ? "" : ", switched off by the environment");

	return 0;
}

void Dmsc::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		   IPAFrameContext &frameContext, ExynosBECoreParams *params)
{
	if (nodes_.empty() || !enabled_)
		return;

	double gain = context.camHelper->gain(frameContext.sensor.gainCode);

	size_t low = nodes_.size() - 1;
	size_t high = low;
	double weight = 0.0;

	for (size_t i = 0; i < nodes_.size(); i++) {
		if (gain > nodes_[i].high)
			continue;

		if (gain >= nodes_[i].low || i == 0) {
			low = high = i;
		} else {
			low = i - 1;
			high = i;
			weight = (gain - nodes_[low].high) /
				 (nodes_[high].low - nodes_[low].high);
		}
		break;
	}

	auto dmsc = params->backEnd->block<BECoreBlocks::Dmsc>();
	dmsc.setEnabled(true);

	__s32 *out = &dmsc->enable;

	for (size_t i = 0; i < kDmscEnables; i++)
		out[i] = enables_[i];

	const std::vector<int32_t> &first = nodes_[low].values;
	const std::vector<int32_t> &second = nodes_[high].values;

	for (size_t i = 0; i < kDmscDynamic; i++)
		out[kDmscEnables + i] =
			low == high ? first[i]
				    : toNearest(first[i] + (second[i] - first[i]) * weight);
}

REGISTER_IPA_ALGORITHM(Dmsc, "Dmsc")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
