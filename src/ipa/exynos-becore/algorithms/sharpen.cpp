/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core sharpening
 *
 * `SHARPENHANCER` is the block that decides what the picture's detail looks
 * like, and it is the largest thing in this graph that the driver has no
 * defensible value for: its 218 per-frame numbers are a tuning tree the vendor
 * interpolates every frame, so the kernel's default under it is the block's own
 * bypass and the picture is visibly softer for it.
 *
 * The tree has two axes, `GAIN` over `EXP_RATIO`, and only the first of them is
 * live here. The exposure ratio is the long exposure's total over the short
 * one's, and on a single-exposure readout the vendor's own code answers exactly
 * 1 -- `lyric::GetExposureRatio` returns `1.0f` unless the mode is
 * `kDualExposure`, and the zuma BE-core context adapter beside it does the
 * same. So the tuning file carries the tree sampled at ratio 1 and this walks
 * the gain axis, which is one number the exposure loop already has.
 *
 * That gain is the frame's own, from its frame context, and it is *what this
 * IPA last asked the sensor for* rather than what the sensor has since applied
 * -- the two differ by up to two frames while the exposure is moving. For
 * metadata that difference matters and is why AnalogueGain is not reported; for
 * a tuning axis whose nodes are an octave apart it does not, and pretending
 * otherwise would mean waiting on a frame number this graph cannot carry.
 */

#include "sharpen.h"

#include <algorithm>
#include <array>
#include <stdlib.h>
#include <utility>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreSharpen)

namespace {

/*
 * The 24 enables, by the name the tuning file gives them and the place each one
 * has in the block. Every offset is the member's own, so a name that does not
 * exist stops compiling and a member that moves takes its index with it.
 */
#define ENABLE(name)                                                          \
	std::pair<const char *, size_t>                                       \
	{                                                                     \
		#name,                                                        \
		(offsetof(struct exynos_becore_params_sharpen, name) -         \
		 offsetof(struct exynos_becore_params_sharpen, enable_low_power)) / \
			sizeof(__s32)                                         \
	}

constexpr std::array<std::pair<const char *, size_t>, kSharpenEnables> kEnables = {
	ENABLE(enable_low_power),
	ENABLE(enable_texture_index),
	ENABLE(enable_edge_index),
	ENABLE(enable_gf_sharp),
	ENABLE(enable_invs_halo),
	ENABLE(enable_wide_sharp),
	ENABLE(enable_wide_sharp_lc),
	ENABLE(enable_radial_correction),
	ENABLE(enable_noise),
	ENABLE(enable_noise_radial_correction),
	ENABLE(enable_edge_gain),
	ENABLE(enable_texture_gain),
	ENABLE(enable_desat_gray),
	ENABLE(enable_desat_edge),
	ENABLE(enable_content_detector),
	ENABLE(enable_content_skin),
	ENABLE(enable_content_skinb),
	ENABLE(enable_content_sky),
	ENABLE(enable_content_grass),
	ENABLE(enable_content_extra),
	ENABLE(enable_face_beautification),
	ENABLE(enable_face_beautification_sharp),
	ENABLE(enable_face_beautification_noise),
	ENABLE(enable_face_beautification_brightness),
};

#undef ENABLE

/* round(x), ties away from zero -- what the vendor's own translator does. */
int32_t toNearest(double value)
{
	return static_cast<int32_t>(value >= 0.0 ? value + 0.5 : value - 0.5);
}

} /* namespace */

namespace algorithms {

Sharpen::Sharpen()
{
	/* The block lives in the back end's buffer, which a raw stream has none of. */
	backEndOnly_ = true;

	/*
	 * A bring-up knob, and the only way to measure what the tuning is
	 * worth: with it set nothing is sent and the driver's bypass shows
	 * through, which is the same picture with the sharpener switched off.
	 */
	enabled_ = !getenv("EXYNOS_BECORE_SHARPEN_OFF");
}

int Sharpen::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	const ValueNode &enables = tuningData["enables"];

	if (enables.size() != kSharpenEnables) {
		LOG(ExynosBECoreSharpen, Error)
			<< "Sharpen wants " << kSharpenEnables << " enables, not "
			<< enables.size();
		return -EINVAL;
	}

	enables_.assign(kSharpenEnables, 0);

	for (const auto &[name, index] : kEnables) {
		if (!enables.contains(name)) {
			LOG(ExynosBECoreSharpen, Error)
				<< "Sharpen has no enable named " << name;
			return -EINVAL;
		}

		auto value = enables[name].get<int32_t>();
		if (!value || (*value != 0 && *value != 1)) {
			LOG(ExynosBECoreSharpen, Error)
				<< name << " is not 0 or 1";
			return -EINVAL;
		}

		enables_[index] = *value;
	}

	for (const auto &entry : tuningData["nodes"].asList()) {
		const ValueNode &gain = entry["gain"];

		if (gain.size() != 2) {
			LOG(ExynosBECoreSharpen, Error)
				<< "a node's gain is not two numbers";
			return -EINVAL;
		}

		Node node = { gain[0].get<double>(0.0), gain[1].get<double>(0.0), {} };

		if (!(node.low > 0.0) || node.high < node.low) {
			LOG(ExynosBECoreSharpen, Error)
				<< "a node's gain [" << node.low << ", "
				<< node.high << "] is not a range above zero";
			return -EINVAL;
		}

		const ValueNode &values = entry["values"];
		if (values.size() != kSharpenDynamic) {
			LOG(ExynosBECoreSharpen, Error)
				<< "the node at gain " << node.low << " has "
				<< values.size() << " values, expected "
				<< kSharpenDynamic;
			return -EINVAL;
		}

		node.values.reserve(kSharpenDynamic);
		for (const auto &value : values.asList())
			node.values.push_back(value.get<int32_t>(0));

		/*
		 * Ascending and disjoint, because the walk below assumes both:
		 * a node out of order would silently become unreachable, and
		 * two that overlap have no answer for the gain in between.
		 */
		if (!nodes_.empty() && node.low <= nodes_.back().high) {
			LOG(ExynosBECoreSharpen, Error)
				<< "the node at gain " << node.low
				<< " does not start above the one before it";
			return -EINVAL;
		}

		nodes_.push_back(std::move(node));
	}

	if (nodes_.empty()) {
		LOG(ExynosBECoreSharpen, Error) << "Sharpen has no nodes";
		return -EINVAL;
	}

	LOG(ExynosBECoreSharpen, Info)
		<< "Sharpener: " << nodes_.size() << " gain nodes over "
		<< nodes_.front().low << ".." << nodes_.back().high << ", "
		<< kSharpenDynamic << " values each"
		<< (enabled_ ? "" : ", switched off by the environment");

	return 0;
}

/*
 * Sent with every buffer, because a parameters buffer describes the frame it
 * belongs to and the gain it is interpolated at moves. 242 words a frame.
 */
void Sharpen::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		      IPAFrameContext &frameContext, ExynosBECoreParams *params)
{
	if (nodes_.empty() || !enabled_)
		return;

	double gain = context.camHelper->gain(frameContext.sensor.gainCode);

	/*
	 * The vendor's own walk: a gain inside a node's range takes that node,
	 * a gain in the gap between two takes a linear blend of them, and
	 * either end clamps. The nodes are 1% wide with octaves between them,
	 * so all but a hair of the range is blend.
	 */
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

	auto sharpen = params->backEnd->block<BECoreBlocks::Sharpen>();
	sharpen.setEnabled(true);

	__s32 *out = &sharpen->enable_low_power;

	for (size_t i = 0; i < kSharpenEnables; i++)
		out[i] = enables_[i];

	const std::vector<int32_t> &first = nodes_[low].values;
	const std::vector<int32_t> &second = nodes_[high].values;

	/*
	 * Blending the block's own integers rather than the floats they were
	 * encoded from, because the tuning file carries the encode. That costs
	 * at most one count on 5% of the values, which
	 * `tools/camera-sharpener-encode.py --check` measures over the whole
	 * gain range.
	 */
	for (size_t i = 0; i < kSharpenDynamic; i++)
		out[kSharpenEnables + i] =
			low == high ? first[i]
				    : toNearest(first[i] + (second[i] - first[i]) * weight);
}

REGISTER_IPA_ALGORITHM(Sharpen, "Sharpen")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
