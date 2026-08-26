/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core output tone curve
 *
 * A calibration -- the same 65 knots on all three of the phone's cameras and
 * in all eighteen captured programs -- and the phone's own values are exactly
 * `round(16384 * (x / 16384) ** (1 / 2.2))`. So this is the pipeline's output
 * transfer function rather than a grade, and the driver's identity default
 * means linear light leaves the pipeline. Which transfer function to encode
 * with is still the consumer's choice, which is what puts it on this side of
 * the boundary.
 *
 * The checks here are the driver's, repeated. They have to be, because the
 * kernel enforces them at QBUF and a buffer it refuses is a frame that does
 * not run -- so a mistyped tuning file would show up as a dead camera three
 * layers from the digit that caused it, where this makes it one line in the
 * log and a picture that renders linear.
 */

#include "gamma.h"

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreGamma)

namespace {

constexpr const char *kChannelNames[EXYNOS_BECORE_GAMMA_CHANNELS] = {
	"red", "green", "blue",
};

} /* namespace */

namespace algorithms {

Gamma::Gamma()
{
	backEndOnly_ = true;
}

int Gamma::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	ToneCurve curve;

	for (unsigned int c = 0; c < EXYNOS_BECORE_GAMMA_CHANNELS; c++) {
		const ValueNode &channel = tuningData[kChannelNames[c]];
		unsigned int i = 0;

		if (channel.size() != EXYNOS_BECORE_GAMMA_POINTS) {
			LOG(ExynosBECoreGamma, Error)
				<< "Gamma." << kChannelNames[c] << " has "
				<< channel.size() << " points, not "
				<< EXYNOS_BECORE_GAMMA_POINTS;
			return -EINVAL;
		}

		for (const auto &point : channel.asList()) {
			auto value = point.get<uint16_t>();
			unsigned int limit = i == EXYNOS_BECORE_GAMMA_POINTS - 1
					   ? EXYNOS_BECORE_GAMMA_ONE
					   : EXYNOS_BECORE_GAMMA_MAX;

			if (!value || *value > limit) {
				LOG(ExynosBECoreGamma, Error)
					<< "Gamma." << kChannelNames[c] << "["
					<< i << "] is not a number at most "
					<< limit;
				return -EINVAL;
			}
			if (i && *value < curve[c][i - 1]) {
				LOG(ExynosBECoreGamma, Error)
					<< "Gamma." << kChannelNames[c]
					<< " decreases at point " << i;
				return -EINVAL;
			}

			curve[c][i++] = *value;
		}
	}

	curve_ = curve;

	const auto &red = (*curve_)[0];
	LOG(ExynosBECoreGamma, Info)
		<< "Tone curve Q14: " << red[0] << " " << red[1] << " "
		<< red[2] << " .. " << red[red.size() - 3] << " "
		<< red[red.size() - 2] << " " << red[red.size() - 1];

	return 0;
}

/*
 * Sent with every buffer even though it does not move frame to frame, because
 * a parameters buffer describes the frame it belongs to and the driver keeps
 * whatever it was last given only until something else disables the block.
 * Ninety-nine words a frame costs nothing measurable against a 4000x3000
 * capture.
 */
void Gamma::prepare([[maybe_unused]] IPAContext &context,
		    [[maybe_unused]] const uint32_t frame,
		    [[maybe_unused]] IPAFrameContext &frameContext,
		    ExynosBECoreParams *params)
{
	if (!curve_)
		return;

	auto gamma = params->backEnd->block<BECoreBlocks::Gamma>();
	gamma.setEnabled(true);

	for (unsigned int c = 0; c < EXYNOS_BECORE_GAMMA_CHANNELS; c++)
		for (unsigned int i = 0; i < EXYNOS_BECORE_GAMMA_POINTS; i++)
			gamma->curve[c][i] = (*curve_)[c][i];
}

REGISTER_IPA_ALGORITHM(Gamma, "Gamma")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
