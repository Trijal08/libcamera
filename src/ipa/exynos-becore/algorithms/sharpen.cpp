/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core sharpening
 *
 * `SHARPENHANCER` decides what the picture's detail looks like -- three
 * spatial bands, a flat/edge/texture classifier, a limit on how far any pixel
 * may move, and injected noise so the result does not look plastic -- and the
 * driver's default under it is the block's own bypass, which is visibly
 * softer.
 *
 * `EXP_RATIO` ships on its tree and is never live: the exposure ratio is the
 * long exposure's total over the short one's, and on a single-exposure readout
 * the vendor's own code answers exactly 1. Ratio 1 is the *strong* leaf, and
 * at gain 1 this reproduces 136 of the block's 145 registers bit-identically
 * against the vendor's own captured program.
 *
 * What is left is the camera's rather than the block's, so the tuning file
 * names it: `GAIN` alone on the ultrawide, `GAIN` over `BV` on the front
 * camera, whose vendor tree tunes its top gain node against scene brightness
 * and leaves the rest of the range independent of it.
 *
 * The gain is the frame's own from its frame context, which is what this IPA
 * last asked the sensor for rather than what the sensor has since applied; the
 * two differ by up to two frames while the exposure is moving. That is why
 * AnalogueGain is not reported as metadata and it does not matter at all for a
 * tuning axis whose nodes are an octave apart.
 */

#include "sharpen.h"

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::exynos_becore {

namespace algorithms {

Sharpen::Sharpen()
	: TreeAlgorithm("Sharpen", "EXYNOS_BECORE_SHARPEN_OFF", kSharpenValues)
{
}

/*
 * Sent with every buffer, because a parameters buffer describes the frame it
 * belongs to and the gain it is interpolated at moves.
 */
void Sharpen::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		      IPAFrameContext &frameContext, ExynosBECoreParams *params)
{
	if (!active())
		return;

	auto sharpen = params->backEnd->block<BECoreBlocks::Sharpen>();
	sharpen.setEnabled(true);

	tree_.interpolate(position(context, frameContext),
			  &sharpen->enable_low_power);
}

REGISTER_IPA_ALGORITHM(Sharpen, "Sharpen")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
