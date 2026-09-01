/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core local tone mapping
 *
 * The tone mapper has two curves and they are different kinds of thing. The
 * guide curve is derived from a frame and moves with it; this one is the
 * adjustment the map is applied through, and it does not move at all -- one
 * fixed profile, bit-identical in all 426 captured vendor programs, on all
 * three cameras and at every readout.
 *
 * That is what makes it a grade rather than a description of the hardware, and
 * so userspace's to send. The driver's own default under it is an identity: a
 * working picture, and a visibly flatter one.
 *
 * The guide curve is sent too, and it is a different kind of thing again --
 * not a grade and not a calibration, but the tone mapper's own output, shipped
 * as the constant it converges to because nothing here computes it yet. The
 * tuning file says which is which. Until this was sent, *both* of the block's
 * shaping inputs were neutral: an identity guide curve under a real tone
 * adjustment, which is a global tone map with the local part switched off.
 */

#include "ltm.h"

#include <stdlib.h>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreLtm)

namespace algorithms {

Ltm::Ltm()
{
	/* The block lives in the back end's buffer, which a raw stream has none of. */
	backEndOnly_ = true;

	/*
	 * A bring-up knob, and the only way to see what the grade is worth:
	 * with it set the driver's identity ramp shows through, which is the
	 * same picture with no tone adjustment applied at all.
	 */
	enabled_ = !getenv("EXYNOS_BECORE_LTM_OFF");
}

/*
 * Both curves are read the same way, because the two failures worth catching
 * are the same for both: a sample outside the block's fixed-point range, and a
 * curve that goes backwards.  The driver refuses both, and so does this -- a
 * tone curve that inverts contrast over an interval is what a sign or ordering
 * error looks like, and failing here names the tuning file where failing there
 * names a buffer.
 */
int Ltm::readCurve(const ValueNode &node, const char *what,
		   unsigned int points, unsigned int one, uint16_t *out)
{
	unsigned int i = 0;

	if (node.size() != points) {
		LOG(ExynosBECoreLtm, Error)
			<< "The " << what << " has " << node.size()
			<< " samples, expected " << points;
		return -EINVAL;
	}

	for (const auto &sample : node.asList()) {
		auto value = sample.get<uint16_t>();

		if (!value || *value > one) {
			LOG(ExynosBECoreLtm, Error)
				<< "The " << what << "'s sample " << i
				<< " is not in the unit interval at this scale";
			return -EINVAL;
		}

		if (i && *value < out[i - 1]) {
			LOG(ExynosBECoreLtm, Error)
				<< "The " << what << " decreases at sample " << i;
			return -EINVAL;
		}

		out[i++] = *value;
	}

	return 0;
}

int Ltm::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	ToneAdjust toneAdjust;
	GuideCurve guide;
	int ret;

	ret = readCurve(tuningData["tone_adjust"], "tone adjustment",
			EXYNOS_BECORE_LTM_TONE_ADJUST_POINTS,
			EXYNOS_BECORE_LTM_TONE_ADJUST_ONE, toneAdjust.data());
	if (ret)
		return ret;

	toneAdjust_ = toneAdjust;

	LOG(ExynosBECoreLtm, Info)
		<< "Tone adjustment: " << toneAdjust.size() << " Q14 samples, "
		<< toneAdjust.front() << ".." << toneAdjust.back();

	/*
	 * The guide curve is optional, and absence is not a degraded mode --
	 * it is what every tuning file said until the curve was recovered, and
	 * it leaves the driver's identity ramp in place.
	 */
	const ValueNode &node = tuningData["guide_curve"];

	if (!node)
		return 0;

	ret = readCurve(node, "guide curve", EXYNOS_BECORE_LTM_CURVE_POINTS,
			EXYNOS_BECORE_LTM_CURVE_ONE, guide.data());
	if (ret)
		return ret;

	guide_ = guide;

	LOG(ExynosBECoreLtm, Info)
		<< "Guide curve: " << guide.size() << " Q15 samples, "
		<< guide.front() << ".." << guide.back();

	return 0;
}

/*
 * Sent with every buffer even though it never moves, for the reason the output
 * tone curve is: a parameters buffer describes the frame it belongs to, and
 * the driver keeps what it was last given only until something else disables
 * the block. Sixty-five words a frame against a 4000x3000 capture.
 */
void Ltm::prepare([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  [[maybe_unused]] IPAFrameContext &frameContext,
		  ExynosBECoreParams *params)
{
	if (!enabled_)
		return;

	if (toneAdjust_) {
		auto ltm = params->backEnd->block<BECoreBlocks::LtmToneAdjust>();
		ltm.setEnabled(true);

		for (unsigned int i = 0; i < EXYNOS_BECORE_LTM_TONE_ADJUST_POINTS; i++)
			ltm->curve[i] = (*toneAdjust_)[i];
	}

	if (guide_) {
		auto ltm = params->backEnd->block<BECoreBlocks::LtmCurve>();
		ltm.setEnabled(true);

		for (unsigned int i = 0; i < EXYNOS_BECORE_LTM_CURVE_POINTS; i++)
			ltm->curve[i] = (*guide_)[i];
	}
}

REGISTER_IPA_ALGORITHM(Ltm, "Ltm")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
