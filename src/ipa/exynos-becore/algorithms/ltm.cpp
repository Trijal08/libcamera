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

int Ltm::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	const ValueNode &node = tuningData["tone_adjust"];

	if (node.size() != EXYNOS_BECORE_LTM_TONE_ADJUST_POINTS) {
		LOG(ExynosBECoreLtm, Error)
			<< "The tone adjustment has " << node.size()
			<< " samples, expected "
			<< EXYNOS_BECORE_LTM_TONE_ADJUST_POINTS;
		return -EINVAL;
	}

	ToneAdjust curve;
	unsigned int i = 0;

	for (const auto &sample : node.asList()) {
		auto value = sample.get<uint16_t>();
		if (!value || *value > EXYNOS_BECORE_LTM_TONE_ADJUST_ONE) {
			LOG(ExynosBECoreLtm, Error)
				<< "Tone adjustment sample " << i
				<< " is not a Q14 value in the unit interval";
			return -EINVAL;
		}
		/*
		 * The driver refuses a curve that goes backwards, and so does
		 * this: a tone curve that inverts contrast over an interval is
		 * what a sign or ordering error looks like, and failing here
		 * names the tuning file where failing there names a buffer.
		 */
		if (i && *value < curve[i - 1]) {
			LOG(ExynosBECoreLtm, Error)
				<< "The tone adjustment decreases at sample " << i;
			return -EINVAL;
		}
		curve[i++] = *value;
	}

	curve_ = curve;

	LOG(ExynosBECoreLtm, Info)
		<< "Tone adjustment: " << curve.size() << " Q14 samples, "
		<< curve.front() << ".." << curve.back();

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
	if (!curve_ || !enabled_)
		return;

	auto ltm = params->backEnd->block<BECoreBlocks::LtmToneAdjust>();
	ltm.setEnabled(true);

	for (unsigned int i = 0; i < EXYNOS_BECORE_LTM_TONE_ADJUST_POINTS; i++)
		ltm->curve[i] = (*curve_)[i];
}

REGISTER_IPA_ALGORITHM(Ltm, "Ltm")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
