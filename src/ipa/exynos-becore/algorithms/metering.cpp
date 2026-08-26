/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro front end metering thresholds
 *
 * What the two statistics grids count. Both grids **exclude** samples rather
 * than clamping them, so these four thresholds decide what every number in the
 * statistics buffer is a mean *of* -- and until this block was sent, nothing
 * chose them. The uapi puts it plainly: an algorithm that cannot set them is
 * metering through someone else's choice.
 *
 * As the vendor ships them the exposure grid's thresholds sit at the two ends
 * of the field's own range, and sweeping the saturation threshold says what
 * that is worth. Measured on one scene, of 2,239,488 red samples:
 *
 *   threshold  32767   20480   16384   12288   10240    8192
 *   saturated  13,006 165,376 213,280 323,696 512,614 1,849,510
 *
 * So **the threshold field is narrower than the data it gates**. At 32767, the
 * largest a signed sixteen-bit field can hold, 0.58% of a normally exposed
 * frame is still above it -- the grid does exclude, but it cannot be set at
 * true clipping because clipping is out of its reach. The dark threshold at
 * -32768 does exclude nothing, and `dark_count` is identically zero.
 *
 * That makes `saturated_count` a usable highlight signal at the shipped
 * threshold -- how much of the frame is past 32767, per region, per colour --
 * without changing anything. Choosing a *lower* threshold trades mean accuracy
 * for earlier warning, and wants a scene it has been judged on.
 *
 * They are a calibration rather than a policy -- what counts as clipped is a
 * property of this sensor and this metering domain -- so they live here and
 * come from the tuning file, rather than being an auto-exposure decision.
 *
 * The block carries the white balance grid's thresholds too, and its luma
 * weights and window. Those are the vendor's own values and are sent unchanged:
 * a parameters block is not a partial update, so choosing one field means
 * stating all of them.
 */

#include "metering.h"

#include <stdlib.h>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreMetering)

namespace {

/* A threshold out of the tuning file, checked against the field's own range. */
bool parseThreshold(const ValueNode &node, const char *what, int16_t &out)
{
	auto value = node.get<int32_t>();

	if (!value || *value < EXYNOS_ISPFE_METERING_EXCLUDE_NONE ||
	    *value > EXYNOS_ISPFE_METERING_SAMPLE_MAX) {
		LOG(ExynosBECoreMetering, Error)
			<< "Metering." << what << " is not a number in "
			<< EXYNOS_ISPFE_METERING_EXCLUDE_NONE << ".."
			<< EXYNOS_ISPFE_METERING_SAMPLE_MAX;
		return false;
	}

	out = static_cast<int16_t>(*value);
	return true;
}

} /* namespace */

namespace algorithms {

int Metering::init([[maybe_unused]] IPAContext &context,
		   const ValueNode &tuningData)
{
	const ValueNode &awb = tuningData["awb"];
	const ValueNode &ae = tuningData["ae"];
	unsigned int i = 0;

	if (!parseThreshold(awb["saturation"], "awb.saturation",
			    thresholds_.awb_saturation_threshold) ||
	    !parseThreshold(awb["dark"], "awb.dark",
			    thresholds_.awb_dark_threshold) ||
	    !parseThreshold(ae["saturation"], "ae.saturation",
			    thresholds_.ae_saturation_threshold) ||
	    !parseThreshold(ae["dark"], "ae.dark",
			    thresholds_.ae_dark_threshold))
		return -EINVAL;

	const ValueNode &coeff = tuningData["awb_luma_coeff"];
	if (coeff.size() != EXYNOS_ISPFE_WB_GAINS) {
		LOG(ExynosBECoreMetering, Error)
			<< "Metering.awb_luma_coeff has " << coeff.size()
			<< " weights, not " << EXYNOS_ISPFE_WB_GAINS;
		return -EINVAL;
	}

	for (const auto &cell : coeff.asList()) {
		auto value = cell.get<uint16_t>();

		if (!value || *value > EXYNOS_ISPFE_METERING_LUMA_COEFF_MAX) {
			LOG(ExynosBECoreMetering, Error)
				<< "Metering.awb_luma_coeff[" << i
				<< "] is not a weight of at most "
				<< EXYNOS_ISPFE_METERING_LUMA_COEFF_MAX;
			return -EINVAL;
		}
		thresholds_.awb_luma_coeff[i++] = *value;
	}

	const ValueNode &window = tuningData["awb_luma_window"];
	if (window.size() != 2) {
		LOG(ExynosBECoreMetering, Error)
			<< "Metering.awb_luma_window is not two numbers";
		return -EINVAL;
	}
	thresholds_.awb_luma_threshold_low = window[0].get<uint16_t>(0);
	thresholds_.awb_luma_threshold_high = window[1].get<uint16_t>(0);
	thresholds_.awb_diff_coring_threshold =
		tuningData["awb_diff_coring"].get<uint16_t>(0);

	if (thresholds_.awb_luma_threshold_low >
	    thresholds_.awb_luma_threshold_high) {
		LOG(ExynosBECoreMetering, Error)
			<< "Metering.awb_luma_window is inverted";
		return -EINVAL;
	}

	/*
	 * A bring-up knob, because the exposure grid's saturation threshold is
	 * also the only way to ask this hardware what its full scale is:
	 * sweeping it and watching `saturated_count` walks the frame's
	 * cumulative distribution one capture at a time.
	 */
	if (const char *env = getenv("EXYNOS_BECORE_AE_SATURATION"))
		thresholds_.ae_saturation_threshold =
			static_cast<int16_t>(atoi(env));

	LOG(ExynosBECoreMetering, Info)
		<< "Metering thresholds: awb saturation "
		<< thresholds_.awb_saturation_threshold << " dark "
		<< thresholds_.awb_dark_threshold << ", ae saturation "
		<< thresholds_.ae_saturation_threshold << " dark "
		<< thresholds_.ae_dark_threshold;

	return 0;
}

int Metering::configure([[maybe_unused]] IPAContext &context,
		        [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	haveSent_ = false;

	return 0;
}

/*
 * Sent when it changes and once per session, not per frame. It is a
 * calibration and it does not move with the scene -- but it is cheap enough
 * that "when it changes" costs nothing and keeps a swept threshold honest.
 */
void Metering::prepare([[maybe_unused]] IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       [[maybe_unused]] IPAFrameContext &frameContext,
		       ExynosBECoreParams *params)
{
	if (haveSent_ && sent_ == thresholds_.ae_saturation_threshold)
		return;

	auto metering = params->frontEnd->block<ISPFEBlocks::Metering>();
	metering.setEnabled(true);

	metering->awb_saturation_threshold = thresholds_.awb_saturation_threshold;
	metering->awb_dark_threshold = thresholds_.awb_dark_threshold;
	for (unsigned int i = 0; i < EXYNOS_ISPFE_WB_GAINS; i++)
		metering->awb_luma_coeff[i] = thresholds_.awb_luma_coeff[i];
	metering->awb_luma_threshold_low = thresholds_.awb_luma_threshold_low;
	metering->awb_luma_threshold_high = thresholds_.awb_luma_threshold_high;
	metering->awb_diff_coring_threshold = thresholds_.awb_diff_coring_threshold;
	metering->ae_saturation_threshold = thresholds_.ae_saturation_threshold;
	metering->ae_dark_threshold = thresholds_.ae_dark_threshold;

	sent_ = thresholds_.ae_saturation_threshold;
	haveSent_ = true;
}

REGISTER_IPA_ALGORITHM(Metering, "Metering")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
