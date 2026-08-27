/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core Bayer denoising
 *
 * `BYR_DNS` denoises in the mosaic domain, before the demosaic reads it, and
 * the driver's default under it is the block bypassed -- so nothing has been
 * denoising the Bayer data at all. It matters more once the demosaic is tuned
 * than it did before: the vendor's demosaic restores detail *and* the noise
 * under it, and this is the stage that was meant to have taken the noise out
 * first.
 *
 * Three axes ship and two are live: `BV`, the scene brightness in stops that
 * the colour matrices and the colour LUT are already indexed by, and `GAIN`.
 * `EXP_RATIO` is 1 on this readout and is collapsed in the tuning file.
 *
 * **The white balance is not on that tree and is not sent.** Three of the
 * block's noise factors reach their registers multiplied by the frame's white
 * balance gains, and the driver does that multiplication with the gains it
 * already holds, so what crosses is the plain tuning value.
 */

#include "byrdns.h"

#include "../brightness.h"

namespace libcamera {

namespace ipa::exynos_becore {

namespace algorithms {

namespace {

constexpr const char *kAxes[] = { "bv", "gain" };

} /* namespace */

ByrDns::ByrDns()
	: TreeAlgorithm("ByrDns", "EXYNOS_BECORE_BYRDNS_OFF", kAxes,
			kByrDnsValues)
{
}

std::vector<double> ByrDns::position(IPAContext &context,
				     IPAFrameContext &frameContext)
{
	/*
	 * In plain stops, which is the colour LUT's encoding of the same
	 * quantity rather than the colour matrices' `(bv + 32) * 32`. This
	 * tree's own nodes run -10 to 20, so it is the LUT's.
	 */
	return { brightnessValue(context, frameContext),
		 context.camHelper->gain(frameContext.sensor.gainCode) };
}

void ByrDns::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		     IPAFrameContext &frameContext, ExynosBECoreParams *params)
{
	if (!active())
		return;

	auto dns = params->backEnd->block<BECoreBlocks::ByrDns>();
	dns.setEnabled(true);

	tree_.interpolate(position(context, frameContext), &dns->enable);
}

REGISTER_IPA_ALGORITHM(ByrDns, "ByrDns")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
