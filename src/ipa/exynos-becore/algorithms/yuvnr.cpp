/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core noise reduction
 *
 * `YUVNR` decides how much of a frame's fine structure is noise and removes
 * it. The driver's default under it is the block's own nothing -- a working
 * picture with no noise reduction in it at all -- which is honest and is not
 * what a photograph wants at any gain above unity.
 *
 * Which axes it is indexed by is the camera's, not the block's, and the tuning
 * file names them: `SCALER_RATIO` over `GAIN` on the ultrawide, `GAIN` over
 * `BV` on the front camera. `SCALER_RATIO` is the crop over the chain, the
 * same geometry the driver derives `BINNING` from, and it is fixed for a
 * configuration rather than per frame; `GAIN` is the frame's own analog gain;
 * `BV` is the scene brightness in stops. `EXP_RATIO` ships on both and is 1 on
 * this single-exposure readout by the vendor's own arithmetic, so the tuning
 * file collapses it.
 *
 * **The block's slope tables are not sent**, because they are not tuning: the
 * hardware wants a slope and a shift per segment of each noise curve and the
 * driver derives both from the knots this block carries. Sending a slope would
 * mean sending something that has to agree with the knots beside it, and
 * nothing would check that it did.
 */

#include "yuvnr.h"

namespace libcamera {

namespace ipa::exynos_becore {

namespace algorithms {

Yuvnr::Yuvnr()
	: TreeAlgorithm("Yuvnr", "EXYNOS_BECORE_YUVNR_OFF", kYuvnrValues)
{
}

void Yuvnr::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		    IPAFrameContext &frameContext, ExynosBECoreParams *params)
{
	if (!active())
		return;

	auto yuvnr = params->backEnd->block<BECoreBlocks::Yuvnr>();
	yuvnr.setEnabled(true);

	tree_.interpolate(position(context, frameContext), &yuvnr->enable);
}

REGISTER_IPA_ALGORITHM(Yuvnr, "Yuvnr")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
