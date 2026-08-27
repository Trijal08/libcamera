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
 * Three axes ship and two are live. `SCALER_RATIO` is the crop over the chain,
 * the same geometry the driver derives `BINNING` from, and it is fixed for a
 * configuration rather than per frame. `GAIN` is the frame's own analog gain.
 * `EXP_RATIO` is 1 on this single-exposure readout by the vendor's own
 * arithmetic and is collapsed in the tuning file.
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

namespace {

constexpr const char *kAxes[] = { "scaler_ratio", "gain" };

} /* namespace */

Yuvnr::Yuvnr()
	: TreeAlgorithm("Yuvnr", "EXYNOS_BECORE_YUVNR_OFF", kAxes, kYuvnrValues)
{
}

std::vector<double> Yuvnr::position(IPAContext &context,
				    IPAFrameContext &frameContext)
{
	return { context.configuration.chain.scalerRatio,
		 context.camHelper->gain(frameContext.sensor.gainCode) };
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
