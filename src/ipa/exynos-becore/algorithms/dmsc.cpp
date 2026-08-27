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
 * That is a plain interpolation: a real picture, and a much softer one.
 *
 * It is the largest single thing between a mainline frame and the fully
 * replayed vendor recipe, and it is upstream of everything: sharpening cannot
 * make back detail lost at the mosaic. Sending this moves high-frequency scene
 * detail x3.09 over a whole frame and x5.08 over the tenth of it with the most
 * detail in it.
 *
 * One GAIN axis of seven nodes, of whose 28 values seven move along it at all.
 */

#include "dmsc.h"

namespace libcamera {

namespace ipa::exynos_becore {

namespace algorithms {

namespace {

constexpr const char *kAxes[] = { "gain" };

} /* namespace */

Dmsc::Dmsc()
	: TreeAlgorithm("Dmsc", "EXYNOS_BECORE_DMSC_OFF", kAxes, kDmscValues)
{
}

std::vector<double> Dmsc::position(IPAContext &context,
				   IPAFrameContext &frameContext)
{
	return { context.camHelper->gain(frameContext.sensor.gainCode) };
}

void Dmsc::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		   IPAFrameContext &frameContext, ExynosBECoreParams *params)
{
	if (!active())
		return;

	auto dmsc = params->backEnd->block<BECoreBlocks::Dmsc>();
	dmsc.setEnabled(true);

	tree_.interpolate(position(context, frameContext), &dmsc->enable);
}

REGISTER_IPA_ALGORITHM(Dmsc, "Dmsc")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
