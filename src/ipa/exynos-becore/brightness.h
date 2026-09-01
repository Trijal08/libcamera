/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core scene brightness
 */

#pragma once

#include <algorithm>
#include <cmath>

#include "ipa_context.h"

namespace libcamera {

namespace ipa::exynos_becore {

/*
 * The scene's brightness in stops, which is one of the two axes both of the
 * vendor's colour tables are indexed by.
 *
 * `ghawb::CalculateBrightnessValue`: an ordinary APEX brightness value with a
 * fourth term. The first three are the textbook `Av + Tv - Sv`, with 0.32 the
 * APEX speed constant; the fourth is the measured frame luma against an 18%
 * grey card, which is what makes this a statement about the *scene* rather
 * than an arithmetic restatement of the exposure.
 *
 * **The fourth term is the weakest of the four.** The vendor takes its luma
 * from the white balance grid, which is metered before the gains, and
 * normalises it by a bit depth it is told. This takes it from the exposure
 * grid, which is metered *after* the gains and the shading. Either way the
 * difference is a scale factor on one term of a sum of logarithms, so it is a
 * constant offset in stops. Measured: the value holds to 0.16 stops across a
 * 2x change of exposure target and drifts 0.71 when the target pushes the grid
 * towards clipping, against table cells that are stops wide.
 *
 * The scale it divides by is a measurement rather than an inference now, and
 * that took 0.92 stops off this term: a converged loop sits at 17.0% of the
 * grid's full scale, so `log2(luma / 0.18)` is about zero where it used to be
 * about one. Which is what the term is for -- it is meant to say how far the
 * frame is from a mid-grey, not to add a stop to every frame.
 *
 * The two tables want it in different units and neither conversion belongs
 * here. The colour matrices are indexed by `(bv + 32) * 32`, which lifts the
 * photographic range positive and gives it 1/32-stop resolution; the colour
 * LUT's cells are plain stops. Same quantity, two encodings.
 */
inline double brightnessValue(const IPAContext &context, int32_t exposure,
			      int32_t gainCode)
{
	double time = exposure *
		      context.configuration.sensor.lineDuration.get<std::ratio<1>>();
	double iso = context.configuration.lens.baseIso *
		     context.camHelper->gain(gainCode);
	double aperture = context.configuration.lens.aperture;

	/*
	 * Not a brightness of zero -- a brightness that cannot be computed.
	 * The callers clamp into their own tables, and this sits in the middle
	 * of the photographic range rather than at one end of it.
	 */
	if (time <= 0.0 || iso <= 0.0 || aperture <= 0.0)
		return 0.0;

	double bv = 2 * std::log2(aperture) + std::log2(1.0 / time) -
		    std::log2(0.32 * iso);

	if (context.activeState.agc.luma > 0.0)
		bv += std::log2(context.activeState.agc.luma / 0.18);

	return bv;
}

/*
 * The same value for a frame, which is how the colour tables ask for it: they
 * are applied to one frame and index on the exposure that frame was taken
 * with.
 */
inline double brightnessValue(const IPAContext &context,
			      const IPAFrameContext &frameContext)
{
	return brightnessValue(context, frameContext.agc.exposure,
			       frameContext.agc.gainCode);
}

/*
 * And the same value for a statistics buffer, which is not a frame's.  The
 * grids are metered from whichever frame the hardware last completed rather
 * than from the one being prepared, so what indexes an estimate made from them
 * is the exposure the loop is currently holding.
 */
inline double brightnessValue(const IPAContext &context)
{
	return brightnessValue(context, context.activeState.agc.exposure,
			       context.activeState.agc.gainCode);
}

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
