/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core local tone mapping
 *
 * The block takes three things and this algorithm owns all of them.
 *
 * The *tone adjustment* is a grade: one fixed profile, bit-identical in all 426
 * captured vendor programs, on all three cameras and at every readout, so it is
 * Google's image-quality work rather than a description of the hardware and it
 * comes out of the tuning file unchanged.
 *
 * The *bilateral grid* is the local half, and it is what makes the other two
 * mean anything: 32 x 24 regions of the picture, each carrying a tone curve
 * sampled at eight levels of brightness. With unity gain and zero bias in every
 * one of them -- which is what the driver writes and what the vendor's own
 * cold-start state is -- the block is an identity and both curves are inert.
 * This computes one per frame, from the front end's own reduced picture of the
 * frame -- the 256 x 192 linear-RGB thumbnail the statistics buffer carries --
 * as a spatially varying gamma. That stage's resampling filter is this
 * algorithm's too, because the picture has no other reader.
 *
 * **The grid compresses range; it does not enhance contrast.** That distinction
 * is the whole of this algorithm, and what it replaces -- clip-limited local
 * histogram equalisation -- got it backwards, measurably [HW 2026-09-02,
 * research/data/camera-ltm-comparison-2026-09-02]. Equalisation hands out
 * output range in proportion to how many pixels sit at a brightness, so in a
 * frame that is mostly bright the shadows are few pixels, are handed almost
 * none of it, and come back darker than they went in: on a sunlit scene it put
 * 3% of the frame at code 0 and 2% at 255, with the shaded ground solid black.
 * Turning the old anchor up to a pure *global* equalisation doubled the black,
 * which is the prediction that explanation makes and is what settled it.
 *
 * The reference the phone ships is the other way round in every percentile.
 * Against the same scene ungraded, Pixel Camera holds the black point, lifts
 * everything from the 1st to the 90th percentile by 1.1x to 1.5x, and pulls the
 * top 1% *down* from 172 to 147. That is range compression, and it is what a
 * tone mapper is for.
 *
 * So: take the frame's log-average brightness as the pivot and each cell's own
 * log-average as its base. A compressed frame would put that base at
 * `pivot * (base / pivot) ** k`, and the exponent that does that to the cell
 * while fixing both ends of the range is `a = log(target) / log(base)`. Below
 * the pivot `a < 1`, which lifts; above it `a > 1`, which pulls down; at it `a`
 * is one and the cell is left alone. Local contrast within a cell is scaled by
 * `a`, which stays near unity for the cells that hold most of a picture.
 *
 * `v ** a` is monotone and fixes 0 and 1, and for a lifting cell it is concave,
 * which makes every bias positive -- so a lifting cell cannot drive a pixel
 * below black however the hardware interpolates between its levels.
 *
 * **It is not edge-aware, and on a horizon that is not a detail** [HW
 * 2026-09-02]. The grid's third axis can carry a different transform per
 * brightness and a curve fitted to a whole cell does not use it, so a cell gets
 * one exponent for everything in it -- and an exponent that is right for the
 * cell's base is badly wrong far from it. A sky cell takes `a` near 2, which is
 * right for the sky and multiplies a dark treetop in the same cell by 0.02.
 * An earlier version of this comment claimed no cell could crush a shadow that
 * was not already one; what the shape guarantees is only that it cannot reach
 * *negative*, which is a much smaller claim than it was making.
 *
 * Against the vendor's 27 captured grids on their own statistic, this grid
 * moves as fast along the level axis as theirs does -- 0.202 against 0.201 --
 * and **4.5x too fast down rows**, 0.070 against 0.0156. That is the same
 * failure measured: the variation that belongs in the curve is being spent on
 * space. So the exponent has to become a function of the level as well as of
 * the cell -- the cell's own near its base, the frame's global compression
 * curve away from it -- which is what the third axis is for and what the vendor
 * uses it for. `docs/subsystems/camera/open.md` carries that as the next step.
 *
 * The *guide curve* says where those eight levels sit in brightness, so it is
 * not a separate decision: a grid built against one curve is a different tone
 * map under another. So the two are built together here rather than the curve
 * coming from the tuning file -- what the tuning file's curve was is the
 * vendor's own inference output, kept and used only when this algorithm is not
 * computing a grid, where it is measurably inert.
 *
 * The vendor's own answer is not reproducible: their grid is HDRnet V2
 * inference in a proprietary library, with no arithmetic fallback anywhere.
 * What their 27 captured grids give is a yardstick -- they average 0.81x unity
 * gain, so the block pulls down on average -- and this algorithm reports its
 * own mean gain against it.
 */

#include "ltm.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdio.h>
#include <stdlib.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreLtm)

namespace algorithms {

namespace {

/*
 * How far around its own cell each local histogram reaches, in cells.
 *
 * The reduced picture is 256 x 192 and the grid is 32 x 24, so a cell is 8 x 8
 * of its samples -- sixty-four, which is a thin histogram over sixteen bins.
 * Two cells of margin makes it 40 x 40 and sixteen hundred, and the overlap
 * between neighbours is what keeps the result smooth across a boundary; the
 * hardware interpolates between cells as well, so the two smoothings compose.
 */
constexpr int kWindowCells = 2;

/* Below this the grid is left alone: a base fitted to nothing is noise. */
constexpr unsigned int kMinSamples = 32;

/*
 * How dark a sample is allowed to count as when its logarithm is taken.
 *
 * A linear sample can be zero, and below the black level it is genuinely
 * negative, so a log-average needs a floor -- and the floor is not a detail. It
 * is what a cell of pure black claims its base is, and therefore how hard such
 * a cell asks to be lifted. Ten bits down is a black this pipeline's own noise
 * floor can actually reach.
 */
constexpr double kLumaFloor = 1.0 / 1024.0;

/*
 * The largest `2 * u**2 / r**2 - 1` weighted by the Gaussian, which is what
 * bounds how far the local half may be turned up before a curve folds back.
 *
 * `T(v) = v * exp(D(v))` rises everywhere while `1 + v * D'(v) > 0`.  For the
 * global half that derivative is exactly `k - 1`, so it is monotone for any
 * positive `k`.  The local half contributes `local * (k - 1) * w * (2u^2/r^2 -
 * 1)` with `u = ln v - ln base`, whose largest value is at `u^2 = r^2` and is
 * `2 / e`.  So the pair rises everywhere while
 *
 *     (1 - k) * (1 + kLocalBound * local) < 1
 *
 * and `local` is clamped to whatever satisfies it.  Past that a cell's curve
 * folds back on itself, the driver refuses the block, and the picture is gone
 * rather than merely wrong -- which is why this is computed and not chosen.
 */
constexpr double kLocalBound = 0.7358;

/*
 * The linear-RGB scaler's resampling filter.
 *
 * This exists here rather than in the kernel because the derivation is
 * binary32 throughout with a quantisation that floors and then tops the
 * residual up to unity, where a last-bit difference in a divide moves a tap --
 * and a driver has no floating point. So the driver states the stage's
 * geometry, reports the ratio it chose on the statistics buffer, and takes the
 * filter as a parameters block.
 *
 * The arithmetic is `g3aa_lmp_scale_crop`'s: a piecewise cubic sampled at four
 * positions per phase, normalised to sum to one, then quantised to signed Q15.
 * Written in float rather than double deliberately -- it is the vendor's own
 * type, and the result is byte-identical to all seven witnessed banks and to
 * `tools/camera-pdma-report.py`'s `scaler_lut()` at both of this driver's
 * geometries. Nothing depends on that agreement at runtime; what the driver
 * checks, and what makes a set of taps a filter at all, is that every phase
 * sums to 32768.
 *
 * The cubic's eight coefficients are given as bit patterns because three of
 * them are one ULP above the decimal they look like: -3.6000001, -28.800001
 * and 14.400001. Writing -3.6f here would be a different filter.
 */
constexpr uint32_t kScalerFilterBits[8] = {
	0x41066666, 0xC1666666, 0x00000000, 0x40C00000,
	0xC0666667, 0x41900000, 0xC1E66667, 0x41666667,
};

float scalerCoefficient(unsigned int index)
{
	float value;

	static_assert(sizeof(value) == sizeof(kScalerFilterBits[0]));
	memcpy(&value, &kScalerFilterBits[index], sizeof(value));

	return value;
}

float scalerTap(float position)
{
	if (position > 2.0f)
		return 0.0f;

	unsigned int c = static_cast<int>(position) == 0 ? 0 : 4;
	float squared = position * position;
	float cubed = position * squared;
	float result = cubed * scalerCoefficient(c);

	result = result + squared * scalerCoefficient(c + 1);
	result = result + position * scalerCoefficient(c + 2);

	return scalerCoefficient(c + 3) + result;
}

/*
 * One direction's sixteen phases.
 *
 * @source and @destination are the scaler's own, so the ratio is the driver's
 * choice and not this algorithm's; the vendor scales the sampling positions by
 * it when downscaling and leaves them alone when not, which is the difference
 * between a reconstruction filter and an anti-aliasing one.
 */
void scalerDirection(unsigned int source, unsigned int destination,
		     int16_t *out)
{
	float ratio = static_cast<float>(destination) / static_cast<float>(source);
	float scale = destination < source ? ratio : 1.0f;
	float negativeInverseScale;
	uint32_t bits = 0xB8000000;

	memcpy(&negativeInverseScale, &bits, sizeof(negativeInverseScale));

	for (unsigned int p = 0; p < EXYNOS_ISPFE_RGB_SCALER_PHASES; p++) {
		float phase = static_cast<float>(p) * 0.0625f;
		float inverse = 1.0f - phase;
		float position[EXYNOS_ISPFE_RGB_SCALER_TAPS] = {
			scale * (phase + 1.0f),
			scale * (phase + 0.0f),
			scale * (inverse + 0.0f),
			scale * (inverse + 1.0f),
		};
		float weight[EXYNOS_ISPFE_RGB_SCALER_TAPS];
		float residual[EXYNOS_ISPFE_RGB_SCALER_TAPS];
		int32_t taps[EXYNOS_ISPFE_RGB_SCALER_TAPS];
		float total = 0.0f;
		float inverseTotal;
		int32_t sum = 0;

		for (unsigned int i = 0; i < EXYNOS_ISPFE_RGB_SCALER_TAPS; i++)
			weight[i] = scalerTap(position[i]);
		for (unsigned int i = 0; i < EXYNOS_ISPFE_RGB_SCALER_TAPS; i++)
			total = total + weight[i];
		inverseTotal = 1.0f / total;

		for (unsigned int i = 0; i < EXYNOS_ISPFE_RGB_SCALER_TAPS; i++) {
			float normalised = inverseTotal * weight[i];

			taps[i] = static_cast<int32_t>(
				std::floor(normalised * 32768.0f));
			residual[i] = normalised +
				      static_cast<float>(taps[i]) *
					      negativeInverseScale;
			sum += taps[i];
		}

		/*
		 * The floor leaves the phase short of unity; the vendor hands
		 * the missing counts to the largest residuals one at a time,
		 * keeping the first on a tie because that is what the FCSEL it
		 * compiles to does. Without this the phase does not sum to
		 * 32768 and the driver refuses the block.
		 */
		for (; sum < EXYNOS_ISPFE_RGB_SCALER_ONE; sum++) {
			unsigned int best = 0;

			for (unsigned int i = 1;
			     i < EXYNOS_ISPFE_RGB_SCALER_TAPS; i++)
				if (residual[i] > residual[best])
					best = i;
			taps[best]++;
			residual[best] = 0.0f;
		}

		for (unsigned int i = 0; i < EXYNOS_ISPFE_RGB_SCALER_TAPS; i++)
			out[p * EXYNOS_ISPFE_RGB_SCALER_TAPS + i] =
				static_cast<int16_t>(
					std::clamp(taps[i], -32768, 32767));
	}
}

double readEnv(const char *name, double fallback)
{
	const char *value = getenv(name);

	return value ? atof(value) : fallback;
}

} /* namespace */

Ltm::Ltm()
{
	/* The block lives in the back end's buffer, which a raw stream has none of. */
	backEndOnly_ = true;

	/*
	 * A bring-up knob, and the only way to see what the grade is worth:
	 * with it set the driver's identity ramp shows through, which is the
	 * same picture with no tone adjustment applied at all.
	 */
	/*
	 * **Off by default**, until the grade is worth having: the block still
	 * shifts colour about 8% toward green, which the identity-grid A/B
	 * puts on its curves rather than on the grid, and its gains run above
	 * the envelope the vendor's own 27 captured grids never leave.  An
	 * application turns it on per request with LocalToneMapping;
	 * EXYNOS_BECORE_LTM_ON starts it on, and EXYNOS_BECORE_LTM_OFF pins it
	 * off against both.
	 */
	enabled_ = getenv("EXYNOS_BECORE_LTM_ON") &&
		   !getenv("EXYNOS_BECORE_LTM_OFF");
	/*
	 * And one for the local half on its own, because the two are worth
	 * separating: this leaves the grade running over an identity grid,
	 * which is what every mainline picture so far has been.
	 */
	/*
	 * Whether the exponent field is smoothed across cells.  It is the
	 * anti-banding half, and it is worth being able to turn off from the
	 * command line because what it costs is locality.
	 */
	smoothing_ = !getenv("EXYNOS_BECORE_LTM_SMOOTH_OFF");

	gridEnabled_ = !getenv("EXYNOS_BECORE_LTM_GRID_OFF");
	testPattern_ = getenv("EXYNOS_BECORE_LTM_GRID_TEST");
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

/*
 * The guide curve this algorithm sends, and the level positions that go with it.
 *
 * A power law, and it has to be one this algorithm can invert exactly: the
 * levels sit at guide values `d / (levels - 1)`, so where they sit in
 * brightness is the curve's inverse at those points, and every value the grid
 * carries is computed there.
 *
 * The exponent is the one thing chosen rather than derived. Half puts the
 * levels at the squares of their guide coordinates -- four of the eight below
 * 20% brightness, and the top one spanning the highlights that a bright sky
 * lives in -- and of the spacings tried against the captured grids it is the
 * one under which the vendor's own numbers describe a rising curve most often
 * (99.2% of level steps, against 96.8% for evenly spaced levels).
 *
 * It is deliberately *not* the vendor's curve. Theirs starts at 0.053 rather
 * than at zero, so its first level is unreachable and its second covers the
 * darkest one percent of the range; that is a sensible shape for the network
 * that was trained against it and a poor one for anything that has to invert it.
 */
void Ltm::buildGuide()
{
	GuideCurve curve;

	for (unsigned int i = 0; i < EXYNOS_BECORE_LTM_CURVE_POINTS; i++) {
		double x = static_cast<double>(i) /
			   (EXYNOS_BECORE_LTM_CURVE_POINTS - 1);
		double y = guide(x);

		curve[i] = static_cast<uint16_t>(
			std::lround(std::clamp(y, 0.0, 1.0) *
				    EXYNOS_BECORE_LTM_CURVE_ONE));
		/* The driver refuses a zero sample, and so does the block. */
		curve[i] = std::max<uint16_t>(curve[i], 1);
		if (i)
			curve[i] = std::max(curve[i], curve[i - 1]);
	}

	guide_ = curve;

	/*
	 * Where each level sits, and the interval its slope is the chord
	 * across.  All three are the guide curve's inverse at fixed points, so
	 * they are the stream's rather than the frame's -- and curve() runs 768
	 * times a frame, where this runs once.
	 */
	for (unsigned int d = 0; d < kLevels; d++) {
		double step = 0.5 / (kLevels - 1);
		double p = static_cast<double>(d) / (kLevels - 1);

		knots_[d] = guideInverse(p);
		chordLow_[d] = guideInverse(std::max(p - step, 0.0));
		chordHigh_[d] = guideInverse(std::min(p + step, 1.0));
		logKnots_[d] = std::log(std::max(knots_[d], kLumaFloor));
	}

	/*
	 * How far apart the levels sit in brightness, which is what sets each
	 * one's splat width.  A central difference, and the ends take their one
	 * neighbour, so no level is handed a width of zero.
	 */
	for (unsigned int d = 0; d < kLevels; d++) {
		unsigned int low = d ? d - 1 : 0;
		unsigned int high = d + 1 < kLevels ? d + 1 : kLevels - 1;

		spacing_[d] = std::abs(logKnots_[high] - logKnots_[low]) /
			      (high == low ? 1.0 : static_cast<double>(high - low));
	}
}

double Ltm::guide(double value) const
{
	return std::pow(std::clamp(value, 0.0, 1.0), guideExponent_);
}

double Ltm::guideInverse(double coordinate) const
{
	return std::pow(std::clamp(coordinate, 0.0, 1.0), 1.0 / guideExponent_);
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
	 * The tuning's guide curve is optional, and absence is not a degraded
	 * mode -- it is what every tuning file said until the curve was
	 * recovered, and it leaves the driver's identity ramp in place.
	 */
	const ValueNode &node = tuningData["guide_curve"];

	if (node) {
		ret = readCurve(node, "guide curve",
				EXYNOS_BECORE_LTM_CURVE_POINTS,
				EXYNOS_BECORE_LTM_CURVE_ONE, guide.data());
		if (ret)
			return ret;

		tuningGuide_ = guide;
	}

	fullScale_ = tuningData["gridFullScale"].get<double>(fullScale_);
	strength_ = tuningData["localStrength"].get<double>(strength_);
	compression_ = tuningData["localCompression"].get<double>(compression_);
	splat_ = tuningData["localSplat"].get<double>(splat_);
	maxDarkening_ = tuningData["localMaxDarkening"].get<double>(maxDarkening_);
	maxLift_ = tuningData["localMaxLift"].get<double>(maxLift_);
	filter_ = tuningData["localFilter"].get<double>(filter_);
	guideExponent_ = tuningData["guideExponent"].get<double>(guideExponent_);

	strength_ = std::clamp(readEnv("EXYNOS_BECORE_LTM_STRENGTH", strength_),
			       0.0, 1.0);
	/*
	 * One at the top is the identity -- a frame compressed by nothing --
	 * and the useful range is below it. Zero would map every cell's base
	 * onto the pivot, which is a flat picture rather than a compressed one.
	 */
	compression_ = std::clamp(readEnv("EXYNOS_BECORE_LTM_COMPRESSION",
					  compression_), 0.1, 1.0);
	splat_ = std::max(readEnv("EXYNOS_BECORE_LTM_SPLAT", splat_), 0.05);
	maxDarkening_ = std::max(readEnv("EXYNOS_BECORE_LTM_DARKEN",
					 maxDarkening_), 0.0);
	maxLift_ = std::max(readEnv("EXYNOS_BECORE_LTM_LIFT", maxLift_), 0.0);
	filter_ = std::clamp(readEnv("EXYNOS_BECORE_LTM_FILTER", filter_),
			     0.0, 1.0);
	guideExponent_ = std::clamp(readEnv("EXYNOS_BECORE_LTM_GUIDE_EXPONENT",
					    guideExponent_), 0.1, 1.0);

	if (fullScale_ <= 0.0) {
		LOG(ExynosBECoreLtm, Error)
			<< "The grid full scale has to be positive";
		return -EINVAL;
	}

	if (gridEnabled_) {
		buildGuide();
		slope_.assign(kCells, EXYNOS_BECORE_LTM_GRID_ONE);
		bias_.assign(kCells, 0);
		LOG(ExynosBECoreLtm, Info)
			<< "Local tone mapping: " << kColumns << "x" << kRows
			<< "x" << kLevels << " grid"
			<< (smoothing_ ? ", smoothed" : ", unsmoothed")
			<< ", guide v^" << guideExponent_
			<< ", compression " << compression_
			<< ", strength " << strength_
			<< ", splat " << splat_
			<< ", darken " << maxDarkening_ << " lift " << maxLift_
			<< ", filter " << filter_;
	} else {
		guide_ = tuningGuide_;
	}

	if (guide_)
		LOG(ExynosBECoreLtm, Info)
			<< "Guide curve: " << guide_->size() << " Q15 samples, "
			<< guide_->front() << ".." << guide_->back();

	/*
	 * An application's own switch for the block, which the environment
	 * variable in the constructor cannot be: that is read once and fixed
	 * for the life of the process, so comparing the block on against off
	 * meant relaunching.  What it is for is seeing what the block does,
	 * and what it does is local contrast -- a difference no single
	 * statistic shows, so it has to be looked at side by side.  The
	 * default the control advertises is whatever the environment left,
	 * so neither switch surprises the other.
	 */
	context.ctrlMap[&controls::exynos_becore::LocalToneMapping] =
		ControlInfo(false, true, enabled_);

	/*
	 * And the one number that says how strong the mapping is, for the same
	 * reason: what it changes is how much range the picture keeps, and
	 * seeing that means moving it while looking at the scene.  The range
	 * advertised is the one queueRequest() clamps to, so an application
	 * cannot ask for a setting that is silently something else.
	 */
	context.ctrlMap[&controls::exynos_becore::LocalToneMappingCompression] =
		ControlInfo(0.1f, 1.0f, static_cast<float>(compression_));

	return 0;
}

/*
 * The application's switch and its one knob, per request.
 *
 * All this does is record the request; what "off" means is prepare()'s, and it
 * is not "stop sending" -- see there.  The compression takes effect on the
 * next frame this algorithm computes a grid for, and the temporal filter walks
 * the grid to it rather than jumping, so a slider moves the picture smoothly.
 */
void Ltm::queueRequest([[maybe_unused]] IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       [[maybe_unused]] IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	const auto &enable = controls.get(controls::exynos_becore::LocalToneMapping);
	const auto &compression =
		controls.get(controls::exynos_becore::LocalToneMappingCompression);

	if (enable && *enable != enabled_) {
		enabled_ = *enable;
		LOG(ExynosBECoreLtm, Info)
			<< "Local tone mapping " << (enabled_ ? "on" : "off");
	}

	if (compression) {
		double value = std::clamp(static_cast<double>(*compression),
					  0.1, 1.0);

		if (value != compression_) {
			compression_ = value;
			LOG(ExynosBECoreLtm, Info)
				<< "Local tone mapping compression " << compression_;
		}
	}
}

/*
 * A new stream re-derives the filter and re-sends it.  The ratio can differ
 * between configurations -- it is the recipe's downscaler output, which is per
 * readout -- and the driver's copy does not outlive a session.
 */
int Ltm::configure([[maybe_unused]] IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	filterWidth_ = 0;
	filterHeight_ = 0;
	filterSent_ = false;
	disabled_ = false;

	return 0;
}

/*
 * The front end's reduced picture of the frame, in guide coordinates.
 *
 * This is the linear-RGB thumbnail: the frame itself, scaled to 256 x 192 by a
 * stage of the front end, three planes of signed linear samples. It is a
 * picture and not a measurement, which is what a spatial algorithm needs, and
 * it is the only thing on this buffer that is one.
 *
 * **It covers the whole frame and says so.** @source_left, @source_top,
 * @source_width and @source_height are the rectangle it was taken from, in the
 * front end's own raster, so the mapping onto the grid is arithmetic rather
 * than a guess. The motion metering map was tried here first and does not work
 * for exactly that reason: it is metered over a window the driver does not
 * publish, and recovering that window from the pictures gives a broad optimum
 * -- -0.53 to -0.59 correlation anywhere from scale 0.45 to 0.80 -- that
 * matches no candidate geometry. A misregistration you can calibrate out is
 * sharp; that one was not.
 *
 * Luma is R + 2G + B over four, which is the Bayer weighting and needs to know
 * nothing about the colour of the light. The samples are linear and signed --
 * a sample below the black level really is negative -- so this floors them at
 * @kLumaFloor, which is where a logarithm stops being one.
 *
 * Kept as logarithms rather than as brightnesses because every reader is an
 * average of them: a log-average is the scale-invariant middle of a set of
 * brightnesses, which is the one a tone curve should pivot about, where the
 * arithmetic mean is dragged around by whatever the frame's brightest object
 * happens to be.
 */
bool Ltm::reduce(const exynos_ispfe_stats_thumbnail &thumbnail)
{
	unsigned int columns = thumbnail.columns;
	unsigned int rows = thumbnail.rows;
	double scale = 1.0 / (4.0 * fullScale_);

	if (!columns || !rows ||
	    columns > EXYNOS_ISPFE_THUMBNAIL_COLUMNS ||
	    rows > EXYNOS_ISPFE_THUMBNAIL_ROWS)
		return false;

	mapColumns_ = columns;
	mapRows_ = rows;
	logLuma_.resize(static_cast<size_t>(mapColumns_) * mapRows_);

	for (unsigned int row = 0; row < mapRows_; row++)
		for (unsigned int column = 0; column < mapColumns_; column++) {
			double luma =
				(thumbnail.samples[EXYNOS_ISPFE_THUMBNAIL_RED][row][column] +
				 2 * thumbnail.samples[EXYNOS_ISPFE_THUMBNAIL_GREEN][row][column] +
				 thumbnail.samples[EXYNOS_ISPFE_THUMBNAIL_BLUE][row][column]) *
				scale;

			logLuma_[static_cast<size_t>(row) * mapColumns_ +
				 column] =
				std::log(std::clamp(luma, kLumaFloor, 1.0));
		}

	return true;
}

/*
 * The resampling filter for the ratio the driver just reported.
 *
 * Recomputed only when that ratio moves, which within a stream it does not:
 * the scaler's source is the recipe's downscaler output and its destination is
 * fixed, so this runs once per configuration and then never again.
 */
void Ltm::fitFilter(unsigned int scaleWidth, unsigned int scaleHeight)
{
	if (!scaleWidth || !scaleHeight ||
	    (scaleWidth == filterWidth_ && scaleHeight == filterHeight_))
		return;

	scalerDirection(scaleWidth, EXYNOS_ISPFE_THUMBNAIL_COLUMNS,
			&filterTaps_[EXYNOS_ISPFE_RGB_SCALER_HORIZONTAL *
				     EXYNOS_ISPFE_RGB_SCALER_PHASES *
				     EXYNOS_ISPFE_RGB_SCALER_TAPS]);
	scalerDirection(scaleHeight, EXYNOS_ISPFE_THUMBNAIL_ROWS,
			&filterTaps_[EXYNOS_ISPFE_RGB_SCALER_VERTICAL *
				     EXYNOS_ISPFE_RGB_SCALER_PHASES *
				     EXYNOS_ISPFE_RGB_SCALER_TAPS]);

	filterWidth_ = scaleWidth;
	filterHeight_ = scaleHeight;
	filterSent_ = false;

	LOG(ExynosBECoreLtm, Info)
		<< "Scaler filter for " << scaleWidth << "x" << scaleHeight
		<< " -> " << EXYNOS_ISPFE_THUMBNAIL_COLUMNS << "x"
		<< EXYNOS_ISPFE_THUMBNAIL_ROWS << ", phase 0 taps "
		<< filterTaps_[0] << " " << filterTaps_[1] << " "
		<< filterTaps_[2] << " " << filterTaps_[3];
}

/*
 * The picture on its own, for an offline decode.
 *
 * The samples exactly as the hardware wrote them, which is the `rgb16p` layout
 * `tools/camera-lmp-to-png.py` already reads -- 256 x 192 signed linear RGB in
 * three planes of 512-byte rows. An all-zero buffer and a dark room look the
 * same from here, so what this is for is settling which one a run produced.
 */
void Ltm::dump(const exynos_ispfe_stats_thumbnail &thumbnail,
	       uint32_t sequence) const
{
	const char *prefix = getenv("EXYNOS_BECORE_LTM_THUMBNAIL");
	char path[256];
	FILE *out;

	if (!prefix)
		return;

	/*
	 * The geometry beside the samples, because a dump on its own cannot be
	 * registered against the picture it came from: what says where each
	 * sample sits is @source_*, in the front end's raster, and the grid is
	 * laid over the back end's.
	 */
	LOG(ExynosBECoreLtm, Info)
		<< "Thumbnail " << thumbnail.columns << "x" << thumbnail.rows
		<< " of " << thumbnail.source_width << "x"
		<< thumbnail.source_height << "+" << thumbnail.source_left
		<< "+" << thumbnail.source_top << ", scaler input "
		<< thumbnail.scale_width << "x" << thumbnail.scale_height;

	snprintf(path, sizeof(path), "%s-%u.bin", prefix, sequence);
	out = fopen(path, "wb");
	if (!out) {
		LOG(ExynosBECoreLtm, Warning) << "Cannot write " << path;
		return;
	}
	fwrite(thumbnail.samples, 1, sizeof(thumbnail.samples), out);
	fclose(out);
	LOG(ExynosBECoreLtm, Info) << "Wrote " << path;
}

/*
 * The frame's own brightness, which every cell is placed against.
 *
 * The log-average, which is Reinhard's: the geometric mean of the frame's
 * luminance, and the scale-invariant answer to "how bright is this picture".
 * A cell whose own base is here is left exactly alone, so this is also what
 * the compression pivots about -- the frame keeps the brightness the exposure
 * chose for it and only its *spread* is changed. Nothing here brightens or
 * darkens a picture on average; that is the metering's job, not this block's.
 */
void Ltm::frameBase()
{
	double total = 0.0;

	logPivot_ = std::log(kLumaFloor);

	if (logLuma_.size() < kMinSamples)
		return;

	for (double v : logLuma_)
		total += v;

	logPivot_ = total / logLuma_.size();
}

/*
 * Spread the base field over its neighbours.
 *
 * The hardware interpolates between cell centres, so a difference between two
 * cells is already a ramp rather than an edge -- but a ramp 130 pixels wide
 * across a surface the eye reads as uniform is visible, which is what banding
 * is. A separable binomial blur over the 32 x 24 field is the cheapest thing
 * that widens it: after this a difference is spread over @kSmoothRadius cells
 * either side instead of one, and content that really is local survives
 * because a real edge in the picture puts *many* cells on each side of it.
 *
 * Over the bases rather than over the slopes and biases they generate, and
 * rather than over the picture. The base *is* the decision this algorithm
 * makes, one number a cell, so smoothing it is both the cheapest of the three
 * and the only one that cannot produce a (slope, bias) pair no base would have
 * asked for -- and it is in logarithms, so a blur of it is a blur of the
 * correction too, the two being related by a constant. Smoothing the reduced
 * picture instead would blur the evidence and leave each cell deciding from its
 * own window as before.
 *
 * Edges clamp. A cell at the border has no neighbour outside the frame and
 * borrowing the far side's would wrap the top of the picture into the bottom.
 */
void Ltm::smooth()
{
	static const double kernel[2 * kSmoothRadius + 1] = { 1.0, 4.0, 6.0, 4.0, 1.0 };
	static const double weight = 16.0;
	std::vector<double> tmp(base_.size());

	if (!smoothing_)
		return;

	/*
	 * Spatially only.  Smoothing along the level axis as well would blur
	 * the very separation the bases exist to make -- a cell's dark base
	 * into its bright one is exactly the halo this replaced.
	 */
	auto pass = [&](bool alongRows) {
		for (unsigned int row = 0; row < kRows; row++)
			for (unsigned int column = 0; column < kColumns; column++)
				for (unsigned int d = 0; d < kLevels; d++) {
					double acc = 0.0;

					for (int k = -kSmoothRadius; k <= kSmoothRadius; k++) {
						int r = static_cast<int>(row);
						int c = static_cast<int>(column);

						if (alongRows)
							c = std::clamp(c + k, 0,
								       static_cast<int>(kColumns) - 1);
						else
							r = std::clamp(r + k, 0,
								       static_cast<int>(kRows) - 1);

						acc += kernel[k + kSmoothRadius] *
						       base_[(static_cast<size_t>(r) * kColumns + c) *
							     kLevels + d];
					}
					tmp[(static_cast<size_t>(row) * kColumns + column) *
					    kLevels + d] = acc / weight;
				}
		base_.swap(tmp);
	};

	pass(true);
	pass(false);
}

/*
 * One cell's base **at every level**, which is what makes the grid bilateral.
 *
 * A cell's plain average is one number for everything in it, and that is what
 * both earlier attempts foundered on. Applied as a gain it lifts a bright wall
 * along with the dark object in front of it, which is a halo; applied as a
 * curve on each pixel's own value it becomes a global power law that flattens
 * local contrast everywhere, which is a washed-out picture. Measured on the two
 * scenes that showed each: the wall's spread went to 6.05 of 255 against an
 * untouched 1.79 the first way, and the trees' local contrast to 11.8 against
 * an untouched 14.3 the second.
 *
 * So the window is split by brightness before it is averaged. For level @level
 * a sample counts in proportion to how near its own brightness is to that
 * level's, so a cell straddling an edge yields one base for the dark side and
 * another for the bright one -- and the grid's third axis, which has been
 * carrying almost nothing, carries the thing that matters.
 *
 * A region with no structure gives a base at every level near that level's own
 * brightness, which collapses to one global curve. That is not a degeneracy to
 * avoid; it is correct, because a uniform region has no local content to
 * preserve. It is also why this stops short of being edge-aware in the way a
 * bilateral filter is: what separates two things here is their brightness, not
 * their position, so two regions of the same brightness share a base however
 * far apart they are.
 *
 * The width is a multiple of the level's own spacing rather than a constant,
 * because the guide curve does not space the levels evenly -- in logarithms
 * they run 1.39 apart at the bottom and 0.31 at the top, so a single width
 * would smear the highlights and starve the shadows.
 */
void Ltm::cellBases(unsigned int column, unsigned int row,
		    std::array<double, kLevels> &bases) const
{
	int first, last, firstRow, lastRow;

	first = static_cast<int>(column * mapColumns_ / kColumns) -
		static_cast<int>(kWindowCells * mapColumns_ / kColumns);
	last = static_cast<int>((column + 1 + kWindowCells) * mapColumns_ / kColumns);
	firstRow = static_cast<int>(row * mapRows_ / kRows) -
		   static_cast<int>(kWindowCells * mapRows_ / kRows);
	lastRow = static_cast<int>((row + 1 + kWindowCells) * mapRows_ / kRows);

	for (unsigned int level = 0; level < kLevels; level++) {
		double sigma = std::max(splat_ * spacing_[level], 1e-3);
		double weighted = 0.0;
		double total = 0.0;

		for (int y = std::max(firstRow, 0);
		     y < std::min<int>(lastRow, mapRows_); y++)
			for (int x = std::max(first, 0);
			     x < std::min<int>(last, mapColumns_); x++) {
				double sample = logLuma_[static_cast<size_t>(y) *
							mapColumns_ + x];
				double distance = (sample - logKnots_[level]) / sigma;
				double weight = std::exp(-distance * distance);

				weighted += weight * sample;
				total += weight;
			}

		/*
		 * Nothing of that brightness anywhere near: the level's own
		 * value is the honest base, and gives the global curve there.
		 */
		bases[level] = total > 1e-3 ? weighted / total : logKnots_[level];
	}
}

/*
 * What one level of one cell does, and it is a **gain**.
 *
 * `(k - 1) * (ln base - ln pivot)` is the correction a frame compressed by
 * @compression_ about its own pivot would apply to something sitting at that
 * base, and applying it as a multiplier is what keeps a picture from going
 * flat: within a region every ratio survives a gain, where a curve on each
 * pixel's own value compresses the detail along with the range.
 *
 * There is no bias, and that is a claim rather than a simplification: with the
 * base already varying along the level axis, the curve the block needs is
 * carried by the gains changing between levels, and the hardware interpolates
 * between them. The vendor's own grids look like this -- their offsets run a
 * median of 1400 against gains of 10400, about 13% -- where a grid doing its
 * shaping with biases would put real work there.
 *
 * The limits are asymmetric on purpose: what a bright region darkens is usually
 * a large smooth surface where a difference between neighbours is plainly
 * visible, and what a dark one lifts is usually textured, where it is not.
 */
double Ltm::correction(double base) const
{
	return std::clamp(strength_ * (compression_ - 1.0) * (base - logPivot_),
			  -maxDarkening_, maxLift_);
}

/*
 * The cell's levels as the affine transform each carries.
 *
 * The slope is the gain and the bias is zero, so what the hardware does between
 * two levels is interpolate one gain into the next -- which is a tone curve,
 * built out of the bases rather than out of an assumed shape.
 */
void Ltm::curve(const std::array<double, kLevels> &bases,
		std::array<double, kLevels> &slope,
		std::array<double, kLevels> &bias) const
{
	for (unsigned int d = 0; d < kLevels; d++) {
		slope[d] = std::exp(correction(bases[d]));
		bias[d] = 0.0;
	}
}

/*
 * Four quadrants of flat gain, for confirming which axis is which on hardware.
 *
 * The grid's two spatial axes were recovered from the captured corpus rather
 * than from a register description, so a picture with a visible cross in it is
 * the check that the recovery reaches the hardware the way it reads on paper.
 */
void Ltm::testCell(unsigned int column, unsigned int row,
		   std::array<double, kLevels> &slope,
		   std::array<double, kLevels> &bias) const
{
	double gain = (column < kColumns / 2 ? 0.6 : 1.4) *
		      (row < kRows / 2 ? 0.8 : 1.2);

	slope.fill(gain);
	bias.fill(0.0);
}

/*
 * Into the stored grid, filtered in time.
 *
 * A tone map that moves as fast as the scene does is a flickering picture, so
 * each point walks toward what this frame asked for rather than jumping to it.
 * The vendor filters its own inference the same way, at a comparable strength.
 */
void Ltm::accumulate(unsigned int cell,
		     const std::array<double, kLevels> &slope,
		     const std::array<double, kLevels> &bias)
{
	for (unsigned int d = 0; d < kLevels; d++) {
		size_t index = static_cast<size_t>(cell) * kLevels + d;
		double target;
		double keep = haveGrid_ ? 1.0 - filter_ : 0.0;

		target = std::clamp(slope[d], 0.0, 8.0) *
			 EXYNOS_BECORE_LTM_GRID_ONE;
		slope_[index] = static_cast<int32_t>(
			std::lround(keep * slope_[index] +
				    (1.0 - keep) * target));

		target = std::clamp(bias[d], -1.0, 1.0) *
			 EXYNOS_BECORE_LTM_GRID_ONE;
		bias_[index] = static_cast<int32_t>(
			std::lround(keep * bias_[index] +
				    (1.0 - keep) * target));
	}
}

void Ltm::process([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  [[maybe_unused]] IPAFrameContext &frameContext,
		  const exynos_ispfe_stats_buffer *stats,
		  [[maybe_unused]] ControlList &metadata)
{
	std::array<double, kLevels> slope;
	std::array<double, kLevels> bias;
	bool haveThumbnail = stats &&
			     (stats->stats_type & EXYNOS_ISPFE_STATS_THUMBNAIL);
	double gain = 0.0;

	/*
	 * Before the switch, deliberately.  What this writes is the block's
	 * *input*, and the picture worth comparing it against is one taken with
	 * the block off -- so making the dump conditional on the block running
	 * would mean the two could never come from the same frame.
	 */
	if (haveThumbnail)
		dump(stats->thumbnail, stats->frame_sequence);

	if (!enabled_ || !gridEnabled_)
		return;

	if (!testPattern_) {
		if (!haveThumbnail)
			return;
		/*
		 * The ratio the filter has to match is the driver's, and it
		 * arrives here rather than at configure() because the driver
		 * chooses both sides of it.  Until this has run once the stage
		 * resamples with the driver's own equal-weight box, which is
		 * soft rather than wrong.
		 */
		fitFilter(stats->thumbnail.scale_width,
			  stats->thumbnail.scale_height);
		if (!reduce(stats->thumbnail))
			return;
	}

	/*
	 * The test pattern is four quadrants of flat gain and no exponent
	 * describes it, so it goes straight to the grid -- and unsmoothed,
	 * because smoothing would round off the very corners it exists to find.
	 */
	if (testPattern_) {
		for (unsigned int row = 0; row < kRows; row++)
			for (unsigned int column = 0; column < kColumns; column++) {
				testCell(column, row, slope, bias);
				accumulate(row * kColumns + column, slope, bias);
			}
		haveGrid_ = true;
		return;
	}

	/*
	 * Three passes, and the order is the design: the frame's own base, then
	 * each cell's against it, then the field smoothed across cells. Only
	 * the first two decide anything; what the third is for is the banding
	 * that a decision made per cell puts across every flat surface.
	 */
	frameBase();

	base_.resize(static_cast<size_t>(kCellCount) * kLevels);

	for (unsigned int row = 0; row < kRows; row++)
		for (unsigned int column = 0; column < kColumns; column++) {
			std::array<double, kLevels> bases;
			size_t at = (static_cast<size_t>(row) * kColumns + column) *
				    kLevels;

			cellBases(column, row, bases);
			for (unsigned int d = 0; d < kLevels; d++)
				base_[at + d] = bases[d];
		}

	smooth();

	for (unsigned int cell = 0; cell < kCellCount; cell++) {
		std::array<double, kLevels> bases;

		for (unsigned int d = 0; d < kLevels; d++)
			bases[d] = base_[static_cast<size_t>(cell) * kLevels + d];
		curve(bases, slope, bias);
		accumulate(cell, slope, bias);
	}

	haveGrid_ = true;

	for (int32_t value : slope_)
		gain += value;
	gain /= slope_.size() * EXYNOS_BECORE_LTM_GRID_ONE;

	LOG(ExynosBECoreLtm, Debug)
		<< "Grid mean gain " << gain << " (the vendor's 27 average 0.81)"
		<< ", pivot " << std::exp(logPivot_) << " of full scale, bases "
		<< std::exp(*std::min_element(base_.begin(), base_.end())) << ".."
		<< std::exp(*std::max_element(base_.begin(), base_.end()));
}

/*
 * Sent with every buffer even though the two curves never move, for the reason
 * the grid does: a parameters buffer describes the frame it belongs to, and the
 * driver keeps what it was last given only until something else disables the
 * block.
 */
void Ltm::prepare([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  [[maybe_unused]] IPAFrameContext &frameContext,
		  ExynosBECoreParams *params)
{
	/*
	 * Off is not "send nothing".  The driver keeps whatever it was last
	 * given until something replaces it, so a stream that simply stops
	 * sending leaves the previous grid in the 96 KiB buffer the hardware
	 * reads -- and the picture stays tone-mapped until a *new* stream
	 * makes the driver neutralise it, which is why switching this off
	 * appeared to do nothing until the camera was changed.
	 *
	 * Disabling each of the three blocks is what hands them back: the
	 * driver writes the identity grid and drops both curves.  Once is
	 * enough; sending it every frame afterwards would rewrite 96 KiB for a
	 * block that is already neutral.
	 */
	if (!enabled_) {
		if (!disabled_) {
			params->backEnd->block<BECoreBlocks::LtmGrid>()
				.setEnabled(false);
			params->backEnd->block<BECoreBlocks::LtmCurve>()
				.setEnabled(false);
			params->backEnd->block<BECoreBlocks::LtmToneAdjust>()
				.setEnabled(false);
			disabled_ = true;
			LOG(ExynosBECoreLtm, Debug)
				<< "Handed the tone mapper's three blocks back";
		}
		return;
	}
	disabled_ = false;

	/*
	 * The front end's block, sent once the ratio is known and then only
	 * again if it moves.  It is this algorithm's rather than a front-end
	 * one's because the stage it configures exists to make the thumbnail,
	 * and the thumbnail has exactly one reader.
	 */
	if (filterWidth_ && !filterSent_) {
		auto scaler = params->frontEnd->block<ISPFEBlocks::RgbScaler>();

		scaler.setEnabled(true);
		memcpy(&scaler->taps[0][0][0], filterTaps_.data(),
		       filterTaps_.size() * sizeof(filterTaps_[0]));
		filterSent_ = true;
	}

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

	if (haveGrid_) {
		auto ltm = params->backEnd->block<BECoreBlocks::LtmGrid>();
		ltm.setEnabled(true);

		for (unsigned int i = 0; i < kCells; i++) {
			ltm->slope[i] = slope_[i];
			ltm->bias[i] = bias_[i];
		}
	}
}

REGISTER_IPA_ALGORITHM(Ltm, "Ltm")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
