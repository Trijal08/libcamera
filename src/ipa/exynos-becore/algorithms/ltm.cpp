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
 * This computes one per frame from the front end's own reduced picture of the
 * frame -- the 256 x 192 linear-RGB thumbnail the statistics buffer carries.
 * That stage's resampling filter is this algorithm's too, because the picture
 * has no other reader.
 *
 * **The grid compresses range; it does not enhance contrast.** That distinction
 * is the whole of this algorithm, and what it replaces -- clip-limited local
 * histogram equalisation -- got it backwards, measurably [HW 2026-09-02].
 * Equalisation hands out output range in proportion to how many pixels sit at
 * a brightness, so in a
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
 * So: each cell gets a base **per level** -- the log-average of a window around
 * it, weighted by how near each sample's own brightness is to that level's --
 * so a cell straddling an edge yields one base for the dark side and another
 * for the bright one, and the grid's third axis carries the thing that matters.
 * That much is cellBases() and it is unchanged. What a level does with its
 * base is
 *
 *     slope(c, d) = A(d) + B(d) * (base(c, d) - knot(d))
 *     bias(c, d)  = C(d)
 *
 * where A, B and C are twenty-four numbers a frame, predicted from statistics
 * of the reduced picture by the fitted model in ltm_curve_model.h.
 *
 * **Three earlier shapes each pinned something this one frees**, and what says
 * so is the vendor's own tone mapper rather than an argument: its network runs
 * on the phone under a root harness, so its grid for any thumbnail is an
 * answer, and 54,000 of those answers over a corpus of photographs are what
 * this was fitted and scored against.
 *
 * `A(d)` is the frame's global tone curve, free at every level. Every earlier
 * version made the whole grid `exp(k * (base - pivot))` for a single scalar
 * `k`, which is monotone in the base -- and a cell's bases rise with the level,
 * so the gain could only fall as the guide brightened. The vendor's profile is
 * a hump, averaging
 *
 *     0.106  0.456  0.802  0.931  0.979  0.961  0.897  0.766
 *
 * peaking at level 3 to 5, and **not one frame of 200 is monotone
 * non-increasing**. Fitted per frame, the previous shape's own profile
 * correlated **-0.955** with the vendor's: right in magnitude and inverted in
 * shape, which is four rounds of tuning that never produced a picture anyone
 * was happy with, and it is why the recurring complaint was a horizon darkened
 * under a bright sky.
 *
 * `B(d)` is the local half, free of `A`. The split was already there and had
 * been introduced deliberately -- `exp(k * (base - pivot))` factors exactly
 * into `exp(k * (knot - pivot)) * exp(k * (base - knot))`, a global curve times
 * a local term -- but both halves were driven by the same `k`. Here the local
 * term carries its own strength at each level, and it vanishes for a
 * featureless region, whose base is its own knot.
 *
 * `C(d)` is the bias, which was identically zero on the vendor's offsets being
 * "about 13%" of their gains. That whole-grid average hides a monotone
 * dependence on the level: their bias is about 1% of the output at level 2 and
 * **24% at level 7**, so a grid without one cannot reproduce the highlight end
 * at all. The driver does not stand in the way -- it range-checks magnitude
 * and nothing else -- and 40% of the vendor's own level-0 slopes are negative,
 * which is why nothing here clamps a slope at zero.
 *
 * On held-out frames this explains **0.29** of the vendor's scene-dependent
 * grid variance at exposure ratio one, where the shape it replaces explained
 * `0.018`. The ceiling of this same form, with `A`, `B` and `C` fitted per
 * frame against the answer instead of predicted from a histogram, is `0.72`;
 * a distilled convolutional student reaches `0.83` and needs a runtime that
 * this does not. In pictures the gap is much smaller than those suggest,
 * because what a viewer sees is dominated by the global level and the curve's
 * shape: over seven scenes this recovers 80% of the vendor's local-contrast
 * lift against the student's 96%, and raises local contrast in seven of seven
 * where the previous shape raised it in one.
 *
 * The *guide curve* says where those eight levels sit in brightness, so it is
 * not a separate decision but the grid's own abscissa: the same grid under two
 * curves is two different tone maps. So this sends the vendor's, which is what
 * the tuning file carries, and places its own levels by inverting the same one
 * -- and because their curve is a function of the *short* exposure ratio and
 * of nothing in the picture (900 frames of 900 scenes return one curve
 * exactly), sending a constant is exact rather than approximate at the ratio
 * of one their stack settles at.  The *long* ratio, which is what their
 * metering actually moves and what lifts their shadows, moves the grid and
 * not the curve, so this takes it from the AGC every frame and the axis
 * stays put.
 *
 * That is not a free choice, and getting it wrong is expensive in a way no
 * grid statistic shows. An earlier version sent `v ** 0.5` instead, picked for
 * being exactly invertible. Rendering the same grid under the two curves moves
 * the mean level of a picture from 74.4 to 62.7 of 255 -- more than the whole
 * difference between this algorithm and the one it replaces -- because the
 * vendor's curve spends four of its eight levels below 8% brightness and a
 * square root spends four above 18%, so every level's transform lands on the
 * wrong part of the picture. init() therefore checks the tuning file's curve
 * against the model's own copy and refuses to build a grid if they differ.
 */

#include "ltm.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numeric>
#include <stdio.h>
#include <stdlib.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "ltm_curve_model.h"

#ifdef HAVE_HDRNET
#include <hdrnet/ltm_net.h>
#endif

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
 * How far a level's transform may go, and neither end is a taste.
 *
 * The model is a linear regression on a histogram, so a frame unlike anything
 * it was fitted on extrapolates rather than saturating, and the grid carries
 * **one quantisation step for the whole frame**: a single runaway point costs
 * every other point most of its precision.  These bound the extrapolation at
 * a little past what the vendor's own tone mapper does, which over the corpus
 * spans -0.58 to 1.28 at exposure ratio one and -2.86 to 5.81 at ratio four.
 *
 * The lower bound is negative on purpose.  40% of the vendor's level-0 slopes
 * are, the level-0 pair being a signed affine map on an already-crushed value
 * rather than a gain, and the driver checks magnitude alone.
 */
constexpr double kSlopeMin = -4.0;
constexpr double kSlopeMax = 8.0;
constexpr double kBiasLimit = 1.0;

/*
 * One percentile of an already sorted field, between its two neighbours.
 *
 * The linear interpolation the model was fitted through, so the position is
 * `(n - 1) * p / 100` and not one of the half-open conventions: a percentile
 * computed a different way is a different feature, and the coefficients would
 * be for a quantity this no longer computes.
 */
double percentileOf(const std::vector<double> &sorted, double percent)
{
	double position = (sorted.size() - 1) * percent / 100.0;
	size_t low = static_cast<size_t>(position);
	double fraction = position - static_cast<double>(low);

	if (low + 1 >= sorted.size())
		return sorted.back();

	return sorted[low] + fraction * (sorted[low + 1] - sorted[low]);
}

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

const char *readEnvString(const char *name, const char *fallback)
{
	const char *value = getenv(name);

	return value ? value : fallback;
}

double readEnv(const char *name, double fallback)
{
	const char *value = getenv(name);

	return value ? atof(value) : fallback;
}

} /* namespace */

/*
 * Everything the tone mapper needs of the student, and nothing of the library
 * it may or may not have been built against.
 *
 * The shapes are asserted against the runtime's own rather than trusted: the
 * grid is 32 x 24 cells of eight levels with a slope and a bias each, and the
 * network's output is the same numbers in the same order, so if either side
 * ever moves this stops compiling instead of transposing a picture.
 */
class StudentModel
{
public:
	bool load(const std::string &path, std::string &error)
	{
#ifdef HAVE_HDRNET
		network_ = ::ltm::Network::loadFile(path, error);
		return network_ != nullptr;
#else
		(void)path;
		error = "this build has no student runtime";
		return false;
#endif
	}

	void run([[maybe_unused]] const int16_t *image,
		 [[maybe_unused]] const float *condition,
		 [[maybe_unused]] float *grid) const
	{
#ifdef HAVE_HDRNET
		network_->run(image, condition, grid);
#endif
	}

	size_t weightBytes() const
	{
#ifdef HAVE_HDRNET
		return network_->weightBytes();
#else
		return 0;
#endif
	}

	const char *kernel() const
	{
#ifdef HAVE_HDRNET
		return network_->kernel() == ::ltm::Kernel::Neon ? "NEON"
								 : "portable";
#else
		return "none";
#endif
	}

private:
#ifdef HAVE_HDRNET
	static_assert(::ltm::kThumbChannels == EXYNOS_ISPFE_THUMBNAIL_COMPONENTS &&
			      ::ltm::kThumbHeight == EXYNOS_ISPFE_THUMBNAIL_ROWS &&
			      ::ltm::kThumbWidth == EXYNOS_ISPFE_THUMBNAIL_COLUMNS,
		      "the student reads a thumbnail of a different shape");
	static_assert(::ltm::kGridValues ==
			      EXYNOS_BECORE_LTM_GRID_POINTS * 2,
		      "the student writes a grid of a different size");
	std::unique_ptr<::ltm::Network> network_;
#endif
};

Ltm::~Ltm() = default;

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
 * Where the eight levels sit in brightness, from the curve that places them.
 *
 * The grid's third axis is indexed by the *guide curve's output*, so a level is
 * not a brightness until a curve is fixed: it is that curve's inverse at
 * `d / (levels - 1)`. Everything the grid carries is computed at those
 * brightnesses, which is why this and the curve are one decision and not two.
 *
 * Two ends need saying rather than assuming, and both are the vendor's curve
 * being a real measured thing rather than a tidy one. It opens at 0.053, so
 * the lowest level is never reached exactly and clamps to the darkest
 * brightness this arithmetic admits; and it stops at 0.99908 rather than one,
 * so the top level clamps to full scale. Neither is a degeneracy -- the block
 * interpolates from whatever coordinate the curve does produce, and a level
 * below the curve's start still reaches the picture through that
 * interpolation.
 *
 * It runs once per stream where curve() runs 768 times a frame.
 */
void Ltm::placeLevels()
{
	const GuideCurve &curve = *guide_;

	for (unsigned int d = 0; d < kLevels; d++) {
		double p = static_cast<double>(d) / (kLevels - 1);

		knots_[d] = guideInverse(curve, p);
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

/*
 * The brightness at which a curve first reaches a guide coordinate.
 *
 * The curve is its output at %EXYNOS_BECORE_LTM_CURVE_POINTS evenly spaced
 * inputs and readCurve() has already established that it does not decrease, so
 * this is a scan and a linear interpolation.  *First* reaches, deliberately:
 * a curve that saturates -- which the vendor's does at higher exposure ratios
 * -- holds a coordinate over a whole range of brightnesses, and the bottom of
 * that range is the one the levels below it are placed against.
 */
double Ltm::guideInverse(const GuideCurve &curve, double coordinate) const
{
	unsigned int points = EXYNOS_BECORE_LTM_CURVE_POINTS;
	double target = std::clamp(coordinate, 0.0, 1.0) *
			EXYNOS_BECORE_LTM_CURVE_ONE;

	if (target <= curve[0])
		return 0.0;

	for (unsigned int i = 1; i < points; i++) {
		double low = curve[i - 1];
		double high = curve[i];

		if (high < target)
			continue;

		return (static_cast<double>(i - 1) +
			(high > low ? (target - low) / (high - low) : 0.0)) /
		       (points - 1);
	}

	return 1.0;
}

/*
 * How far the curve the tuning file carries is from the one the grid assumes.
 *
 * In samples of %EXYNOS_BECORE_LTM_CURVE_ONE, as the largest single deviation.
 * The two come from the same measurement by different routes -- the tuning's
 * from the block's own captured registers, the model's from the same node's
 * float output rounded -- so they agree to a last bit rather than exactly,
 * and the check has to be a tolerance.
 */
unsigned int Ltm::guideDeviation(const GuideCurve &curve)
{
	unsigned int worst = 0;

	for (unsigned int i = 0; i < EXYNOS_BECORE_LTM_CURVE_POINTS; i++) {
		int model = LtmCurveModel::kGuideCurve[i];
		int difference = std::abs(static_cast<int>(curve[i]) - model);

		worst = std::max(worst, static_cast<unsigned int>(difference));
	}

	return worst;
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
	 * The guide curve, and it is the *axis the grid is written on* rather
	 * than a second grade -- so it is checked against the one the grid's
	 * coefficients were fitted against and not merely read.
	 *
	 * The tuning file is where it belongs: it is the vendor's own captured
	 * register content, and it is byte-identical on all three cameras
	 * because their tone mapper's curve is a function of the requested
	 * exposure ratio and of nothing in the picture -- 900 frames of 900
	 * different scenes return one curve exactly. A tuning file that carries
	 * a different one is describing a different axis, and a grid on the
	 * wrong axis is worse than none: measured, sending this grid under a
	 * `v ** 0.5` curve instead of this one costs more than the whole
	 * difference between this algorithm and the one it replaced.
	 */
	const ValueNode &node = tuningData["guide_curve"];

	if (node) {
		ret = readCurve(node, "guide curve",
				EXYNOS_BECORE_LTM_CURVE_POINTS,
				EXYNOS_BECORE_LTM_CURVE_ONE, guide.data());
		if (ret)
			return ret;

		unsigned int deviation = guideDeviation(guide);

		if (deviation > kGuideTolerance) {
			LOG(ExynosBECoreLtm, Error)
				<< "The tuning's guide curve is " << deviation
				<< " of " << EXYNOS_BECORE_LTM_CURVE_ONE
				<< " from the one the grid model was fitted "
				<< "against, so the grid would be written on "
				<< "an axis it does not describe; sending the "
				<< "curve alone";
			gridEnabled_ = false;
		}

		guide_ = guide;
	} else if (gridEnabled_) {
		/*
		 * Only reachable from a tuning file written before the curve
		 * was recovered.  The model carries its own copy, so the grid
		 * still has an axis -- and saying so is better than quietly
		 * leaving the driver's identity ramp under a real grid.
		 */
		GuideCurve fallback;

		std::copy(std::begin(LtmCurveModel::kGuideCurve),
			  std::end(LtmCurveModel::kGuideCurve),
			  fallback.begin());
		guide_ = fallback;
		LOG(ExynosBECoreLtm, Warning)
			<< "No guide curve in the tuning file; using the "
			<< "grid model's own copy of the vendor's";
	}

	/*
	 * The two that are left.  The guide exponent, the splat width and the
	 * thumbnail's full scale used to be here too, and they are now the
	 * model's: each of them decides what a base *is*, and the fitted
	 * coefficients only mean anything against the bases they were fitted
	 * on.  Trying another value is a refit, not a setting.
	 */
	strength_ = tuningData["localStrength"].get<double>(strength_);
	filter_ = tuningData["localFilter"].get<double>(filter_);

	strength_ = std::clamp(readEnv("EXYNOS_BECORE_LTM_STRENGTH", strength_),
			       0.0, 1.0);
	filter_ = std::clamp(readEnv("EXYNOS_BECORE_LTM_FILTER", filter_),
			     0.0, 1.0);

	/*
	 * Which model computes the grid.  The default is the distilled
	 * student, from the path the tuning file names or the one below when
	 * it names none -- an older tuning file should not silently mean the
	 * weaker model.  EXYNOS_BECORE_LTM_MODEL points it elsewhere and
	 * EXYNOS_BECORE_LTM_PARAMETRIC pins the fitted one, which is how the
	 * two are compared on the same scene without rebuilding.
	 */
	modelPath_ = tuningData["model"].get<std::string>(
		"/lib/firmware/google/tegu/ltm-student-v2.ltmw");
	modelPath_ = readEnvString("EXYNOS_BECORE_LTM_MODEL", modelPath_.c_str());
	if (getenv("EXYNOS_BECORE_LTM_PARAMETRIC"))
		modelPath_.clear();

	if (gridEnabled_) {
		loadStudent();
		placeLevels();
		slope_.assign(kCells, EXYNOS_BECORE_LTM_GRID_ONE);
		bias_.assign(kCells, 0);
		LOG(ExynosBECoreLtm, Info)
			<< "Local tone mapping: " << kColumns << "x" << kRows
			<< "x" << kLevels << " grid"
			<< (smoothing_ ? ", smoothed" : ", unsmoothed")
			<< ", splat " << LtmCurveModel::kSplat
			<< ", strength " << strength_
			<< ", filter " << filter_
			<< (student_ ? ", distilled student" : ", fitted model")
			<< ", TET ratio " << tetRatio_ << ", levels at "
			<< knots_[0] << " " << knots_[1] << " " << knots_[2]
			<< " " << knots_[3] << " " << knots_[4] << " "
			<< knots_[5] << " " << knots_[6] << " " << knots_[7];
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
	context.ctrlMap[&controls::exynos_becore::LocalToneMappingStrength] =
		ControlInfo(0.0f, 1.0f, static_cast<float>(strength_));

	return 0;
}

/*
 * The application's switch and its one knob, per request.
 *
 * All this does is record the request; what "off" means is prepare()'s, and it
 * is not "stop sending" -- see there.  The strength takes effect on the next
 * frame this algorithm computes a grid for, and the temporal filter walks the
 * grid to it rather than jumping, so a slider moves the picture smoothly.
 */
void Ltm::queueRequest([[maybe_unused]] IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       [[maybe_unused]] IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	const auto &enable = controls.get(controls::exynos_becore::LocalToneMapping);
	const auto &strength =
		controls.get(controls::exynos_becore::LocalToneMappingStrength);

	if (enable && *enable != enabled_) {
		enabled_ = *enable;
		LOG(ExynosBECoreLtm, Info)
			<< "Local tone mapping " << (enabled_ ? "on" : "off");
	}

	if (strength) {
		double value = std::clamp(static_cast<double>(*strength),
					  0.0, 1.0);

		if (value != strength_) {
			strength_ = value;
			LOG(ExynosBECoreLtm, Info)
				<< "Local tone mapping strength " << strength_;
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
	double scale = 1.0 / (4.0 * LtmCurveModel::kFullScale);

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
 * The distilled student, if there is one to load.
 *
 * The weights are a data file rather than something compiled in, so that
 * retraining the student is a data change instead of a rebuild of the camera
 * stack -- the same reason the tuning files are data.  The tuning file names
 * the path and the environment can override it; setting it empty, or
 * EXYNOS_BECORE_LTM_PARAMETRIC, pins the fitted model instead, which is how
 * the two are compared on the same scene without rebuilding anything.
 *
 * **Nothing here fails on the model's account.** A missing or unreadable file
 * leaves student_ null and the fitted model runs, which is a weaker tone map
 * and not a broken camera; what would be unacceptable is doing that silently,
 * so both outcomes are logged at Info with the path in them.
 */
bool Ltm::loadStudent()
{
	std::string error;

	if (modelPath_.empty()) {
		LOG(ExynosBECoreLtm, Info)
			<< "Tone mapping model: the fitted parametric one, by request";
		return false;
	}

	student_ = std::make_unique<StudentModel>();
	if (!student_->load(modelPath_, error)) {
		student_.reset();
		LOG(ExynosBECoreLtm, Warning)
			<< "Tone mapping model: " << modelPath_ << ": " << error
			<< "; falling back to the fitted parametric one";
		return false;
	}

	studentGrid_.assign(kCells * 2, 0.0f);
	LOG(ExynosBECoreLtm, Info)
		<< "Tone mapping model: the distilled student from " << modelPath_
		<< ", " << student_->weightBytes() << " bytes of weights, "
		<< student_->kernel() << " kernel";
	return true;
}

/*
 * One frame through the student, straight into the grid.
 *
 * Its input is the statistics buffer's thumbnail *as it stands*: signed 16-bit
 * planar `[component][row][column]` at 3 x 192 x 256, which is exactly the
 * shape and the units the network was distilled on, so there is no conversion
 * here and there must not be one.  What it returns is the grid itself -- eight
 * levels of (slope, bias) per cell -- rather than the twenty-four numbers the
 * fitted model predicts, so the bases, the knots and the smoothing pass have
 * no part in this path at all.
 *
 * The strength knob applies the same way to both, because it is the A/B
 * control rather than a property of either model: it walks the whole grid back
 * toward doing nothing.
 */
bool Ltm::runStudent(const exynos_ispfe_stats_thumbnail &thumbnail)
{
	const float condition[] = {
		static_cast<float>(tetRatio_),
		static_cast<float>(longRatio_),
	};

	/*
	 * The network is a fixed size and the buffer is a fixed array, so a
	 * frame the stage filled only part of would feed it whatever the rest
	 * of the array held.  The driver has produced nothing else so far;
	 * this is here so that if it ever does, the picture changes rather
	 * than becoming quietly wrong.
	 */
	if (thumbnail.columns != EXYNOS_ISPFE_THUMBNAIL_COLUMNS ||
	    thumbnail.rows != EXYNOS_ISPFE_THUMBNAIL_ROWS)
		return false;

	student_->run(&thumbnail.samples[0][0][0], condition, studentGrid_.data());

	for (unsigned int cell = 0; cell < kCellCount; cell++) {
		std::array<double, kLevels> slope;
		std::array<double, kLevels> bias;

		for (unsigned int d = 0; d < kLevels; d++) {
			double gain = studentGrid_[(d * 2 + 0) * kCellCount + cell];
			double offset = studentGrid_[(d * 2 + 1) * kCellCount + cell];

			slope[d] = 1.0 + strength_ * (gain - 1.0);
			bias[d] = strength_ * offset;
		}
		accumulate(cell, slope, bias);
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
 * The grid that came out of it, beside the picture that went in.
 *
 * The pair is what makes this algorithm checkable off the phone: the offline
 * reference recomputes a grid from the same thumbnail, and the two either
 * agree to the last count or name the step that differs. Written under the
 * same switch as the thumbnail, because either alone is half a record.
 *
 * Q20 as the driver takes it, slopes then biases, one `int32` each in the
 * grid's own order -- so a difference is read in the units the block reads,
 * not in a float that has been through a second conversion.
 */
void Ltm::dumpGrid(uint32_t sequence) const
{
	const char *prefix = getenv("EXYNOS_BECORE_LTM_THUMBNAIL");
	char path[256];
	FILE *out;

	if (!prefix)
		return;

	snprintf(path, sizeof(path), "%s-%u.grid", prefix, sequence);
	out = fopen(path, "wb");
	if (!out) {
		LOG(ExynosBECoreLtm, Warning) << "Cannot write " << path;
		return;
	}
	fwrite(slope_.data(), sizeof(slope_[0]), slope_.size(), out);
	fwrite(bias_.data(), sizeof(bias_[0]), bias_.size(), out);
	fclose(out);
	LOG(ExynosBECoreLtm, Info) << "Wrote " << path;
}

/*
 * The frame's own brightness.
 *
 * The log-average, which is Reinhard's: the geometric mean of the frame's
 * luminance, and the scale-invariant answer to "how bright is this picture".
 * It is one of the model's nineteen features, and the one every other feature
 * is a shape around -- the percentiles say how the frame's brightnesses are
 * spread, and this says where they are spread about.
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
 * makes, one number a cell and level, so smoothing it is the cheapest of the
 * three -- and a slope is affine in its base, so blurring the field of bases
 * and blurring the field of slopes are the same operation, which is why this
 * cannot produce a pair no base would have asked for. Smoothing the reduced
 * picture instead would blur the evidence and leave each cell deciding from its
 * own window as before.
 *
 * It is worth about `+0.011` of explained scene-dependent variance against the
 * vendor's grids at exposure ratio one, so it is not only an anti-banding
 * measure: the vendor's own field is smoother than one window per cell.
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
 * they run 2.22 apart at the bottom and 0.61 at the top, so a single width
 * would smear the highlights and starve the shadows.
 *
 * **Every cell at once, by summed-area table**, because the windows overlap
 * five to one and the obvious loop pays for that. Written per cell it is 768
 * windows of 40 x 40 at eight levels -- 9.8 million exponentials a frame, 23 ms
 * of a 34 ms budget, which took the viewfinder from 29.2 to 17.5 fps [HW
 * 2026-09-04]. The weight of a sample at a level does not depend on which cell
 * is asking, so it is computed once for the whole picture, twice accumulated
 * into running sums, and every cell is then four lookups. That is 393,216
 * exponentials instead, one per sample per level, and no inner loop at all.
 *
 * The sums are taken in double and the largest is about 49,152 terms, so the
 * cancellation in a box query costs about 5e-12 of the total -- eleven orders
 * below the Q20 step the grid is written at.
 */
void Ltm::computeBases()
{
	size_t stride = static_cast<size_t>(mapColumns_) + 1;
	size_t table = stride * (static_cast<size_t>(mapRows_) + 1);

	weightSum_.assign(table, 0.0);
	valueSum_.assign(table, 0.0);

	/*
	 * A cell's window, as the half-open interval the per-cell form looped
	 * over: @kWindowCells of margin either side, in samples, clamped to the
	 * picture.  Written out here so the two forms can be read against each
	 * other, since only the summation changed.
	 */
	auto window = [](unsigned int index, unsigned int cells,
			 unsigned int samples, unsigned int *low,
			 unsigned int *high) {
		int margin = static_cast<int>(kWindowCells * samples / cells);
		int first = static_cast<int>(index * samples / cells) - margin;
		int last = static_cast<int>((index + 1 + kWindowCells) *
					    samples / cells);

		*low = static_cast<unsigned int>(
			std::clamp(first, 0, static_cast<int>(samples)));
		*high = static_cast<unsigned int>(
			std::clamp(last, 0, static_cast<int>(samples)));
	};

	for (unsigned int level = 0; level < kLevels; level++) {
		double sigma = std::max(LtmCurveModel::kSplat * spacing_[level],
					1e-3);
		double inverse = 1.0 / sigma;

		/*
		 * The running sums, inclusive of everything above and to the
		 * left, with a zero row and column so a query needs no bounds
		 * test.
		 */
		for (unsigned int y = 0; y < mapRows_; y++) {
			double weightRow = 0.0;
			double valueRow = 0.0;
			const double *line =
				&logLuma_[static_cast<size_t>(y) * mapColumns_];
			double *weightOut = &weightSum_[(y + 1) * stride + 1];
			double *valueOut = &valueSum_[(y + 1) * stride + 1];
			const double *weightAbove = &weightSum_[y * stride + 1];
			const double *valueAbove = &valueSum_[y * stride + 1];

			for (unsigned int x = 0; x < mapColumns_; x++) {
				double sample = line[x];
				double distance = (sample - logKnots_[level]) *
						  inverse;
				double weight = std::exp(-distance * distance);

				weightRow += weight;
				valueRow += weight * sample;
				weightOut[x] = weightAbove[x] + weightRow;
				valueOut[x] = valueAbove[x] + valueRow;
			}
		}

		for (unsigned int row = 0; row < kRows; row++) {
			unsigned int top, bottom;

			window(row, kRows, mapRows_, &top, &bottom);

			for (unsigned int column = 0; column < kColumns; column++) {
				unsigned int left, right;
				window(column, kColumns, mapColumns_, &left,
				       &right);
				auto box = [&](const std::vector<double> &sum) {
					return sum[bottom * stride + right] -
					       sum[top * stride + right] -
					       sum[bottom * stride + left] +
					       sum[top * stride + left];
				};
				double total = box(weightSum_);
				size_t at = (static_cast<size_t>(row) * kColumns +
					     column) * kLevels + level;

				/*
				 * Nothing of that brightness anywhere near: the
				 * level's own value is the honest base, and
				 * gives the global curve there.
				 */
				base_[at] = total > 1e-3
					? box(valueSum_) / total
					: logKnots_[level];
			}
		}
	}
}

/*
 * This frame's twenty-four numbers: `A`, `B` and `C` at each of eight levels.
 *
 * The whole of what the frame decides, and it is decided from a histogram --
 * thirteen percentiles of the reduced picture's log-luma, its log-average and
 * its spread, and the short exposure ratio, standardised and run through the
 * fitted regression in ltm_curve_model.h.  The *long* exposure ratio, from the
 * AGC's shadow metering, chooses the regression: there is one coefficient
 * table per long ratio the vendor's network was queried at, and the frame's
 * ratio interpolates between the two nearest in its logarithm.  That axis is
 * the lever -- on the vendor's phone it runs 1.2x to 8x and takes the settled
 * grid's mean slope from 0.8 to 2.4 -- and a single regression over it was
 * tried first and lost most of the within-ratio fit.  Nothing about
 * *where* anything is enters here; the spatial half is entirely the bases,
 * which is what makes this a curve model and the grid bilateral.
 *
 * The features have to be the model's own, to the convention: the percentiles
 * are interpolated the way it was fitted, the spread is the population
 * standard deviation and not the sample one, and the order is the order the
 * coefficient columns are in.  A feature computed a defensible other way is a
 * different quantity with the same name, and the failure is a plausible wrong
 * grid rather than an error.
 */
void Ltm::frameCoefficients()
{
	std::array<double, LtmCurveModel::kColumns> feature;
	std::vector<double> sorted(logLuma_);
	double ratio = std::log(std::max(tetRatio_, 1.0));
	double spread = 0.0;
	unsigned int at = 0;

	std::sort(sorted.begin(), sorted.end());

	for (double sample : logLuma_)
		spread += (sample - logPivot_) * (sample - logPivot_);
	spread = std::sqrt(spread / logLuma_.size());

	for (unsigned int i = 0; i < LtmCurveModel::kPercentileCount; i++)
		feature[at++] = percentileOf(sorted, LtmCurveModel::kPercentiles[i]);

	feature[at++] = logPivot_;
	feature[at++] = spread;
	feature[at++] = ratio;
	feature[at++] = ratio * logPivot_;
	feature[at++] = ratio * spread;
	feature[at++] = ratio * ratio;
	ASSERT(at == LtmCurveModel::kFeatures);

	for (unsigned int i = 0; i < LtmCurveModel::kFeatures; i++)
		feature[i] = (feature[i] - LtmCurveModel::kFeatureMean[i]) /
			     LtmCurveModel::kFeatureStd[i];

	/* The intercept, which is why there is one column more than features. */
	feature[LtmCurveModel::kFeatures] = 1.0;

	/*
	 * Which two tables, and how far between them: linear in the logarithm
	 * of the long ratio, the way the fit scored itself, and clamped to the
	 * outermost table beyond the range the network was queried at.
	 */
	constexpr unsigned int last = LtmCurveModel::kLongRatioCount - 1;
	double wanted = std::log(std::max(longRatio_, 1.0));
	unsigned int lower = 0;
	double blend = 0.0;

	while (lower < last &&
	       wanted >= std::log(LtmCurveModel::kLongRatios[lower + 1]))
		lower++;
	if (lower < last) {
		double from = std::log(LtmCurveModel::kLongRatios[lower]);
		double to = std::log(LtmCurveModel::kLongRatios[lower + 1]);
		blend = std::clamp((wanted - from) / (to - from), 0.0, 1.0);
	}
	unsigned int upper = std::min(lower + 1, last);

	for (unsigned int d = 0; d < kLevels; d++) {
		auto blended = [&](const double (*table)[kLevels][LtmCurveModel::kColumns]) {
			double low = std::inner_product(feature.begin(), feature.end(),
							table[lower][d], 0.0);
			double high = std::inner_product(feature.begin(), feature.end(),
							 table[upper][d], 0.0);
			return (1.0 - blend) * low + blend * high;
		};
		levelA_[d] = blended(LtmCurveModel::kA);
		levelB_[d] = blended(LtmCurveModel::kB);
		levelC_[d] = blended(LtmCurveModel::kC);
	}
}

/*
 * The cell's levels as the affine transform each carries.
 *
 * `A(d)` is the frame's own curve at this level and `B(d)` is how much of the
 * cell's departure from that level's knot reaches the output, so a region with
 * nothing of that brightness in it -- whose base cellBases() honestly leaves at
 * the knot -- gets the frame's curve exactly, and a region darker or brighter
 * than the level it is being asked about departs from it in proportion.  The
 * bias is the frame's, one number a level: negligible in the shadows and a
 * quarter of the output at the top, which is what the vendor's own grids do
 * and what a grid holding zero there cannot.
 *
 * @strength_ walks the pair back toward the identity rather than toward some
 * other tone curve, which is what makes it an A/B knob: at zero this is unity
 * gain and no bias, which is the block doing nothing.
 */
void Ltm::curve(const std::array<double, kLevels> &bases,
		std::array<double, kLevels> &slope,
		std::array<double, kLevels> &bias) const
{
	for (unsigned int d = 0; d < kLevels; d++) {
		double gain = levelA_[d] +
			      levelB_[d] * (bases[d] - logKnots_[d]);

		slope[d] = 1.0 + strength_ * (gain - 1.0);
		bias[d] = strength_ * levelC_[d];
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

		target = std::clamp(slope[d], kSlopeMin, kSlopeMax) *
			 EXYNOS_BECORE_LTM_GRID_ONE;
		slope_[index] = static_cast<int32_t>(
			std::lround(keep * slope_[index] +
				    (1.0 - keep) * target));

		target = std::clamp(bias[d], -kBiasLimit, kBiasLimit) *
			 EXYNOS_BECORE_LTM_GRID_ONE;
		bias_[index] = static_cast<int32_t>(
			std::lround(keep * bias_[index] +
				    (1.0 - keep) * target));
	}
}

void Ltm::process([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const exynos_ispfe_stats_buffer *stats,
		  [[maybe_unused]] ControlList &metadata)
{
	std::array<double, kLevels> slope;
	std::array<double, kLevels> bias;
	bool haveThumbnail = stats &&
			     (stats->stats_type & EXYNOS_ISPFE_STATS_THUMBNAIL);
	double gain = 0.0;

	/*
	 * The AGC metered this frame's grid before this ran -- it is ahead of
	 * this in the tuning file's order, which is the order process() runs
	 * -- so the ratio is the frame's own, from the same statistics buffer
	 * the thumbnail below came out of.
	 */
	longRatio_ = std::max(frameContext.agc.longRatio, 1.0);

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
		 * soft rather than wrong.  Both models read the same
		 * thumbnail, so this belongs in front of the choice between
		 * them.
		 */
		fitFilter(stats->thumbnail.scale_width,
			  stats->thumbnail.scale_height);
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
	 * The student first when there is one.  It writes the grid whole, so
	 * everything below -- the bases, the knots, the smoothing pass -- is
	 * the fitted model's alone and does not run.
	 */
	bool viaStudent = student_ && runStudent(stats->thumbnail);

	if (!viaStudent) {
		if (student_ && !studentFailed_) {
			studentFailed_ = true;
			LOG(ExynosBECoreLtm, Warning)
				<< "The student refused a frame; the fitted "
				<< "model has this one and any like it";
		}
		if (!reduce(stats->thumbnail))
			return;

		/*
		 * Three passes, and the order is the design: the frame's own
		 * base, then each cell's against it, then the field smoothed
		 * across cells. Only the first two decide anything; what the
		 * third is for is the banding that a decision made per cell
		 * puts across every flat surface.
		 */
		frameBase();
		frameCoefficients();

		base_.resize(static_cast<size_t>(kCellCount) * kLevels);
		computeBases();
		smooth();

		for (unsigned int cell = 0; cell < kCellCount; cell++) {
			std::array<double, kLevels> bases;

			for (unsigned int d = 0; d < kLevels; d++)
				bases[d] = base_[static_cast<size_t>(cell) * kLevels + d];
			curve(bases, slope, bias);
			accumulate(cell, slope, bias);
		}
	}

	haveGrid_ = true;
	dumpGrid(stats->frame_sequence);

	for (int32_t value : slope_)
		gain += value;
	gain /= slope_.size() * EXYNOS_BECORE_LTM_GRID_ONE;

	/*
	 * The second half of this names quantities only the fitted model
	 * computes, so it is only printed when that is what ran: on the
	 * student's path base_ is empty and min_element of an empty vector is
	 * not a diagnostic, it is undefined behaviour.
	 */
	if (viaStudent) {
		LOG(ExynosBECoreLtm, Debug)
			<< "Grid mean gain " << gain
			<< " (the vendor's own average 0.75 at ratio one, 2.4 "
			<< "at a long ratio of six), long ratio " << longRatio_
			<< ", from the distilled student";
		return;
	}

	LOG(ExynosBECoreLtm, Debug)
		<< "Grid mean gain " << gain
		<< " (the vendor's own average 0.75 at ratio one, 2.4 at a long "
		<< "ratio of six), long ratio " << longRatio_
		<< ", pivot " << std::exp(logPivot_) << " of full scale, bases "
		<< std::exp(*std::min_element(base_.begin(), base_.end())) << ".."
		<< std::exp(*std::max_element(base_.begin(), base_.end()))
		<< ", level gains " << levelA_[0] << " " << levelA_[1] << " "
		<< levelA_[2] << " " << levelA_[3] << " " << levelA_[4] << " "
		<< levelA_[5] << " " << levelA_[6] << " " << levelA_[7];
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
