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
 * by clip-limited local histogram equalisation.  That stage's resampling
 * filter is this algorithm's too, because the picture has no other reader.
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

/* Below this the grid is left alone: a curve fitted to nothing is noise. */
constexpr unsigned int kMinSamples = 32;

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
	 * How far a cell's curve is pulled toward the frame's, and whether the
	 * grid is smoothed across cells.  Both are the anti-banding pair, and
	 * both are worth being able to turn off from the command line, because
	 * what they cost is the local contrast this block exists to add.
	 */
	anchor_ = std::clamp(readEnv("EXYNOS_BECORE_LTM_ANCHOR", anchor_), 0.0, 1.0);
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

	for (unsigned int d = 0; d < kLevels; d++)
		knots_[d] = guideInverse(static_cast<double>(d) / (kLevels - 1));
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
	clipLimit_ = tuningData["localClipLimit"].get<double>(clipLimit_);
	filter_ = tuningData["localFilter"].get<double>(filter_);
	guideExponent_ = tuningData["guideExponent"].get<double>(guideExponent_);
	anchor_ = tuningData["anchor"].get<double>(anchor_);

	strength_ = std::clamp(readEnv("EXYNOS_BECORE_LTM_STRENGTH", strength_),
			       0.0, 1.0);
	clipLimit_ = std::max(readEnv("EXYNOS_BECORE_LTM_CLIP", clipLimit_), 1.0);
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
			<< "x" << kLevels << " grid, anchor " << anchor_
			<< (smoothing_ ? " smoothed" : " unsmoothed")
			<< ", guide v^" << guideExponent_
			<< ", strength " << strength_ << ", clip " << clipLimit_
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
	 * The guide curve as a table, because reduce() applies it to every
	 * sample of the thumbnail and the exponent never moves within a
	 * stream.  Sampled rather than interpolated: what it feeds is a
	 * sixteen-bin histogram, so a thousand samples of a monotone curve is
	 * already finer than anything downstream can see.
	 */
	for (unsigned int i = 0; i <= kGuideTable; i++)
		guideTable_[i] = Ltm::guide(static_cast<double>(i) / kGuideTable);

	return 0;
}

/*
 * The application's switch, per request.
 *
 * All this does is record the request; what "off" means is prepare()'s, and it
 * is not "stop sending" -- see there.
 */
void Ltm::queueRequest([[maybe_unused]] IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       [[maybe_unused]] IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	const auto &enable = controls.get(controls::exynos_becore::LocalToneMapping);

	if (enable && *enable != enabled_) {
		enabled_ = *enable;
		LOG(ExynosBECoreLtm, Info)
			<< "Local tone mapping " << (enabled_ ? "on" : "off");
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
 * a sample below the black level really is negative -- so this clamps at zero
 * before the guide curve, which is defined on [0, 1].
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
	coordinates_.resize(static_cast<size_t>(mapColumns_) * mapRows_);

	for (unsigned int row = 0; row < mapRows_; row++)
		for (unsigned int column = 0; column < mapColumns_; column++) {
			double luma =
				(thumbnail.samples[EXYNOS_ISPFE_THUMBNAIL_RED][row][column] +
				 2 * thumbnail.samples[EXYNOS_ISPFE_THUMBNAIL_GREEN][row][column] +
				 thumbnail.samples[EXYNOS_ISPFE_THUMBNAIL_BLUE][row][column]) *
				scale;
			unsigned int at = static_cast<unsigned int>(
				std::clamp(luma, 0.0, 1.0) * kGuideTable);

			coordinates_[static_cast<size_t>(row) * mapColumns_ +
				     column] = guideTable_[at];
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
 * The frame's own tone curve, on the same terms as a cell's.
 *
 * This is what a cell is anchored to, and the anchor is the answer to the one
 * artefact clip-limited local equalisation reliably produces: banding across a
 * flat surface. A ceiling under a lamp is featureless but not uniform, and each
 * cell equalises the histogram of its own window -- so a gradient that a viewer
 * reads as flat puts neighbouring windows' histograms in different places and
 * equalisation turns that difference into a step. Measured on two real frames,
 * two cells that are *both* featureless were getting gains 4.8% apart on
 * average and up to 19% apart, which the hardware then interpolates over a
 * 130-pixel cell. That is the banding.
 *
 * Every cell blending toward the *same* global curve pulls those apart-gains
 * back together, and it does it where the local histogram is least
 * informative: a degenerate one is exactly the case where the frame's own
 * curve is the better estimate. @anchor_ is how far, and it is a trade rather
 * than a fix -- at 1.0 this is a global tone mapper with no local anything.
 * Measured, 0.5 cuts the flat-neighbour step by half and keeps just over half
 * the local contrast; the smoothing pass below takes it down a further third.
 */
void Ltm::global()
{
    std::array<double, kBins> histogram{};
    double population = 0.0;
    double excess = 0.0;
    double limit;

    globalCdf_.fill(0.0);

    for (double p : coordinates_) {
        unsigned int bin = std::min<unsigned int>(
            static_cast<unsigned int>(std::clamp(p, 0.0, 1.0) * kBins),
            kBins - 1);

        histogram[bin] += 1.0;
        population += 1.0;
    }

    if (population < kMinSamples) {
        /* No frame to speak of: the identity, so the anchor pulls nowhere. */
        for (unsigned int bin = 0; bin <= kBins; bin++)
            globalCdf_[bin] = static_cast<double>(bin) / kBins;
        return;
    }

    limit = clipLimit_ * population / kBins;
    for (double &count : histogram) {
        if (count > limit) {
            excess += count - limit;
            count = limit;
        }
    }
    for (double &count : histogram)
        count += excess / kBins;

    for (unsigned int bin = 0; bin < kBins; bin++)
        globalCdf_[bin + 1] = globalCdf_[bin] + histogram[bin] / population;
}

/*
 * Spread each level of the grid over its neighbours.
 *
 * The hardware interpolates between cell centres, so a difference between two
 * cells is already a ramp rather than an edge -- but a ramp 130 pixels wide
 * across a surface the eye reads as uniform is visible, which is what banding
 * is. A separable binomial blur over the 32 x 24 field is the cheapest thing
 * that widens it: after this a difference is spread over @kSmoothRadius cells
 * either side instead of one, and content that really is local survives
 * because a real edge in the picture puts *many* cells on each side of it.
 *
 * Over the grid rather than over the picture. Smoothing the reduced image
 * instead would blur the evidence and leave each cell equalising its own
 * window as before; this smooths the decision.
 *
 * Edges clamp. A cell at the border has no neighbour outside the frame and
 * borrowing the far side's would wrap the top of the picture into the bottom.
 */
void Ltm::smooth()
{
    static const double kernel[2 * kSmoothRadius + 1] = { 1.0, 4.0, 6.0, 4.0, 1.0 };
    static const double weight = 16.0;
    std::vector<double> tmp(cellSlope_.size());

    if (!smoothing_)
        return;

    auto pass = [&](std::vector<double> &field, bool alongRows) {
        for (unsigned int row = 0; row < kRows; row++)
            for (unsigned int column = 0; column < kColumns; column++)
                for (unsigned int d = 0; d < kLevels; d++) {
                    double acc = 0.0;

                    for (int k = -kSmoothRadius; k <= kSmoothRadius; k++) {
                        int r = static_cast<int>(row);
                        int c = static_cast<int>(column);

                        if (alongRows)
                            c = std::clamp(c + k, 0, static_cast<int>(kColumns) - 1);
                        else
                            r = std::clamp(r + k, 0, static_cast<int>(kRows) - 1);

                        acc += kernel[k + kSmoothRadius] *
                               field[(static_cast<size_t>(r) * kColumns + c) *
                                     kLevels + d];
                    }
                    tmp[(static_cast<size_t>(row) * kColumns + column) *
                        kLevels + d] = acc / weight;
                }
        field.swap(tmp);
    };

    pass(cellSlope_, true);
    pass(cellSlope_, false);
    pass(cellBias_, true);
    pass(cellBias_, false);
}

/*
 * One cell's tone curve, as the affine transform each level carries.
 *
 * Clip-limited histogram equalisation, in the guide coordinate rather than in
 * brightness, so that the contrast the transform hands out is spread the way
 * the levels are. The clip is what keeps it a tone mapper rather than a
 * caricature: a cell whose samples all sit in one bin would otherwise have that
 * bin stretched over the whole output range, and clipping it at @clipLimit_
 * times the mean and spreading the excess evenly bounds the local gain there
 * while leaving the rest of the curve near the identity.
 *
 * The result is blended toward the identity by @strength_, and both ends are
 * fixed points whatever either does: black stays black and white stays white,
 * so no cell can clip a highlight or crush a shadow that was not already.
 *
 * The slope is the chord across the level's own interval rather than an
 * analytic derivative, because that is what the hardware interpolates between:
 * a tangent would be right at the knot and wrong halfway to the next one.
 */
void Ltm::mapCell(unsigned int column, unsigned int row,
		  std::array<double, kLevels> &slope,
		  std::array<double, kLevels> &bias) const
{
	std::array<double, kBins> histogram{};
	std::array<double, kBins + 1> cdf{};
	int first, last, firstRow, lastRow;
	double population = 0.0;
	double excess = 0.0;
	double limit;

	/* The cell's own footprint in the reduced picture, plus its margin. */
	first = static_cast<int>(column * mapColumns_ / kColumns) -
		static_cast<int>(kWindowCells * mapColumns_ / kColumns);
	last = static_cast<int>((column + 1 + kWindowCells) * mapColumns_ / kColumns);
	firstRow = static_cast<int>(row * mapRows_ / kRows) -
		   static_cast<int>(kWindowCells * mapRows_ / kRows);
	lastRow = static_cast<int>((row + 1 + kWindowCells) * mapRows_ / kRows);

	for (int y = std::max(firstRow, 0);
	     y < std::min<int>(lastRow, mapRows_); y++)
		for (int x = std::max(first, 0);
		     x < std::min<int>(last, mapColumns_); x++) {
			double p = coordinates_[static_cast<size_t>(y) *
					        mapColumns_ + x];
			unsigned int bin = std::min<unsigned int>(
				static_cast<unsigned int>(p * kBins), kBins - 1);

			histogram[bin] += 1.0;
			population += 1.0;
		}

	if (population < kMinSamples) {
		slope.fill(1.0);
		bias.fill(0.0);
		return;
	}

	limit = clipLimit_ * population / kBins;
	for (double &count : histogram) {
		if (count > limit) {
			excess += count - limit;
			count = limit;
		}
	}
	for (double &count : histogram)
		count += excess / kBins;

	for (unsigned int bin = 0; bin < kBins; bin++)
		cdf[bin + 1] = cdf[bin] + histogram[bin] / population;

	/*
	 * Then toward the frame's own curve, which is what keeps two
	 * featureless neighbours from being handed gains that differ; see
	 * global().
	 */
	for (unsigned int bin = 0; bin <= kBins; bin++)
		cdf[bin] = (1.0 - anchor_) * cdf[bin] + anchor_ * globalCdf_[bin];

	/* The equalised curve in guide coordinates, blended toward identity. */
	auto mapped = [&](double p) {
		double scaled = std::clamp(p, 0.0, 1.0) * kBins;
		unsigned int bin = std::min<unsigned int>(
			static_cast<unsigned int>(scaled), kBins - 1);
		double frac = scaled - bin;
		double equalised = cdf[bin] + frac * (cdf[bin + 1] - cdf[bin]);

		return (1.0 - strength_) * p + strength_ * equalised;
	};

	for (unsigned int d = 0; d < kLevels; d++) {
		double step = 0.5 / (kLevels - 1);
		double p = static_cast<double>(d) / (kLevels - 1);
		double low = std::max(p - step, 0.0);
		double high = std::min(p + step, 1.0);
		double vLow = guideInverse(low);
		double vHigh = guideInverse(high);
		double span = vHigh - vLow;

		if (span <= 0.0) {
			slope[d] = 1.0;
			bias[d] = 0.0;
			continue;
		}

		slope[d] = (guideInverse(mapped(high)) -
			    guideInverse(mapped(low))) / span;
		bias[d] = guideInverse(mapped(p)) - slope[d] * knots_[d];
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
	double gain = 0.0;

	if (!enabled_ || !gridEnabled_)
		return;

	if (!testPattern_) {
		if (!stats ||
		    !(stats->stats_type & EXYNOS_ISPFE_STATS_THUMBNAIL))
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
		dump(stats->thumbnail, stats->frame_sequence);
		if (!reduce(stats->thumbnail))
			return;
	}

	/*
	 * Three passes, and the order is the design: the frame's curve, then
	 * each cell against it, then the field smoothed across cells. Only the
	 * first of the three was ever written, and what the other two were
	 * missing looked like banding across every flat surface.
	 */
	if (!testPattern_)
		global();

	cellSlope_.resize(kCells);
	cellBias_.resize(kCells);

	for (unsigned int row = 0; row < kRows; row++)
		for (unsigned int column = 0; column < kColumns; column++) {
			unsigned int cell = row * kColumns + column;

			if (testPattern_)
				testCell(column, row, slope, bias);
			else
				mapCell(column, row, slope, bias);

			for (unsigned int d = 0; d < kLevels; d++) {
				size_t at = static_cast<size_t>(cell) * kLevels + d;

				cellSlope_[at] = slope[d];
				cellBias_[at] = bias[d];
			}
		}

	/*
	 * Not the test pattern, which is there to put a known shape on the
	 * hardware: smoothing it would round off the very corners it exists to
	 * find.
	 */
	if (!testPattern_)
		smooth();

	for (unsigned int cell = 0; cell < kCellCount; cell++) {
		for (unsigned int d = 0; d < kLevels; d++) {
			size_t at = static_cast<size_t>(cell) * kLevels + d;

			slope[d] = cellSlope_[at];
			bias[d] = cellBias_[at];
		}
		accumulate(cell, slope, bias);
	}

	haveGrid_ = true;

	for (int32_t value : slope_)
		gain += value;
	gain /= slope_.size() * EXYNOS_BECORE_LTM_GRID_ONE;

	LOG(ExynosBECoreLtm, Debug)
		<< "Grid mean gain " << gain << " (the vendor's 27 average 0.81)";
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
