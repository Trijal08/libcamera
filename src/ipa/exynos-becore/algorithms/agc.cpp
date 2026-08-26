/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core auto exposure
 *
 * Mean relative luminance over the front end's exposure grid, and a damped
 * proportional step towards a target. Deliberately the simplest thing that
 * closes the loop.
 *
 * `libipa`'s AgcMeanLuminance is what this should become and cannot yet: it
 * wants a Histogram, and the statistics interface publishes two 64x48 grids of
 * per-region sums and counts and nothing else. The hardware *does* produce a
 * per-pixel RGBY histogram -- LMP writes it to memory on every frame through a
 * gate the driver already sets -- so this is a temporary state rather than a
 * standing one, and the swap when it is published is inside this file.
 */

#include "agc.h"

#include <algorithm>
#include <cmath>
#include <stdlib.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreAgc)

namespace algorithms {

int Agc::init(IPAContext &context, const ValueNode &tuningData)
{
	target_ = tuningData["relativeLuminanceTarget"].get<double>(target_);
	damping_ = tuningData["damping"].get<double>(damping_);
	fullScale_ = tuningData["gridFullScale"].get<double>(fullScale_);

	/*
	 * Bring-up knobs rather than an interface, kept because the target and
	 * the full scale are both readings rather than facts and sweeping them
	 * is how the brightness value the colour table uses was checked.
	 */
	if (const char *env = getenv("EXYNOS_BECORE_AGC_TARGET"))
		target_ = atof(env);
	if (const char *env = getenv("EXYNOS_BECORE_AGC_MAX"))
		fullScale_ = atof(env);
	enabled_ = !getenv("EXYNOS_BECORE_AGC_OFF");

	if (target_ <= 0.0 || fullScale_ <= 0.0) {
		LOG(ExynosBECoreAgc, Error)
			<< "The luminance target and the grid full scale have"
			   " to be positive";
		return -EINVAL;
	}

	registerControls(context);

	mode_ = tuningData["meteringMode"].get<int32_t>(controls::MeteringMatrix);
	context.ctrlMap[&controls::AeMeteringMode] =
		ControlInfo(controls::AeMeteringModeValues, mode_);

	return 0;
}

int Agc::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	const IPASessionConfiguration &config = context.configuration;

	/*
	 * The control's own default, not its minimum. Seeding at the minimum
	 * hands the sensor one line of exposure on the first step, and a loop
	 * that starts from black takes a second to climb out of it -- if it
	 * climbs out at all.
	 */
	context.activeState.agc.exposure = config.sensor.defExposure;
	context.activeState.agc.gainCode = config.sensor.defGainCode;
	context.activeState.agc.luma = 0.0;

	registerControls(context);

	return 0;
}

/*
 * The exposure and gain ranges, which are the sensor's rather than this
 * algorithm's.
 *
 * Registered from init() as well as configure() so that a camera advertises
 * real limits before anything has configured it -- the IPA is handed the
 * sensor's own description at init for exactly this -- and again afterwards,
 * because a mode change moves the line duration these are expressed in.
 */
void Agc::registerControls(IPAContext &context) const
{
	const IPASessionConfiguration &config = context.configuration;
	double lineDuration = config.sensor.lineDuration.get<std::micro>();

	context.ctrlMap[&controls::ExposureTime] =
		ControlInfo(static_cast<int32_t>(config.sensor.minExposure * lineDuration),
			    static_cast<int32_t>(config.sensor.maxExposure * lineDuration),
			    static_cast<int32_t>(config.sensor.defExposure * lineDuration));
	context.ctrlMap[&controls::AnalogueGain] =
		ControlInfo(static_cast<float>(context.camHelper->gain(config.sensor.minGainCode)),
			    static_cast<float>(context.camHelper->gain(config.sensor.maxGainCode)),
			    static_cast<float>(context.camHelper->gain(config.sensor.defGainCode)));
}

/*
 * The weight of each metering region, which is the whole of what a metering
 * mode is.
 *
 * This grid has 64 x 48 regions where the hardware libipa's AgcMeanLuminance
 * was written against has a few dozen, so the modes can be described rather
 * than tabulated: a tuning file with 3,072 weights in it would be a table
 * nobody could read or check, and every shape worth having is a function of
 * where the region sits.
 *
 * The falloff is on the *normalised* radius -- distance from the centre over
 * the distance to the corner -- so a mode means the same thing at any grid
 * size and at any aspect ratio, which matters here because the chain crop
 * changes both.
 */
void Agc::buildWeights(unsigned int rows, unsigned int columns) const
{
	if (weightRows_ == rows && weightColumns_ == columns &&
	    weightMode_ == mode_)
		return;

	weights_.resize(static_cast<size_t>(rows) * columns);

	for (unsigned int row = 0; row < rows; row++) {
		for (unsigned int col = 0; col < columns; col++) {
			/* Region centres in [-1, 1] on each axis. */
			double y = rows > 1 ? (2.0 * row + 1.0) / rows - 1.0 : 0.0;
			double x = columns > 1 ? (2.0 * col + 1.0) / columns - 1.0 : 0.0;
			double r = std::hypot(x, y) / std::sqrt(2.0);
			double w;

			switch (mode_) {
			case controls::MeteringCentreWeighted:
				/*
				 * Unity at the centre falling to a fifth at the
				 * corners, smoothly. A cosine rather than a
				 * cliff, so that a subject drifting across the
				 * frame moves the exposure gradually instead of
				 * stepping it as it crosses a boundary.
				 */
				w = 0.2 + 0.8 * (1.0 + std::cos(std::min(r, 1.0) * M_PI)) / 2.0;
				break;

			case controls::MeteringSpot:
				/*
				 * The middle sixth of the frame's diagonal, and
				 * nothing outside it. A hard edge is what a
				 * spot meter is for -- the point is to exclude
				 * the surround, not to taper into it.
				 */
				w = r <= 1.0 / 6.0 ? 1.0 : 0.0;
				break;

			default:
				w = 1.0;
				break;
			}

			weights_[static_cast<size_t>(row) * columns + col] = w;
		}
	}

	/*
	 * A mode that weighted nothing would divide by zero further down, and
	 * on a grid small enough that the spot rounds away to nothing that is
	 * reachable rather than theoretical.
	 */
	double total = 0.0;
	for (double w : weights_)
		total += w;
	if (total <= 0.0) {
		LOG(ExynosBECoreAgc, Warning)
			<< "Metering mode " << mode_ << " weights no region of a "
			<< columns << "x" << rows << " grid; metering flat";
		std::fill(weights_.begin(), weights_.end(), 1.0);
	}

	weightRows_ = rows;
	weightColumns_ = columns;
	weightMode_ = mode_;
}

/*
 * Per channel over the whole grid rather than per region: this grid counts per
 * colour, and a region where a channel saw nothing usable contributes to
 * neither sum nor count. Accumulating per region and dividing by a count of
 * *contributions* looks equivalent and is not -- when a dark frame leaves only
 * a handful of regions with any usable samples at all, the weights no longer
 * add to one and the answer runs away by orders of magnitude, which is exactly
 * what it did.
 *
 * The grid is metered after lens shading correction and excludes dark and
 * saturated samples from its sums rather than clamping them in.
 */
double Agc::meter(const exynos_ispfe_stats_ae &ae) const
{
	/*
	 * Signed, because a region darker than the black level pedestal sums
	 * below zero and the grid says so -- see the note on @sum in the uapi
	 * header. Accumulating these unsigned turns each such region into about
	 * 4.29 billion, and a loop metering through that drives the exposure to
	 * the sensor's minimum and cannot climb out.
	 */
	uint64_t dark[4] = {};
	uint64_t saturated[4] = {};

	unsigned int rows = std::min<unsigned int>(ae.header.rows,
						   EXYNOS_ISPFE_STATS_ROWS);
	unsigned int columns = std::min<unsigned int>(ae.header.columns,
						      EXYNOS_ISPFE_STATS_COLUMNS);

	buildWeights(rows, columns);

	/*
	 * The sums are weighted and the counts are weighted with them, so what
	 * comes out is still a mean of samples -- a weighted sum over an
	 * unweighted count would be a different quantity that happened to have
	 * the same units, and it would move with the mode even on a flat field.
	 */
	double sums[4] = {};
	double counts[4] = {};

	for (unsigned int row = 0; row < rows; row++) {
		for (unsigned int col = 0; col < columns; col++) {
			const exynos_ispfe_stats_ae_region &region =
				ae.regions[row * EXYNOS_ISPFE_STATS_COLUMNS + col];
			double w = weights_[static_cast<size_t>(row) * columns + col];

			for (unsigned int c = 0; c < 4; c++) {
				sums[c] += w * region.sum[c];
				counts[c] += w * region.usable_count[c];
				dark[c] += region.dark_count[c];
				saturated[c] += region.saturated_count[c];
			}
		}
	}

	/* Rec.601 over the four Bayer sites, the two greens averaged. */
	static constexpr double kWeights[4] = {
		0.299, 0.587 / 2, 0.587 / 2, 0.114
	};

	double total = 0.0;
	double weight = 0.0;

	for (unsigned int c = 0; c < 4; c++) {
		if (counts[c] <= 0.0)
			continue;

		total += kWeights[c] * sums[c] / counts[c];
		weight += kWeights[c];
	}

	if (weight <= 0.0)
		return -1.0;

	/*
	 * The counts are what the metering thresholds decide, and reporting
	 * them is what makes a threshold sweep a measurement: at a saturation
	 * threshold T, `saturated` is how many samples of the frame sit above
	 * T, so sweeping T walks the frame's cumulative distribution one
	 * capture at a time.
	 */
	LOG(ExynosBECoreAgc, Debug)
		<< "Grid mean " << (total / weight) << " units, mode " << mode_
		<< "; red " << saturated[0] << " saturated, " << dark[0]
		<< " dark of " << (static_cast<uint64_t>(rows) * columns * 729);

	return total / weight / fullScale_;
}

void Agc::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const exynos_ispfe_stats_buffer *stats,
		  [[maybe_unused]] ControlList &metadata)
{
	if (!stats || !(stats->stats_type & EXYNOS_ISPFE_STATS_AE))
		return;

	/*
	 * The histogram, which the exposure loop does not use yet: what it is
	 * for is the quantile constraints libipa's AgcMeanLuminance applies,
	 * and adopting that is a separate step. Reported so that the decode is
	 * checkable against a picture -- a distribution whose quantiles do not
	 * move with the exposure would not be one.
	 */
	if (stats->stats_type & EXYNOS_ISPFE_STATS_HISTOGRAM) {
		const exynos_ispfe_stats_histogram &h = stats->histogram;
		const uint32_t *bins = h.bins[EXYNOS_ISPFE_HISTOGRAM_LUMA];
		uint64_t total = h.total[EXYNOS_ISPFE_HISTOGRAM_LUMA];
		uint64_t seen = 0;
		unsigned int q[3] = {};
		unsigned int at = 0;
		static constexpr double kQuantiles[3] = { 0.5, 0.9, 0.99 };

		for (unsigned int b = 0; b < EXYNOS_ISPFE_HISTOGRAM_BINS; b++) {
			seen += bins[b];
			while (at < 3 && total &&
			       seen >= static_cast<uint64_t>(kQuantiles[at] * total))
				q[at++] = b;
		}

		LOG(ExynosBECoreAgc, Debug)
			<< "Luma histogram " << total << " samples, median bin "
			<< q[0] << ", p90 " << q[1] << ", p99 " << q[2]
			<< " of " << EXYNOS_ISPFE_HISTOGRAM_BINS;
	}

	double luma = meter(stats->ae);
	if (luma < 0.0)
		return;

	/*
	 * **A relative luminance above one is not a measurement**, and refusing
	 * it is what stops this loop eating itself.
	 *
	 * The quantity is a mean sample over the grid's own full scale, so it
	 * cannot exceed one. The first statistics buffers of a stream report
	 * means two to three orders of magnitude above it -- their counts are
	 * exactly right and their sums are far past what the data width can
	 * hold -- and a loop that believes them cuts the exposure by a third
	 * every frame until it reaches the floor, where the readings are worst
	 * and it can never climb out.
	 *
	 * That is a **one-way trap**, and it is what "the camera goes black
	 * sometimes" was: it survives restarting the application, and setting
	 * the exposure back by hand recovers it instantly.
	 *
	 * Holding still is the right answer to an impossible reading. The
	 * exposure stays where it was and the log says why, instead of the
	 * picture going black for a reason nothing reports.
	 */
	if (luma > 1.0) {
		LOG(ExynosBECoreAgc, Warning)
			<< "Grid reports a relative luminance of " << luma
			<< ", which is above full scale; holding the exposure";
		return;
	}

	/*
	 * How far this frame sits from an 18% grey card is the fourth term of
	 * the brightness value the colour table is indexed by, so it is kept
	 * whether or not the loop runs.
	 */
	context.activeState.agc.luma = luma;
	frameContext.agc.luma = luma;

	if (!enabled_)
		return;
	if (luma <= 0.0)
		luma = 1.0 / fullScale_;

	const IPASessionConfiguration &config = context.configuration;

	/*
	 * Step against where the sensor actually was for the frame these
	 * statistics describe, rather than where this last asked it to be.
	 */
	int32_t was = frameContext.sensor.exposure;
	double gain = context.camHelper->gain(frameContext.sensor.gainCode);

	double want = target_ / luma;
	want = 1.0 + (want - 1.0) * damping_;

	/*
	 * Exposure first and gain second, which is the ordinary preference:
	 * time costs motion blur and gain costs noise, and a still scene would
	 * rather have the blur. Gain only moves once exposure is against a
	 * limit, and it moves in *gain* rather than in the code that carries
	 * it -- the sensor helper is the conversion.
	 */
	double exposure = was * want;

	if (exposure > config.sensor.maxExposure) {
		gain *= exposure / config.sensor.maxExposure;
		exposure = config.sensor.maxExposure;
	} else if (exposure < config.sensor.minExposure) {
		gain *= exposure / config.sensor.minExposure;
		exposure = config.sensor.minExposure;
	}

	context.activeState.agc.exposure =
		std::clamp<int32_t>(std::lround(exposure), config.sensor.minExposure,
				    config.sensor.maxExposure);
	context.activeState.agc.gainCode =
		std::clamp<int32_t>(context.camHelper->gainCode(gain),
				    config.sensor.minGainCode,
				    config.sensor.maxGainCode);

	LOG(ExynosBECoreAgc, Debug)
		<< "Luma " << luma << " -> exposure "
		<< context.activeState.agc.exposure << " gain "
		<< context.camHelper->gain(context.activeState.agc.gainCode)
		<< "x (code " << context.activeState.agc.gainCode << ")";
}

/*
 * What this frame is being asked to expose at.  It reaches the sensor from the
 * module shell rather than from here, the way rkisp1 does it, because the
 * request that carries it is the shell's to know.
 *
 * **No metadata is emitted here on purpose.**  `ExposureTime` and
 * `AnalogueGain` describe what a frame was *taken* at, and this is what it is
 * being *asked* for -- the sensor applies it two frames later.  The handler
 * knows the true answer, from the DelayedControls it already keeps, at the
 * moment the image buffer arrives.  Reporting a request as a measurement would
 * be wrong by exactly the delay that machinery exists to account for.
 */
void Agc::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  [[maybe_unused]] ExynosBECoreParams *params)
{
	frameContext.agc.exposure = context.activeState.agc.exposure;
	frameContext.agc.gainCode = context.activeState.agc.gainCode;
}

/*
 * The metering mode, which is the application's to choose and this IPA's only
 * per-request control so far.
 */
void Agc::queueRequest([[maybe_unused]] IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       [[maybe_unused]] IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	const auto &mode = controls.get(controls::AeMeteringMode);
	if (mode)
		mode_ = *mode;
}

REGISTER_IPA_ALGORITHM(Agc, "Agc")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
