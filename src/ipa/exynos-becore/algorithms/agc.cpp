/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core auto exposure
 *
 * `libipa`'s AgcMeanLuminance, which this became once the front end's histogram
 * was published: it wants a Histogram for its quantile constraints and takes
 * the mean it drives towards from `estimateLuminance()`, which the IPA supplies.
 * This graph has both -- the histogram from LMP, the mean from the exposure
 * grid -- and they are complementary rather than ordered. A quantile is not
 * derivable from a mean, and a *weighted* mean is not derivable from a
 * distribution: the grid has 64 x 48 regions where the histogram has one.
 *
 * So the split is: the grid decides where the exposure should sit, the
 * histogram decides how far the constraints will let it go.
 */

#include "agc.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdlib.h>

#include <libcamera/base/log.h>
#include <span>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>

namespace libcamera {

using namespace std::literals::chrono_literals;

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreAgc)

namespace algorithms {

namespace {

/*
 * 10 ms, the half-cycle of 50 Hz mains, because it is the commoner of the two
 * -- it is only ever a starting point, since which one applies depends on
 * where the phone is and no tuning file knows that.
 */
constexpr uint32_t kDefaultFlickerPeriod = 10000;

/* The same bounds Raspberry Pi's IPA advertises, and for the same reason. */
constexpr utils::Duration kMinFlickerPeriod = 100us;
constexpr utils::Duration kMaxFlickerPeriod = 1000000us;

} /* namespace */

int Agc::init(IPAContext &context, const ValueNode &tuningData)
{
	int ret = parseTuningData(tuningData);
	if (ret)
		return ret;

	fullScale_ = tuningData["gridFullScale"].get<double>(fullScale_);

	/*
	 * A bring-up knob, kept because sweeping the scale is what showed the
	 * first value of it was low -- see estimateLuminance().
	 */
	if (const char *env = getenv("EXYNOS_BECORE_AGC_MAX"))
		fullScale_ = atof(env);
	enabled_ = !getenv("EXYNOS_BECORE_AGC_OFF");

	if (fullScale_ <= 0.0) {
		LOG(ExynosBECoreAgc, Error)
			<< "The grid full scale has to be positive";
		return -EINVAL;
	}

	registerControls(context);

	/*
	 * The shadow metering, which decides the long ratio the tone mapper
	 * conditions on.  Calibrated against the vendor's own long TET over
	 * three captured sessions; the tuning file says how.
	 */
	shadowQuantile_ = tuningData["shadowQuantile"].get<double>(shadowQuantile_);
	shadowTarget_ = tuningData["shadowTarget"].get<double>(shadowTarget_);
	shadowExponent_ = tuningData["shadowExponent"].get<double>(shadowExponent_);
	shadowMaxRatio_ = tuningData["shadowMaxRatio"].get<double>(shadowMaxRatio_);
	shadowDamping_ = tuningData["shadowDamping"].get<double>(shadowDamping_);
	if (shadowQuantile_ < 0.0 || shadowQuantile_ > 1.0 ||
	    shadowTarget_ <= 0.0 || shadowExponent_ < 0.0 ||
	    shadowMaxRatio_ < 1.0 || shadowDamping_ < 0.0 || shadowDamping_ >= 1.0) {
		LOG(ExynosBECoreAgc, Error)
			<< "Shadow metering wants a quantile in [0, 1], a positive "
			<< "target, a non-negative exponent, a maximum ratio of at "
			<< "least one and a damping in [0, 1)";
		return -EINVAL;
	}

	mode_ = tuningData["meteringMode"].get<int32_t>(controls::AeMeteringModeMatrix);
	context.ctrlMap[&controls::AeMeteringMode] =
		ControlInfo(controls::AeMeteringModeValues, mode_);
	/*
	 * `AeEnable` is libcamera's shorthand for the two controls below and
	 * they take precedence over it in the same request, so all three are
	 * advertised and queueRequest() applies them in that order.
	 */
	context.ctrlMap[&controls::AeEnable] = ControlInfo(false, true, true);
	context.ctrlMap[&controls::ExposureTimeMode] =
		ControlInfo(controls::ExposureTimeModeValues,
			    controls::ExposureTimeModeAuto);
	context.ctrlMap[&controls::AnalogueGainMode] =
		ControlInfo(controls::AnalogueGainModeValues,
			    controls::AnalogueGainModeAuto);

	flickerMode_ = tuningData["flickerMode"].get<int32_t>(controls::AeFlickerModeOff);
	flickerPeriod_ = tuningData["flickerPeriod"].get<uint32_t>(kDefaultFlickerPeriod)
		       * 1.0us;
	if (flickerMode_ != controls::AeFlickerModeOff &&
	    flickerMode_ != controls::AeFlickerModeManual) {
		LOG(ExynosBECoreAgc, Warning)
			<< "Flicker mode " << flickerMode_
			<< " is not one this IPA implements; starting off";
		flickerMode_ = controls::AeFlickerModeOff;
	}

	/*
	 * **Only the two modes this implements are advertised.** FlickerAuto
	 * would have to derive the period from the front end's per-row sums,
	 * and one frame cannot: 32 ms of readout resolves 31 Hz, so a 100 Hz
	 * ripple puts half its amplitude into a fit at 120 Hz. What separated
	 * them on the bench was the *null positions* across an exposure sweep,
	 * which a running camera has no way to perform. Advertising Auto and
	 * quietly doing nothing would be worse than not advertising it.
	 */
	static const std::array<int32_t, 2> kFlickerModes = {
		controls::AeFlickerModeOff, controls::AeFlickerModeManual,
	};
	static const std::array<ControlValue, kFlickerModes.size()> kFlickerValues = {
		ControlValue(kFlickerModes[0]), ControlValue(kFlickerModes[1]),
	};
	context.ctrlMap[&controls::AeFlickerMode] =
		ControlInfo(std::span<const ControlValue>(kFlickerValues), flickerMode_);
	context.ctrlMap[&controls::AeFlickerPeriod] =
		ControlInfo(static_cast<int32_t>(kMinFlickerPeriod / 1.0us),
			    static_cast<int32_t>(kMaxFlickerPeriod / 1.0us),
			    static_cast<int32_t>(flickerPeriod_ / 1.0us));

	std::vector<ControlValue> constraints;
	for (const auto &[id, constraint] : constraintModes())
		constraints.emplace_back(id);
	context.ctrlMap[&controls::AeConstraintMode] = ControlInfo(constraints);

	std::vector<ControlValue> exposures;
	for (const auto &[id, helper] : exposureModeHelpers())
		exposures.emplace_back(id);
	context.ctrlMap[&controls::AeExposureMode] = ControlInfo(exposures);

	return 0;
}

/*
 * How long a frame may take, which bounds how long it may be exposed.
 *
 * The shortest is what the frame rate is held at while the light allows it,
 * and the longest what it may fall to when it does not: setControls() stretches
 * the frame to the exposure between the two.
 */
void Agc::setFrameLimits(IPAContext &context, utils::Duration minDuration,
			 utils::Duration maxDuration)
{
	auto &sensor = context.configuration.sensor;
	auto &agc = context.activeState.agc;

	auto lines = [&](utils::Duration duration) {
		return std::clamp<int32_t>(std::lround(duration / sensor.lineDuration),
					   sensor.minFrameLength, sensor.maxFrameLength);
	};

	agc.minFrameLength = lines(minDuration);
	agc.maxFrameLength = std::max(agc.minFrameLength, lines(maxDuration));
	sensor.maxExposure = agc.maxFrameLength - sensor.exposureMargin;

	setLimits(sensor.minExposure * sensor.lineDuration,
		  sensor.maxExposure * sensor.lineDuration,
		  context.camHelper->gain(sensor.minGainCode),
		  context.camHelper->gain(sensor.maxGainCode), {});

	agc.exposure = std::min(agc.exposure, sensor.maxExposure);
}

int Agc::configure(IPAContext &context, const IPAConfigInfo &configInfo)
{
	const IPASessionConfiguration &config = context.configuration;
	IPAActiveState &state = context.activeState;

	AgcMeanLuminance::configure(config.sensor.lineDuration,
				    context.camHelper.get());
	state.agc.exposure = 0;
	setFrameLimits(context, configInfo.minFrameDuration * 1.0us,
		       configInfo.maxFrameDuration * 1.0us);

	/*
	 * The control's own default, not its minimum. Seeding at the minimum
	 * hands the sensor one line of exposure on the first step, and a loop
	 * that starts from black takes a second to climb out of it.
	 */
	state.agc.exposure = std::min(config.sensor.defExposure,
				      config.sensor.maxExposure);
	state.agc.gainCode = config.sensor.defGainCode;

	/*
	 * Better than any default is what the scene took a frame ago, which the
	 * pipeline hands over when it knows: exposure time first and gain for
	 * the rest, as the loop would split it with nothing else to go on.
	 */
	if (configInfo.exposure > 0.0f) {
		const utils::Duration line = config.sensor.lineDuration;
		const utils::Duration exposure = configInfo.exposure * 1.0us;
		const int32_t lines = std::clamp<int32_t>(std::lround(exposure / line),
							  config.sensor.minExposure,
							  config.sensor.maxExposure);

		state.agc.exposure = lines;
		state.agc.gainCode = std::clamp<int32_t>(
			context.camHelper->gainCode(exposure / (line * lines)),
			config.sensor.minGainCode, config.sensor.maxGainCode);
	}
	state.agc.luma = 0.0;
	state.agc.longRatio = 1.0;
	longRatio_ = 1.0;
	state.agc.meteringMode = mode_;
	state.agc.constraintMode = constraintModes().begin()->first;
	state.agc.exposureMode = exposureModeHelpers().begin()->first;
	state.agc.flickerMode = flickerMode_;
	state.agc.flickerPeriod = flickerPeriod_;
	state.agc.autoExposure = true;
	state.agc.autoGain = true;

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
 * This grid has 64 x 48 regions where the hardware AgcMeanLuminance was written
 * against has a few dozen, so the modes can be described rather than tabulated:
 * a tuning file with 3,072 weights in it would be a table nobody could read or
 * check, and every shape worth having is a function of where the region sits.
 *
 * The falloff is on the *normalised* radius -- distance from the centre over
 * the distance to the corner -- so a mode means the same thing at any grid size
 * and at any aspect ratio, which matters here because the chain crop changes
 * both.
 */
void Agc::buildWeights(unsigned int rows, unsigned int columns) const
{
	if (weightRows_ == rows && weightColumns_ == columns &&
	    weightMode_ == mode_)
		return;

	weights_.resize(static_cast<size_t>(rows) * columns);

	for (unsigned int row = 0; row < rows; row++) {
		for (unsigned int col = 0; col < columns; col++) {
			double y = rows > 1 ? (2.0 * row + 1.0) / rows - 1.0 : 0.0;
			double x = columns > 1 ? (2.0 * col + 1.0) / columns - 1.0 : 0.0;
			double r = std::hypot(x, y) / std::sqrt(2.0);
			double w;

			switch (mode_) {
			case controls::AeMeteringModeCentreWeighted:
				/*
				 * Unity at the centre falling to a fifth at the
				 * corners, smoothly. A cosine rather than a
				 * cliff, so that a subject drifting across the
				 * frame moves the exposure gradually instead of
				 * stepping it as it crosses a boundary.
				 */
				w = 0.2 + 0.8 * (1.0 + std::cos(std::min(r, 1.0) * M_PI)) / 2.0;
				break;

			case controls::AeMeteringModeSpot:
				/*
				 * The middle sixth of the frame's diagonal, and
				 * nothing outside it. A hard edge is what a spot
				 * meter is for -- the point is to exclude the
				 * surround, not to taper into it.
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
 * One luma per region, in the grid's own units, and the weights that go with
 * them.
 *
 * The region's four colour sums are signed -- samples reach this grid after
 * black level subtraction and a region darker than the pedestal goes below
 * zero -- and each is a sum over the samples that were neither dark nor
 * saturated, which is what the metering thresholds decide.
 *
 * **The excluded samples have to be put back**, and this is the whole
 * difficulty of reading this grid. The hardware does not clamp a sample it
 * excludes, it drops it from both the sum and the count -- so a region whose
 * every sample is above the saturation threshold reports a sum of zero over a
 * count of zero, which is indistinguishable from black unless the counts
 * beside it are read. Reading it as black is a runaway: the brighter the scene
 * the more regions vanish, the lower the estimate, the more exposure the loop
 * asks for, and it locks at the sensor's ceiling and cannot come back. That is
 * measured, not hypothetical -- pointed at a window this loop sat at 3198
 * lines and 16x reporting a relative luminance of 0.036 on a frame that was
 * 99.8% clipped white, and 2,949 of the grid's 3,072 regions had no usable
 * sample in them.
 *
 * So an excluded sample is counted at the bound that excluded it: a saturated
 * one at full scale, a dark one at zero. Both are the least this grid can say
 * about it -- a saturated sample is *at least* full scale, and with the white
 * balance gains applied ahead of the metering it can be several times that --
 * so the estimate stays a lower bound on the truth, which is the direction an
 * exposure loop can converge from. Full scale rather than the threshold
 * itself because that is where estimateLuminance() clamps anyway, and the two
 * are 40 counts apart.
 *
 * Returns false when the grid describes nothing, which is not the same as a
 * black frame: a black frame has means near zero and a count.
 */
bool Agc::meter(const exynos_ispfe_stats_ae &ae)
{
	unsigned int rows = std::min<unsigned int>(ae.header.rows,
						   EXYNOS_ISPFE_STATS_ROWS);
	unsigned int columns = std::min<unsigned int>(ae.header.columns,
						      EXYNOS_ISPFE_STATS_COLUMNS);

	if (!rows || !columns)
		return false;

	buildWeights(rows, columns);
	means_.assign(static_cast<size_t>(rows) * columns, 0.0);
	metered_.assign(static_cast<size_t>(rows) * columns, false);

	/* Rec.601 over the four Bayer sites, the two greens averaged. */
	static constexpr double kWeights[4] = {
		0.299, 0.587 / 2, 0.587 / 2, 0.114
	};

	uint64_t population = 0;

	for (unsigned int row = 0; row < rows; row++) {
		for (unsigned int col = 0; col < columns; col++) {
			const exynos_ispfe_stats_ae_region &region =
				ae.regions[row * EXYNOS_ISPFE_STATS_COLUMNS + col];
			double luma = 0.0;
			double weight = 0.0;

			for (unsigned int c = 0; c < 4; c++) {
				uint32_t counted = region.usable_count[c] +
						   region.saturated_count[c] +
						   region.dark_count[c];
				if (!counted)
					continue;

				double sum = region.sum[c] +
					     region.saturated_count[c] * fullScale_;

				luma += kWeights[c] * sum / counted;
				weight += kWeights[c];
				population += counted;
			}

			/*
			 * A region nothing counted is left out of the weighted
			 * mean rather than read as zero, for the reason above:
			 * "no measurement" and "black" are different answers
			 * and only one of them belongs in an average.
			 */
			if (weight > 0.0) {
				means_[static_cast<size_t>(row) * columns + col] =
					luma / weight;
				metered_[static_cast<size_t>(row) * columns + col] = true;
			}
		}
	}

	return population != 0;
}

/*
 * What the weighted mean would be if this much more gain were applied, as a
 * fraction of full scale. AgcMeanLuminance asks this repeatedly while it
 * searches, so it has to be cheap and it has to saturate.
 *
 * **The saturation point is measured now.** `gridFullScale` is where this
 * grid's domain ends: a region whose 1024 samples of a colour all sit at the
 * ten-bit sensor's own 1023 reports exactly it. The first value of it was half
 * that, inferred from an exposure sweep -- which bounds a full scale from
 * below and never reaches it.
 *
 * Saturating below the real point **over**-exposes, which is the opposite of
 * what it looks like it should do. AgcMeanLuminance searches for the gain at
 * which this returns the target, and holding the product of scale and target
 * fixed leaves that equation's right-hand side unchanged; only the clamp on
 * the left moves. Clamping sooner makes the left side smaller at any gain, so
 * the search answers with more gain, and the regions that are not clamped
 * carry the mean up on their own. The error is not bounded by the factor the
 * scale is wrong by: a small bright region against a dark surround can settle
 * a long way out, and where every region clamps there is no solution at all
 * and the loop runs to its ceiling.
 */
double Agc::estimateLuminance(const double gain) const
{
	double sum = 0.0;
	double weight = 0.0;

	for (const auto &[i, mean] : utils::enumerate(means_)) {
		if (!metered_[i])
			continue;

		sum += std::min(mean * gain, fullScale_) * weights_[i];
		weight += weights_[i];
	}

	if (weight <= 0.0)
		return 0.0;

	return sum / weight / fullScale_;
}

void Agc::queueRequest(IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	IPAActiveState &state = context.activeState;

	const auto &frameLimits = controls.get(controls::FrameDurationLimits);
	if (frameLimits)
		setFrameLimits(context, (*frameLimits)[0] * 1.0us,
			       (*frameLimits)[1] * 1.0us);

	const auto &metering = controls.get(controls::AeMeteringMode);
	if (metering)
		state.agc.meteringMode = *metering;

	/*
	 * **A mode nothing registered is not merely ignored downstream**, and
	 * both of these are reachable from an application: libcamera validates
	 * that a control exists for the camera, not that its value is one the
	 * control's own ControlInfo lists.
	 *
	 * `calculateNewEv()` looks the exposure helper up with `at()`, which
	 * throws where nothing registered one -- and this runs in the IPA's own
	 * process, so that is the camera vanishing rather than an error return.
	 * The constraint side is quieter and no better: `constraintClampGain()`
	 * subscripts its map, which inserts an empty constraint set and then
	 * meters the frame against no constraint at all.
	 *
	 * The metering mode needs no such check because an unknown value there
	 * is *defined*: buildWeights() has a default and meters the frame flat.
	 */
	const auto &constraint = controls.get(controls::AeConstraintMode);
	if (constraint) {
		if (constraintModes().count(*constraint))
			state.agc.constraintMode = *constraint;
		else
			LOG(ExynosBECoreAgc, Warning)
				<< "No constraint mode " << *constraint
				<< " in the tuning file; keeping "
				<< state.agc.constraintMode;
	}

	const auto &exposure = controls.get(controls::AeExposureMode);
	if (exposure) {
		if (exposureModeHelpers().count(*exposure))
			state.agc.exposureMode = *exposure;
		else
			LOG(ExynosBECoreAgc, Warning)
				<< "No exposure mode " << *exposure
				<< " in the tuning file; keeping "
				<< state.agc.exposureMode;
	}

	/*
	 * The period is taken whatever the mode is, because libcamera's own
	 * contract says switching away from FlickerManual must not disturb it
	 * -- so a request may set the period in one frame and the mode in the
	 * next and expect both to hold.
	 */
	const auto &period = controls.get(controls::AeFlickerPeriod);
	if (period) {
		utils::Duration wanted = *period * 1.0us;

		if (wanted >= kMinFlickerPeriod && wanted <= kMaxFlickerPeriod)
			state.agc.flickerPeriod = wanted;
		else
			LOG(ExynosBECoreAgc, Warning)
				<< "Flicker period " << wanted
				<< " is outside the advertised range; keeping "
				<< state.agc.flickerPeriod;
	}

	const auto &flicker = controls.get(controls::AeFlickerMode);
	if (flicker) {
		if (*flicker == controls::AeFlickerModeOff ||
		    *flicker == controls::AeFlickerModeManual)
			state.agc.flickerMode = *flicker;
		else
			LOG(ExynosBECoreAgc, Warning)
				<< "Flicker mode " << *flicker
				<< " is not implemented here; keeping "
				<< state.agc.flickerMode;
	}

	/*
	 * Which of the two axes this frame decides for itself.
	 *
	 * `AeEnable` first and the two mode controls after it, because
	 * libcamera defines `AeEnable` as the shorthand that sets both and says
	 * the specific controls win where a request carries both.
	 */
	const auto &aeEnable = controls.get(controls::AeEnable);
	if (aeEnable) {
		state.agc.autoExposure = *aeEnable;
		state.agc.autoGain = *aeEnable;
	}

	const auto &exposureTimeMode = controls.get(controls::ExposureTimeMode);
	if (exposureTimeMode)
		state.agc.autoExposure =
			*exposureTimeMode == controls::ExposureTimeModeAuto;

	const auto &analogueGainMode = controls.get(controls::AnalogueGainMode);
	if (analogueGainMode)
		state.agc.autoGain =
			*analogueGainMode == controls::AnalogueGainModeAuto;

	/*
	 * A pinned axis is written straight into the state the sensor is driven
	 * from, because that is what the loop would otherwise have written and
	 * the sensor does not care which decided it.  Both are clamped to the
	 * sensor's own limits rather than to the control's advertised range:
	 * the range is recomputed on a mode change and a request in flight
	 * across one would otherwise pin the sensor outside what it accepts.
	 *
	 * A request that turns an axis manual without saying to what keeps
	 * whatever it was, which is the last value the loop chose -- so the
	 * picture does not jump at the moment control changes hands.
	 */
	if (!state.agc.autoExposure) {
		const auto &exposureTime = controls.get(controls::ExposureTime);

		if (exposureTime) {
			double lines = *exposureTime * 1.0us /
				       context.configuration.sensor.lineDuration;

			state.agc.exposure = std::clamp<int32_t>(
				std::lround(lines),
				context.configuration.sensor.minExposure,
				context.configuration.sensor.maxExposure);
		}
	}

	if (!state.agc.autoGain) {
		const auto &analogueGain = controls.get(controls::AnalogueGain);

		if (analogueGain)
			state.agc.gainCode = std::clamp<int32_t>(
				context.camHelper->gainCode(*analogueGain),
				context.configuration.sensor.minGainCode,
				context.configuration.sensor.maxGainCode);
	}

	frameContext.agc.meteringMode = state.agc.meteringMode;
	frameContext.agc.constraintMode = state.agc.constraintMode;
	frameContext.agc.exposureMode = state.agc.exposureMode;
	frameContext.agc.flickerMode = state.agc.flickerMode;
	frameContext.agc.flickerPeriod = state.agc.flickerPeriod;
	frameContext.agc.autoExposure = state.agc.autoExposure;
	frameContext.agc.autoGain = state.agc.autoGain;
}

/*
 * Round the exposure time down to a whole number of flicker periods, and buy
 * the difference back with gain.
 *
 * **This is the whole of what flicker avoidance is**, and the reason it works
 * is that a row integrates the illuminant for its exposure time: the banding a
 * light at frequency `f` leaves goes as `|sinc(f * T)|`, which is *zero*
 * wherever `T` is a whole number of periods. Measured on this sensor by
 * sweeping the exposure across the mains half-cycle, the nulls land at 962,
 * 1925 and 2887 lines -- 10.00, 20.01 and 30.01 ms -- and the deepest is 1186x
 * below the peak. It is also, from the other side, exactly what the vendor's
 * own AE was measured doing: 1/100, 1/50, 1/33 and nothing between.
 *
 * Two things it will not do.
 *
 * An exposure shorter than one period is left alone. There is no whole period
 * to fit inside it, and every shorter time bands worse than the one asked for.
 *
 * **And it will not make the frame darker.** The gain the rounding needs is up
 * to twice what was asked for, and the sensor's ceiling is real; where it does
 * not fit, the unrounded exposure is kept. Banding is a worse picture than no
 * banding, but a stop of underexposure is worse than both -- and it is the
 * case that arises in the dark, where there is no mains light to band in the
 * first place.
 */
utils::Duration Agc::flickerFloor(IPAContext &context,
				  const IPAFrameContext &frameContext,
				  utils::Duration exposureTime,
				  double &analogueGain) const
{
	const IPASessionConfiguration &config = context.configuration;

	if (frameContext.agc.flickerMode != controls::AeFlickerModeManual ||
	    !frameContext.agc.flickerPeriod)
		return exposureTime;

	double periods = std::floor(exposureTime / frameContext.agc.flickerPeriod);
	if (periods < 1.0)
		return exposureTime;

	utils::Duration rounded = periods * frameContext.agc.flickerPeriod;
	double wanted = analogueGain * (exposureTime / rounded);
	double ceiling = context.camHelper->gain(config.sensor.maxGainCode);

	if (wanted > ceiling) {
		LOG(ExynosBECoreAgc, Debug)
			<< "Flicker avoidance would need " << wanted
			<< "x against a ceiling of " << ceiling
			<< "; keeping " << exposureTime;
		return exposureTime;
	}

	analogueGain = wanted;

	return rounded;
}

void Agc::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  [[maybe_unused]] ExynosBECoreParams *params)
{
	frameContext.agc.exposure = context.activeState.agc.exposure;
	frameContext.agc.gainCode = context.activeState.agc.gainCode;
	/*
	 * The last frame's answer, so a frame whose statistics never meter --
	 * no buffer, an empty grid -- still hands the tone mapper a ratio
	 * rather than whatever the context held.  process() overwrites it
	 * from this frame's own grid when there is one.
	 */
	frameContext.agc.longRatio = context.activeState.agc.longRatio;
}

/*
 * How much more exposure the shadows wanted than the frame got.
 *
 * This is the vendor's "long TET" -- the second of the two exposures its
 * metering carries beside every frame, and the one its tone mapper reads to
 * decide how far to lift the shadows.  Its short TET is the exposure it wants
 * for the frame itself, which is what this loop's own target is, so the ratio
 * of the two is the whole of what mainline was not saying.  Measured on the
 * phone it runs 1.2x to 8x: about 2x at a bright window, 6x on a desk under a
 * lit display, and exactly one in a dark room with the gain at its ceiling.
 *
 * What reproduces those numbers is a power law on a shadow statistic --
 * `(target / shadow) ^ exponent` where `shadow` is a low quantile of the
 * metering grid's region means as a fraction of full scale -- within about
 * 10% of the vendor's across the settled frames of two sessions and the
 * convergence of one, with the ceiling explaining the third.  The exponent
 * is well below one: the vendor lifts the shadows a fraction of the way to
 * the target, not all of it.
 *
 * Two clamps and a filter, all of them measured rather than chosen.  The
 * ratio never drops below one, because the network reads anything below as
 * one.  It never exceeds what the sensor could actually have given -- the
 * dark room is the evidence: the shadows there wanted three times more, and
 * the vendor reported one, because there was nothing left to give.  And it
 * is damped, in the log domain, by the same 0.75 the vendor's own tone
 * mapper filters its long TET with, so a scene change lifts over a few
 * frames rather than in one.
 */
double Agc::shadowRatio(const IPAContext &context,
			const IPAFrameContext &frameContext)
{
	std::vector<double> metered;
	metered.reserve(means_.size());
	for (const auto &[i, mean] : utils::enumerate(means_))
		if (metered_[i])
			metered.push_back(mean / fullScale_);
	if (metered.empty())
		return longRatio_;

	/*
	 * The quantile as the fit tool takes it: linear between the two
	 * samples that bracket the rank.
	 */
	std::sort(metered.begin(), metered.end());
	double rank = shadowQuantile_ * (metered.size() - 1);
	size_t low = static_cast<size_t>(rank);
	size_t high = std::min(low + 1, metered.size() - 1);
	double shadow = metered[low] + (rank - low) * (metered[high] - metered[low]);
	shadow = std::max(shadow, 1.0 / fullScale_);

	double wanted = std::pow(shadowTarget_ / shadow, shadowExponent_);

	/*
	 * The headroom: what the sensor's longest time and highest gain would
	 * have given this frame, over what it was actually given.
	 */
	const IPASessionConfiguration &config = context.configuration;
	double actual = std::max<double>(frameContext.sensor.exposure, 1.0) *
			std::max(context.camHelper->gain(frameContext.sensor.gainCode), 1e-6);
	double ceiling = std::max<double>(config.sensor.maxExposure, 1.0) *
			 std::max(context.camHelper->gain(config.sensor.maxGainCode), 1e-6);
	double headroom = std::max(ceiling / actual, 1.0);

	double target = std::clamp(wanted, 1.0, std::min(shadowMaxRatio_, headroom));

	longRatio_ = std::exp(shadowDamping_ * std::log(longRatio_) +
			      (1.0 - shadowDamping_) * std::log(target));

	LOG(ExynosBECoreAgc, Debug)
		<< "Shadows at " << shadow << " of full scale want " << wanted
		<< "x, headroom " << headroom << "x, long ratio " << longRatio_;

	return longRatio_;
}

void Agc::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const exynos_ispfe_stats_buffer *stats,
		  [[maybe_unused]] ControlList &metadata)
{
	if (!stats || !(stats->stats_type & EXYNOS_ISPFE_STATS_AE))
		return;

	mode_ = frameContext.agc.meteringMode;
	if (!meter(stats->ae))
		return;

	/*
	 * **A relative luminance above one is not a measurement**, and refusing
	 * it is what stops this loop eating itself. The quantity is a mean
	 * sample over the grid's own full scale and cannot exceed one; a
	 * reading above that means the buffer does not describe a frame.
	 *
	 * It has not fired since the grid's sums were read as the signed values
	 * they are, and it stays because a reading above full scale is still
	 * not a measurement whatever produced it.
	 */
	double luma = estimateLuminance(1.0);
	if (luma > 1.0) {
		LOG(ExynosBECoreAgc, Warning)
			<< "Grid reports a relative luminance of " << luma
			<< ", which is above full scale; holding the exposure";
		return;
	}

	context.activeState.agc.luma = luma;
	frameContext.agc.luma = luma;

	/*
	 * A measurement of the frame rather than a decision about it, like the
	 * luma above, so it is taken whether or not the loop is running.
	 */
	context.activeState.agc.longRatio = shadowRatio(context, frameContext);
	frameContext.agc.longRatio = context.activeState.agc.longRatio;

	/*
	 * What the sensor was doing for this frame, which is the only place it
	 * can be said: the pipeline handler has the frame's exposure and gain
	 * codes but not the sensor's gain law, and this has both -- the codes
	 * arrive with the statistics, for the frame they were metered from.
	 *
	 * Reported here rather than in collectMetadata() for the same reason.
	 * That runs when the parameters for a frame are composed, before the
	 * frame exists, so it can only say what was *asked* for.
	 */
	const IPASessionConfiguration &sensorConfig = context.configuration;

	metadata.set(controls::ExposureTime,
		     static_cast<int32_t>(frameContext.sensor.exposure *
					  sensorConfig.sensor.lineDuration.get<std::micro>()));
	metadata.set(controls::AnalogueGain,
		     static_cast<float>(context.camHelper->gain(frameContext.sensor.gainCode)));

	/*
	 * The sensor's own pedestal, in the units DNG wants: four channels of
	 * the raw domain.  It does not vary by frame or by gain -- measured
	 * flat across the whole 0..960 range -- so it is a property of the
	 * sensor rather than of this frame, and it is stated wherever the
	 * frame's other sensor facts are.
	 */
	const auto blackLevel = context.camHelper->blackLevel();
	if (blackLevel) {
		int32_t level = *blackLevel;
		metadata.set(controls::SensorBlackLevels,
			     std::span<const int32_t, 4>({ level, level, level, level }));
	}

	if (!enabled_)
		return;

	/*
	 * With both axes pinned there is nothing left for the search to decide,
	 * and running it anyway would cost a histogram walk per frame to
	 * produce a number nothing reads.  The luma above is still metered,
	 * because that is a measurement of the frame rather than a decision
	 * about it.
	 */
	if (!frameContext.agc.autoExposure && !frameContext.agc.autoGain)
		return;

	/*
	 * The constraints' half of the answer. Only the bins the hardware was
	 * configured for are populated -- the buffer's stride is twice that --
	 * and the count matters rather than merely tidying: the constraint
	 * arithmetic is `target * bins / interQuantileMean`, so passing the
	 * stride would scale every constraint by the ratio.
	 */
	if (!(stats->stats_type & EXYNOS_ISPFE_STATS_HISTOGRAM)) {
		LOG(ExynosBECoreAgc, Warning)
			<< "No histogram in these statistics; holding the exposure";
		return;
	}

	const exynos_ispfe_stats_histogram &h = stats->histogram;
	unsigned int bins = std::min<unsigned int>(1U << (h.bins_log2 & 0x1f),
						   EXYNOS_ISPFE_HISTOGRAM_BINS);

	Histogram hist(std::span<const uint32_t>(h.bins[EXYNOS_ISPFE_HISTOGRAM_LUMA],
					    bins));

	/*
	 * **An empty or unpopulated histogram is fatal downstream, not merely
	 * useless.** `Histogram::quantile()` computes its last bin as
	 * `cumulative_.size() - 2`, which underflows to `0xffffffff` on a
	 * default-constructed one and binary-searches out of bounds; and a
	 * histogram whose bins are all zero divides zero by zero in
	 * `interQuantileMean()` and returns a NaN gain. Neither is checked
	 * there, so it is checked here -- this crashed the IPA before it was.
	 */
	if (!hist.bins() || !hist.total()) {
		LOG(ExynosBECoreAgc, Warning)
			<< "Histogram has " << hist.bins() << " bins and "
			<< hist.total() << " samples; holding the exposure";
		return;
	}

	/*
	 * What the frame these statistics describe was actually exposed at,
	 * which is what the search starts from.
	 */
	utils::Duration exposureTime =
		context.configuration.sensor.lineDuration *
		frameContext.sensor.exposure;
	double analogueGain = context.camHelper->gain(frameContext.sensor.gainCode);

	struct LuminanceTraits final : AgcMeanLuminance::Traits {
		explicit LuminanceTraits(const Agc &agc) : agc_(agc) {}
		double estimateLuminance(double gain) const override
		{
			return agc_.estimateLuminance(gain);
		}
		const Agc &agc_;
	} traits(*this);

	const AgcMeanLuminance::Result ev = calculateNewEv({
		.traits = traits,
		.yHist = hist,
		.effectiveExposureValue = exposureTime * analogueGain,
		.constraintModeIndex = static_cast<uint32_t>(frameContext.agc.constraintMode),
		.exposureModeIndex = static_cast<uint32_t>(frameContext.agc.exposureMode),
	});
	utils::Duration newExposureTime = ev.exposureTime;
	double aGain = ev.analogueGain;
	double qGain = ev.quantizationGain;
	double dGain = ev.digitalGain;

	/*
	 * After the split rather than inside it: the exposure mode decides how
	 * the total is divided between time and gain, and this moves the time
	 * it arrived at onto the nearest rung below, carrying the difference
	 * over to the gain. Doing it the other way round would have the ladder
	 * choose against a time the flicker period was going to overrule.
	 */
	newExposureTime = flickerFloor(context, frameContext, newExposureTime,
				       aGain);

	/*
	 * **One axis pinned and the other free is not "take half the answer".**
	 *
	 * calculateNewEv() decides a *total* exposure and then divides it
	 * between time and gain according to the exposure mode.  Keeping only
	 * the free half of that division would leave the frame wrong by
	 * whatever the division happened to put in the pinned one -- and the
	 * whole point of pinning the time is usually to make the gain carry the
	 * scene.  So the total is what the loop decided, and the free axis
	 * carries all of it.
	 *
	 * Flicker avoidance trades time against gain at a constant product, so
	 * it cannot disturb this: a pinned time simply discards the rounding it
	 * asked for, which is right, because the request chose that time.
	 */
	utils::Duration wantedEv = newExposureTime * aGain;

	if (!frameContext.agc.autoExposure) {
		newExposureTime = context.configuration.sensor.lineDuration *
				  context.activeState.agc.exposure;
		aGain = wantedEv / newExposureTime;
	} else if (!frameContext.agc.autoGain) {
		aGain = context.camHelper->gain(context.activeState.agc.gainCode);
		newExposureTime = wantedEv / aGain;
	}

	if (frameContext.agc.autoExposure)
		context.activeState.agc.exposure = std::clamp<int32_t>(
			std::lround(newExposureTime /
				    context.configuration.sensor.lineDuration),
			context.configuration.sensor.minExposure,
			context.configuration.sensor.maxExposure);
	if (frameContext.agc.autoGain)
		context.activeState.agc.gainCode = std::clamp<int32_t>(
			context.camHelper->gainCode(aGain),
			context.configuration.sensor.minGainCode,
			context.configuration.sensor.maxGainCode);

	LOG(ExynosBECoreAgc, Debug)
		<< "Luma " << luma << " long ratio " << frameContext.agc.longRatio
		<< " over " << hist.bins() << " bins, metering "
		<< frameContext.agc.meteringMode << " constraint "
		<< frameContext.agc.constraintMode << " exposure mode "
		<< frameContext.agc.exposureMode << " -> exposure "
		<< context.activeState.agc.exposure << " gain " << aGain
		<< "x (code " << context.activeState.agc.gainCode
		<< "), quantization " << qGain << " digital " << dGain
		<< ", flicker " << frameContext.agc.flickerMode << " period "
		<< frameContext.agc.flickerPeriod;
}

/*
 * Which of the two axes decided this frame.
 *
 * `AeEnable` is deliberately not reported: libcamera declares it an input-only
 * shorthand for the pair below, and reporting a single boolean for two axes
 * that can disagree would be a worse answer than the two.
 */
void Agc::collectMetadata([[maybe_unused]] IPAContext &context,
			  const IPAFrameContext &frameContext,
			  ControlList &metadata)
{
	metadata.set(controls::ExposureTimeMode,
		     frameContext.agc.autoExposure
			     ? controls::ExposureTimeModeAuto
			     : controls::ExposureTimeModeManual);
	metadata.set(controls::AnalogueGainMode,
		     frameContext.agc.autoGain
			     ? controls::AnalogueGainModeAuto
			     : controls::AnalogueGainModeManual);
}

REGISTER_IPA_ALGORITHM(Agc, "Agc")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
