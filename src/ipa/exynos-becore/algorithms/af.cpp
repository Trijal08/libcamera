/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core phase-detect autofocus
 *
 * The front end's line memory correlates the sensor's two phase images itself
 * and publishes the result as the ninth statistics grid, so this algorithm is
 * a loop over a number rather than an image: per window, twelve normalised
 * cross-correlation terms, and the sub-pixel maximum of those is the phase --
 * zero where the window is in focus, signed by which side of focus it is on.
 *
 * That makes it much smaller than a contrast autofocus, and smaller than
 * `src/ipa/rpi/controller/rpi/af.cpp`, which is the same loop with a scan in
 * front of it for the sensors that have no phase detection. Nothing here
 * sweeps: a phase says where the subject is, so the lens goes there.
 *
 * **The measurement is in the actuator's own DAC codes, not in dioptres.**
 * Converting the two needs two known subject distances measured on this
 * module and nothing has measured them, so `LensPosition` is not advertised
 * and manual focus cannot name a position. AfModeManual still means what it
 * says -- the lens holds still -- which is why it is advertised anyway.
 */

#include "af.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreAf)

namespace algorithms {

namespace {

/*
 * Phase per DAC code, measured on this module over codes 512..1536 on
 * 2026-08-31: 1.50 px per 1000 codes, monotonic, crossing zero at 990 with a
 * fit residual of 0.06 px.
 *
 * Only the first step of a scan uses it. The slope is the scene's as much as
 * the optics' -- it is phase per code at *this* subject distance -- so once
 * there are two measurements the loop takes its own secant and the tuned value
 * stops mattering.
 */
constexpr double kDefaultSlope = 0.0015;

/*
 * Close enough to call it focused, and how far it has to drift before
 * continuous autofocus chases it again.
 *
 * The first is the sweep's own fit residual rounded up: below that the loop
 * would be stepping on its own noise. The second is that with margin, and is
 * **not** measured against depth of field -- nothing has measured how far this
 * lens can move before the picture looks soft. It is the number that stops the
 * loop dithering, not the number that keeps the picture sharp, and if it turns
 * out to be the wrong size it will be because of that.
 */
constexpr double kFocusedPhase = 0.08;
constexpr double kRescanPhase = 0.20;

/*
 * How far the correlation peak has to stand above the curve's floor for the
 * result to be a result. A window with nothing to match on has no peak, and
 * the maximum of a flat curve is noise rather than a phase.
 */
constexpr double kMinContrast = 0.15;

/*
 * Frames to ignore after moving the lens.
 *
 * A phase measured while the lens is still travelling is a measurement of
 * where it used to be, and that has produced a wrong number here before.
 *
 * Two is what a full-range move costs, measured on this module by reporting
 * the phase during the settle instead of skipping it: a move of about 1980
 * codes read +1.39, then -0.73 mid-travel, then -1.60 and stayed there, so the
 * third frame after the write is the first that is a measurement of where the
 * lens now is. A move of 1058 codes was settled on the second frame and one of
 * 115 codes on the first, which is the shape to expect -- this bounds the
 * travel, not the pipeline. Three is that with a frame of margin.
 */
constexpr unsigned int kSettleFrames = 3;

/*
 * Steps before a scan gives up, and consecutive frames with no peak before it
 * does. Six is generous for a loop that converges in two from either end of
 * the range; a scan that has not arrived by then is not converging.
 */
constexpr unsigned int kMaxSteps = 6;
constexpr unsigned int kMaxFlat = 8;

/*
 * A secant slope needs the two points to be far enough apart in both axes to
 * mean anything. Eight codes is about 0.012 px of phase, well under the noise.
 */
constexpr int32_t kMinSecantStep = 8;
constexpr double kMinSecantPhase = 1e-6;

} /* namespace */

int Af::init(IPAContext &context, const ValueNode &tuningData)
{
	defaultSlope_ = tuningData["slope"].get<double>(kDefaultSlope);
	focusedPhase_ = tuningData["focusedPhase"].get<double>(kFocusedPhase);
	rescanPhase_ = tuningData["rescanPhase"].get<double>(kRescanPhase);
	minContrast_ = tuningData["minContrast"].get<double>(kMinContrast);
	settleFrames_ = tuningData["settleFrames"].get<uint32_t>(kSettleFrames);
	maxSteps_ = tuningData["maxSteps"].get<uint32_t>(kMaxSteps);
	maxFlat_ = tuningData["maxFlat"].get<uint32_t>(kMaxFlat);
	/*
	 * Which way the phase turns as the lens moves out depends on which of
	 * the sensor's two phase images is the left one, so a module that reads
	 * out mirrored relative to the one tuned above sees it reversed.
	 */
	tunedPhaseSign_ = tuningData["invertPhase"].get<bool>(false) ? -1.0 : 1.0;
	phaseSign_ = tunedPhaseSign_;

	/*
	 * Continuous rather than libcamera's recommended AfModeManual, because
	 * manual focus here cannot name a position: with no LensPosition the
	 * lens would hold wherever the module powered up and an application
	 * would have no way to move it. A camera that focuses itself is the
	 * useful default when only one of the two can be had.
	 */
	defaultMode_ = tuningData["mode"].get<int32_t>(controls::AfModeContinuous);

	if (defaultSlope_ <= 0.0) {
		LOG(ExynosBECoreAf, Error)
			<< "The phase slope has to be positive";
		return -EINVAL;
	}

	slope_ = defaultSlope_;

	/*
	 * Nothing is advertised on a camera with no actuator, and the tuning
	 * file is not the authority on that: two of the three modules on this
	 * board are fixed focus and would otherwise advertise an autofocus that
	 * can never move anything. It is settled here rather than at configure
	 * because an application can list a camera's controls before it
	 * configures one.
	 *
	 * LensPosition is not among them. libcamera defines it in dioptres, and
	 * the line from this actuator's codes to a distance needs two known
	 * subject distances measured on this module -- so the control cannot be
	 * honoured or reported, and advertising it would be a promise to do
	 * both. AfModeManual is advertised regardless, because what it promises
	 * is that the lens holds still, and that this does do.
	 */
	if (!context.configuration.af.available)
		return 0;

	context.ctrlMap[&controls::AfMode] =
		ControlInfo(controls::AfModeValues, defaultMode_);
	context.ctrlMap[&controls::AfTrigger] =
		ControlInfo(controls::AfTriggerValues, controls::AfTriggerCancel);
	context.ctrlMap[&controls::AfPause] =
		ControlInfo(controls::AfPauseValues, controls::AfPauseResume);

	return 0;
}

/*
 * A configuration restarts the loop from nothing: the lens is wherever it was
 * left, and the scene in front of it is not this algorithm's to remember.
 */
int Af::configure(IPAContext &context, const IPAConfigInfo &configInfo)
{
	IPAActiveState &state = context.activeState;

	/* A mirrored readout swaps the two phase images, and so the sign */
	phaseSign_ = tunedPhaseSign_ * (configInfo.mirrored ? -1.0 : 1.0);

	state.af.position.reset();
	state.af.mode = defaultMode_;
	state.af.state = controls::AfStateIdle;
	state.af.pauseState = controls::AfPauseStateRunning;

	slope_ = defaultSlope_;
	previous_.reset();
	settle_ = 0;
	steps_ = 0;
	flat_ = 0;

	if (context.configuration.af.available &&
	    defaultMode_ == controls::AfModeContinuous)
		startScan(context);

	return 0;
}

/*
 * The controls an application set on this request.
 *
 * AfMode is applied before the other two, because both are defined against the
 * mode in force and a request that changes the mode and triggers in the same
 * breath means the new one.
 */
void Af::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] IPAFrameContext &frameContext,
		      const ControlList &controls)
{
	if (!context.configuration.af.available)
		return;

	IPAActiveState &state = context.activeState;

	const auto &mode = controls.get(controls::AfMode);
	if (mode && *mode != state.af.mode)
		setMode(context, *mode);

	const auto &trigger = controls.get(controls::AfTrigger);
	if (trigger && state.af.mode == controls::AfModeAuto) {
		if (*trigger == controls::AfTriggerStart) {
			if (state.af.state != controls::AfStateScanning)
				startScan(context);
		} else if (state.af.state == controls::AfStateScanning) {
			state.af.state = controls::AfStateIdle;
		}
	}

	const auto &pause = controls.get(controls::AfPause);
	if (pause && state.af.mode == controls::AfModeContinuous) {
		switch (*pause) {
		case controls::AfPauseImmediate:
			state.af.pauseState = controls::AfPauseStatePaused;
			break;
		case controls::AfPauseDeferred:
			state.af.pauseState =
				state.af.state == controls::AfStateScanning
					? controls::AfPauseStatePausing
					: controls::AfPauseStatePaused;
			break;
		case controls::AfPauseResume:
			state.af.pauseState = controls::AfPauseStateRunning;
			break;
		}
	}
}

/*
 * Autofocus writes no block: the lens is not in either parameters buffer, and
 * a position leaves through setSensorControls() instead. This exists to record
 * what this frame was focused at, which is what collectMetadata() reports.
 */
void Af::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		 IPAFrameContext &frameContext,
		 [[maybe_unused]] ExynosBECoreParams *params)
{
	frameContext.af.position = context.activeState.af.position;
	frameContext.af.mode = context.activeState.af.mode;
	frameContext.af.state = context.activeState.af.state;
	frameContext.af.pauseState = context.activeState.af.pauseState;
}

/*
 * The correlation peak of the first window, in the block's own disparity
 * units, or nothing where there is no peak to find.
 *
 * Every term is signed and 64 bits: the numerator goes negative at the far end
 * of the range. The left denominator does not vary with the shift, because the
 * left window does not move, which is the cheapest check that a buffer carries
 * a result -- and it is what the driver's own publish predicate is built on,
 * so a buffer that gets here has already passed it.
 */
std::optional<double> Af::measure(const exynos_ispfe_stats_pdaf &pdaf,
				  int *edge) const
{
	*edge = 0;

	if (!pdaf.windows || pdaf.disparities < 3 ||
	    pdaf.disparities > EXYNOS_ISPFE_PDAF_DISPARITIES)
		return {};

	const exynos_ispfe_stats_pdaf_window &window = pdaf.window[0];
	unsigned int n = pdaf.disparities;

	double ncc[EXYNOS_ISPFE_PDAF_DISPARITIES];

	for (unsigned int k = 0; k < n; k++) {
		if (window.denominator_left[k] <= 0 ||
		    window.denominator_right[k] <= 0)
			return {};

		ncc[k] = window.numerator[k] /
			 std::sqrt(static_cast<double>(window.denominator_left[k]) *
				   static_cast<double>(window.denominator_right[k]));
	}

	auto [low, high] = std::minmax_element(ncc, ncc + n);
	if (*high - *low < minContrast_)
		return {};

	unsigned int k = std::distance(ncc, high);

	/*
	 * A peak against either end has no parabola to fit and no maximum
	 * inside the range: the subject is further away than the block's
	 * disparity window reaches, so this frame says which way and not how
	 * far. Taking it as a phase would put the interpolation outside the
	 * data; the direction is reported instead, signed like a phase.
	 */
	if (k == 0 || k == n - 1) {
		*edge = (k == 0 ? -1 : 1) * static_cast<int>(phaseSign_);
		return {};
	}

	double a = ncc[k - 1], b = ncc[k], c = ncc[k + 1];
	double curvature = a - 2 * b + c;
	if (curvature >= 0.0)
		return {};

	return phaseSign_ * (k + 0.5 * (a - c) / curvature + pdaf.disparity_start);
}

void Af::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 const exynos_ispfe_stats_buffer *stats,
		 [[maybe_unused]] ControlList &metadata)
{
	if (!context.configuration.af.available)
		return;

	IPAActiveState &state = context.activeState;

	/* Manual holds the lens still and says so; paused holds it too. */
	if (state.af.mode == controls::AfModeManual ||
	    (state.af.mode == controls::AfModeContinuous &&
	     state.af.pauseState == controls::AfPauseStatePaused))
		return;

	if (state.af.mode == controls::AfModeAuto &&
	    state.af.state != controls::AfStateScanning)
		return;

	/*
	 * The lens is still travelling, so whatever this frame measured is
	 * where it used to be.
	 */
	if (settle_) {
		settle_--;
		return;
	}

	if (!(stats->stats_type & EXYNOS_ISPFE_STATS_PDAF)) {
		LOG(ExynosBECoreAf, Debug)
			<< "No phase-detect grid in " << utils::hex(stats->stats_type);
		return;
	}

	int edge;
	std::optional<double> phase = measure(stats->pdaf, &edge);
	if (!phase && edge) {
		/*
		 * Far enough out of focus that the phase is off the end of the
		 * block's window. The direction is known, so go that way by a
		 * fixed fraction of the travel until the peak comes inside.
		 */
		flat_ = 0;
		if (state.af.state != controls::AfStateScanning)
			startScan(context);
		if (steps_ >= maxSteps_) {
			endScan(context, controls::AfStateFailed);
			return;
		}
		stepTowards(context, edge);
		return;
	}
	if (!phase) {
		LOG(ExynosBECoreAf, Debug)
			<< "No peak: " << stats->pdaf.windows << " windows, "
			<< stats->pdaf.disparities << " disparities from "
			<< stats->pdaf.disparity_start;
		/*
		 * Nothing to match on. In a scan that eventually fails; while
		 * merely watching a focused scene it means the scene changed to
		 * something featureless, and holding is better than hunting.
		 */
		if (state.af.state == controls::AfStateScanning &&
		    ++flat_ >= maxFlat_)
			endScan(context, controls::AfStateFailed);
		return;
	}

	flat_ = 0;

	LOG(ExynosBECoreAf, Debug)
		<< "Phase " << *phase << " at "
		<< state.af.position.value_or(context.configuration.af.defPosition)
		<< ", state " << state.af.state;

	if (std::abs(*phase) < focusedPhase_) {
		endScan(context, controls::AfStateFocused);
		return;
	}

	if (state.af.state != controls::AfStateScanning) {
		/* Continuous, and watching. Chase it only once it has drifted. */
		if (std::abs(*phase) < rescanPhase_)
			return;

		LOG(ExynosBECoreAf, Debug)
			<< "Rescanning at phase " << *phase;
		startScan(context);
	}

	if (steps_ >= maxSteps_) {
		endScan(context, controls::AfStateFailed);
		return;
	}

	step(context, *phase);
}

void Af::collectMetadata(IPAContext &context,
			 const IPAFrameContext &frameContext,
			 ControlList &metadata)
{
	if (!context.configuration.af.available)
		return;

	metadata.set(controls::AfState, frameContext.af.state);
	metadata.set(controls::AfPauseState, frameContext.af.pauseState);
}

/*
 * A mode change cancels whatever the old one was doing, without waiting for it
 * to finish, and always reports the algorithm as running again.
 */
void Af::setMode(IPAContext &context, int32_t mode)
{
	IPAActiveState &state = context.activeState;

	state.af.mode = mode;
	state.af.pauseState = controls::AfPauseStateRunning;

	if (mode == controls::AfModeContinuous)
		startScan(context);
	else
		state.af.state = controls::AfStateIdle;
}

/*
 * The slope is reset with the scan rather than carried across it. It is phase
 * per code at one subject distance, and a new scan is usually a new distance.
 */
void Af::startScan(IPAContext &context)
{
	IPAActiveState &state = context.activeState;

	state.af.state = controls::AfStateScanning;

	slope_ = defaultSlope_;
	previous_.reset();
	steps_ = 0;
	flat_ = 0;

	/*
	 * A step is taken *from* a position, and until something has written
	 * one the lens is whereever the module powered up -- so the first step
	 * of the first scan would be measured from a guess, and a guess that is
	 * against a rail cannot move. Drive the lens to the control's own
	 * default and wait for it, which costs one settle and makes every step
	 * after it a step from a known place.
	 */
	if (!state.af.position) {
		state.af.position = context.configuration.af.defPosition;
		settle_ = settleFrames_;
	}
}

void Af::endScan(IPAContext &context, int32_t state)
{
	IPAActiveState &active = context.activeState;

	active.af.state = state;

	if (active.af.pauseState == controls::AfPauseStatePausing)
		active.af.pauseState = controls::AfPauseStatePaused;
}

/*
 * One Newton step, which is the whole of the loop.
 */
void Af::step(IPAContext &context, double phase)
{
	const IPASessionConfiguration &config = context.configuration;
	IPAActiveState &state = context.activeState;

	int32_t position = state.af.position.value_or(config.af.defPosition);

	/*
	 * A secant slope once there are two points, because the tuned one is
	 * this module at one subject distance and the scene in front of it is
	 * usually at another. A negative measurement is not a slope -- the
	 * phase is monotonic in position, so it means something else moved --
	 * and taking it would send the next step the wrong way.
	 */
	if (previous_) {
		int32_t travelled = position - previous_->first;
		double turned = phase - previous_->second;

		if (std::abs(travelled) >= kMinSecantStep &&
		    std::abs(turned) >= kMinSecantPhase) {
			double measured = turned / travelled;

			if (measured > 0.0)
				slope_ = measured;
			else
				LOG(ExynosBECoreAf, Debug)
					<< "Ignoring a slope of " << measured;
		}
	}

	previous_ = { position, phase };

	int32_t next = std::clamp<int32_t>(position - std::lround(phase / slope_),
					   config.af.minPosition,
					   config.af.maxPosition);

	/*
	 * Against a rail with the phase still asking for more travel: the
	 * subject is outside what this lens can reach, which is a failed scan
	 * rather than a converged one.
	 */
	if (next == position) {
		LOG(ExynosBECoreAf, Debug)
			<< "Stalled at " << position << ", phase " << phase;
		endScan(context, controls::AfStateFailed);
		return;
	}

	LOG(ExynosBECoreAf, Debug)
		<< "Step " << steps_ << ": slope " << slope_ << ", " << position
		<< " -> " << next;

	state.af.position = next;
	settle_ = settleFrames_;
	steps_++;
}

/*
 * A step for a measurement off the end of the disparity window: an eighth of
 * the lens's travel in the direction the phase points. It is not a point on the
 * phase curve, so it does not take part in the secant.
 */
void Af::stepTowards(IPAContext &context, int edge)
{
	const IPASessionConfiguration &config = context.configuration;
	IPAActiveState &state = context.activeState;

	int32_t position = state.af.position.value_or(config.af.defPosition);
	int32_t stride = std::max<int32_t>(1, (config.af.maxPosition - config.af.minPosition) / 8);
	int32_t next = std::clamp<int32_t>(position - edge * stride,
					   config.af.minPosition,
					   config.af.maxPosition);

	if (next == position) {
		LOG(ExynosBECoreAf, Debug)
			<< "Stalled at " << position << ", phase off the "
			<< (edge > 0 ? "high" : "low") << " end";
		endScan(context, controls::AfStateFailed);
		return;
	}

	LOG(ExynosBECoreAf, Debug)
		<< "Step " << steps_ << ": phase off the "
		<< (edge > 0 ? "high" : "low") << " end, " << position << " -> " << next;

	previous_.reset();
	state.af.position = next;
	settle_ = settleFrames_;
	steps_++;
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
