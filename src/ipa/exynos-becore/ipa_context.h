/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core IPA context
 */

#pragma once

#include <array>
#include <memory>
#include <optional>
#include <stdint.h>

#include <linux/media/samsung/exynos-becore-config.h>
#include <linux/media/samsung/exynos-ispfe-config.h>

#include <libcamera/base/utils.h>

#include <libcamera/controls.h>
#include <libcamera/geometry.h>

#include <libipa/camera_sensor_helper.h>
#include <libipa/fc_queue.h>

namespace libcamera {

namespace ipa::exynos_becore {

using Matrix = std::array<int16_t, EXYNOS_BECORE_CCM_COEFFICIENTS>;
using WhiteBalanceGains = std::array<uint32_t, EXYNOS_ISPFE_WB_GAINS>;

/*
 * What one configuration of the graph fixed, and what therefore cannot change
 * until the next one. Everything here is read from the sensor or the tuning
 * file rather than decided by an algorithm.
 */
struct IPASessionConfiguration {
	struct {
		utils::Duration lineDuration;
		int32_t minExposure;
		int32_t maxExposure;
		int32_t defExposure;
		int32_t minGainCode;
		int32_t maxGainCode;
		int32_t defGainCode;
		/* The image's lines, and how many of a frame's cannot be exposed */
		int32_t height;
		int32_t exposureMargin;
		int32_t minFrameLength;
		int32_t maxFrameLength;
	} sensor;

	/*
	 * The two numbers the APEX brightness value needs that no control
	 * carries. They come from the colour matrices' own tuning node, because
	 * indexing that table is the only thing either of them is for.
	 */
	struct {
		double aperture;
		double baseIso;
	} lens;

	/*
	 * The focus actuator's range, in the DAC codes its one control takes,
	 * and whether there is one at all. Two of the three cameras on this
	 * board are fixed focus and report no lens, so `available` is what
	 * every focus decision is gated on -- there is nothing to drive and
	 * nothing to advertise.
	 *
	 * These are codes and not dioptres. Converting them needs two known
	 * subject distances measured on this module, and nothing has measured
	 * them, so the units this IPA works in are the actuator's own.
	 */
	struct {
		bool available;
		int32_t minPosition;
		int32_t maxPosition;
		int32_t defPosition;
	} af;

	/*
	 * The back end's geometry, and the one number of it a tuning tree is
	 * keyed on. `SCALER_RATIO` is the crop over the chain -- the same
	 * quantity the driver derives YUVNR's BINNING register from, and the
	 * vendor takes the scaler's ratios from the crop the same way. It is
	 * fixed for a configuration rather than per frame.
	 */
	struct {
		Rectangle crop;
		Size size;
		double scalerRatio;
	} chain;

	/*
	 * Where the image the sensor sends lies on its pixel array, which is
	 * what a ScalerCrop is given in, and that image's size, which is what
	 * the back end's crop window is given in.
	 */
	struct {
		Rectangle analogCrop;
		Size outputSize;
	} zoom;

	/*
	 * A raw stream runs the front end and nothing else -- no back-end
	 * parameters buffer exists for it, and today no statistics are queued
	 * either. Algorithms that only reach the back end sit out.
	 */
	bool raw;
};

/*
 * What the loops currently believe, carried between frames. An algorithm reads
 * this to start from where it left off and writes it so the next frame does
 * too; what a *particular* frame was given is in its frame context instead.
 */
struct IPAActiveState {
	/* The ScalerCrop frames are taken with until a request changes it */
	struct {
		Rectangle scalerCrop;
	} zoom;

	/*
	 * `exposure` and `gainCode` are what the sensor is to be driven to,
	 * whoever decided them -- the loop when an axis is automatic, a request
	 * when it is not -- because the sensor is written from one place and
	 * has no interest in which.  The two axes are separate because
	 * libcamera's contract makes them separate: `ExposureTimeMode` and
	 * `AnalogueGainMode` are independent, and `AeEnable` is the shorthand
	 * that sets both.
	 */
	struct {
		int32_t exposure;
		int32_t gainCode;
		/* How long a frame may be, in lines: what was asked, in the mode */
		int32_t minFrameLength;
		int32_t maxFrameLength;
		double luma;
		/*
		 * How much more exposure the shadows wanted than the frame got,
		 * clamped at one: the vendor's "long TET" over its short one,
		 * and the whole of what lifts its shadows.  The tone mapper
		 * conditions on it; see Agc::shadowRatio().
		 */
		double longRatio;
		int32_t meteringMode;
		int32_t constraintMode;
		int32_t exposureMode;
		int32_t flickerMode;
		utils::Duration flickerPeriod;
		bool autoExposure;
		bool autoGain;
	} agc;

	/*
	 * What the loop has estimated and what an application has asked for,
	 * kept apart rather than in one place.  The estimate keeps converging
	 * while a manual white balance is in force -- the grid is metered
	 * before the gains, so nothing the gains do changes what it sees -- and
	 * switching back to automatic then resumes from where the scene
	 * actually is instead of from whatever was set by hand.
	 */
	struct {
		struct {
			WhiteBalanceGains gains;
			double colourTemperature;
		} automatic, manual;
		bool autoEnabled;
	} awb;

	struct {
		Matrix matrix;
	} ccm;

	/*
	 * Where the focus lens is to be driven, in the actuator's own codes,
	 * and unset until something has decided. Unset is not the same as the
	 * default position: it means nothing has asked for the lens to be
	 * anywhere, so nothing writes to it.
	 *
	 * `state` and `pauseState` are libcamera's AfState and AfPauseState,
	 * which are the algorithm's whole externally visible state -- there is
	 * no control that reports where the lens is, because reporting that
	 * means reporting dioptres.
	 */
	struct {
		std::optional<int32_t> position;
		int32_t mode;
		int32_t state;
		int32_t pauseState;
	} af;
};

/*
 * One frame's own state.
 *
 * `sensor` is what the frame was *taken* at, which is not what the loops have
 * since asked for -- the difference is the whole reason this queue exists.
 */
struct IPAFrameContext : public FrameContext {
	struct {
		int32_t exposure;
		int32_t gainCode;
	} sensor;

	struct {
		double luma;
		double longRatio;
		int32_t exposure;
		int32_t gainCode;
		int32_t meteringMode;
		int32_t constraintMode;
		int32_t exposureMode;
		int32_t flickerMode;
		utils::Duration flickerPeriod;
		bool autoExposure;
		bool autoGain;
	} agc;

	struct {
		WhiteBalanceGains gains;
		double colourTemperature;
		bool autoEnabled;
	} awb;

	struct {
		Matrix matrix;
	} ccm;

	struct {
		std::optional<int32_t> position;
		int32_t mode;
		int32_t state;
		int32_t pauseState;
	} af;

	struct {
		Rectangle scalerCrop;
	} zoom;
};

struct IPAContext {
	IPAContext(unsigned int frameContextSize)
		: frameContexts(frameContextSize)
	{
	}

	IPASessionConfiguration configuration;
	IPAActiveState activeState;

	FCQueue<IPAFrameContext> frameContexts;

	/*
	 * The sensor's gain law, which is what turns a gain into the code the
	 * control takes. Without it an AGC multiplies a *code* by a ratio, and
	 * on this sensor that is not gain at all -- code 1 times 1.25 is code
	 * 1, so the loop cannot leave the bottom of the range.
	 */
	std::unique_ptr<CameraSensorHelper> camHelper;

	/*
	 * The sensor's own control map, kept because a ControlList sent back to
	 * it has to be built over *its* ids: a list built over libcamera's
	 * control ids and filled with V4L2 CIDs asserts on the first read.
	 */
	ControlInfoMap sensorControls;

	/*
	 * The focus actuator's, kept for the same reason and empty where the
	 * camera has no lens.
	 */
	ControlInfoMap lensControls;

	/* What the algorithms advertise to the application. */
	ControlInfoMap::Map ctrlMap;
};

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
