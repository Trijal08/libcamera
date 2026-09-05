/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core local tone mapping
 */

#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

using ToneAdjust = std::array<uint16_t, EXYNOS_BECORE_LTM_TONE_ADJUST_POINTS>;
using GuideCurve = std::array<uint16_t, EXYNOS_BECORE_LTM_CURVE_POINTS>;

namespace algorithms {

/*
 * The distilled tone mapper's runtime, wrapped.
 *
 * Defined in ltm.cpp, and defined there *whether or not* the library was
 * built in: without it the class still exists and refuses to load, which is
 * the same outcome as a missing weights file and takes the same path. That is
 * the point of the wrapper -- this header, and every use of the model below,
 * are identical in both builds, so there is no #ifdef anywhere near the
 * decision about which model runs.
 */
class StudentModel;

class Ltm : public Algorithm
{
public:
	Ltm();
	/*
	 * Out of line because student_ points at a type this header only
	 * declares; the destructor is where that would need the definition.
	 */
	~Ltm();

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPAConfigInfo &configInfo) override;
	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     ExynosBECoreParams *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const exynos_ispfe_stats_buffer *stats,
		     ControlList &metadata) override;

private:
	/* Levels are placed along the guide curve, so the two are one design. */
	static constexpr unsigned int kLevels = EXYNOS_BECORE_LTM_GRID_LEVELS;
	static constexpr unsigned int kColumns = EXYNOS_BECORE_LTM_GRID_COLUMNS;
	static constexpr unsigned int kRows = EXYNOS_BECORE_LTM_GRID_ROWS;
	/*
	 * **Points, not cells** -- 32 x 24 x 8, one per (cell, level) pair.
	 * The number of *cells* is kCellCount below, and confusing the two is
	 * a 6,144-against-768 error that indexes eight times past the end of
	 * the grid.
	 */
	static constexpr unsigned int kCells = EXYNOS_BECORE_LTM_GRID_POINTS;
	static constexpr unsigned int kCellCount = kColumns * kRows;
	/* The scaler's filter: two directions, sixteen phases, four taps. */
	static constexpr unsigned int kFilterTaps =
		EXYNOS_ISPFE_RGB_SCALER_DIRECTIONS *
		EXYNOS_ISPFE_RGB_SCALER_PHASES *
		EXYNOS_ISPFE_RGB_SCALER_TAPS;
	/* How far the grid's smoothing pass reaches, in cells either side. */
	static constexpr int kSmoothRadius = 2;
	/*
	 * How far the tuning file's guide curve may sit from the model's own
	 * copy of it, in samples of %EXYNOS_BECORE_LTM_CURVE_ONE.  They are the
	 * same measurement by two routes and differ in the last bit; anything
	 * more is a different axis.  See init().
	 */
	static constexpr unsigned int kGuideTolerance = 4;

	int readCurve(const ValueNode &node, const char *what, unsigned int points,
		      unsigned int one, uint16_t *out);
	void placeLevels();
	double guideInverse(const GuideCurve &curve, double coordinate) const;
	static unsigned int guideDeviation(const GuideCurve &curve);
	bool reduce(const exynos_ispfe_stats_thumbnail &thumbnail);
	bool loadStudent();
	bool runStudent(const exynos_ispfe_stats_thumbnail &thumbnail);
	void fitFilter(unsigned int scaleWidth, unsigned int scaleHeight);
	void dump(const exynos_ispfe_stats_thumbnail &thumbnail,
		  uint32_t sequence) const;
	void dumpGrid(uint32_t sequence) const;
	void frameBase();
	void frameCoefficients();
	void smooth();
	void computeBases();
	void curve(const std::array<double, kLevels> &bases,
		   std::array<double, kLevels> &slope,
		   std::array<double, kLevels> &bias) const;
	void testCell(unsigned int column, unsigned int row,
		      std::array<double, kLevels> &slope,
		      std::array<double, kLevels> &bias) const;
	void accumulate(unsigned int cell,
			const std::array<double, kLevels> &slope,
			const std::array<double, kLevels> &bias);

	/*
	 * The distilled student, when it is built in and its weights were
	 * found.  It is the default: it follows the vendor's own tone mapper
	 * to within a few percent at every conditioning where the fitted model
	 * below keeps about two thirds of the local contrast.  Null means the
	 * fitted model runs instead, which is a weaker picture and not a
	 * broken one, so nothing here fails on its account.
	 */
	std::unique_ptr<StudentModel> student_;
	/* Its output, 16 x 24 x 32, held so a frame allocates nothing. */
	std::vector<float> studentGrid_;
	std::string modelPath_;
	/* Set once, when a frame has fallen back, so the log says it once. */
	bool studentFailed_ = false;

	std::optional<ToneAdjust> toneAdjust_;
	/*
	 * The axis the grid is written on, and what is sent to the block.  It
	 * is the vendor's, checked against the copy the grid's coefficients
	 * were fitted against; see init().
	 */
	std::optional<GuideCurve> guide_;

	/*
	 * The reduced picture, as logarithms of its luma.  Every reader of it
	 * is an average, and the average that belongs on a set of brightnesses
	 * is the log one; taking the logarithm once here rather than in each
	 * of the 768 overlapping windows is also the only reason this is
	 * cheap.
	 */
	std::vector<double> logLuma_;
	/* The frame's own log-average, and one of the model's features. */
	double logPivot_ = 0.0;
	unsigned int mapColumns_ = 0;
	unsigned int mapRows_ = 0;

	/*
	 * This frame's curve, as the eight `(A, B, C)` the model predicts: the
	 * level's gain where a cell sits exactly at its knot, how much of the
	 * cell's departure from that knot reaches the gain, and the bias.
	 * Every cell reads the same twenty-four numbers, so what varies across
	 * the picture is the bases alone.
	 */
	std::array<double, kLevels> levelA_{};
	std::array<double, kLevels> levelB_{};
	std::array<double, kLevels> levelC_{};

	/*
	 * This frame's decision: a log-average a cell **and a level**, before
	 * and after smoothing.  The level axis is what separates a dark object
	 * from the wall behind it; see cellBases().
	 */
	std::vector<double> base_;
	/*
	 * The running sums computeBases() queries: one of the level's weights
	 * and one of the weighted samples, each with a zero first row and
	 * column.  Kept between frames only so the allocation is not repeated.
	 */
	std::vector<double> weightSum_;
	std::vector<double> valueSum_;

	std::vector<int32_t> slope_;
	std::vector<int32_t> bias_;
	/* Where each level sits in brightness, from @guide_; see placeLevels(). */
	std::array<double, kLevels> knots_;
	/* The levels in logarithms, and how far apart they sit there. */
	std::array<double, kLevels> logKnots_;
	std::array<double, kLevels> spacing_;
	bool haveGrid_ = false;

	/*
	 * The scaler's filter and the ratio it was fitted for.  Both are the
	 * driver's choices, reported on the thumbnail, so this cannot be
	 * computed until a first statistics buffer has arrived -- the frames
	 * before that run on the driver's own box filter, which is soft rather
	 * than wrong.
	 */
	std::array<int16_t, kFilterTaps> filterTaps_{};
	unsigned int filterWidth_ = 0;
	unsigned int filterHeight_ = 0;
	bool filterSent_ = false;
	/* Whether the three blocks have been handed back to the driver. */
	bool disabled_ = false;

	/*
	 * How much of the computed map to apply, where one is all of it and
	 * zero is the identity grid.  It is the A/B knob rather than a second
	 * tone curve: turning it down walks the whole grid back toward doing
	 * nothing.
	 */
	double strength_ = 1.0;
	double filter_ = 0.35;
	/*
	 * The exposure the metering asked for over the exposure the frame got,
	 * which is how hard the vendor's tone mapper is told to lift: it takes
	 * their grid's mean gain from 0.75 to 7.02 across ratios one to ten.
	 *
	 * The short ratio: the exposure the metering wanted for the frame over
	 * the exposure it got.  **Fixed at one, and not a knob**, because the
	 * guide curve moves with it -- their curve is a function of this ratio
	 * and of nothing in the picture -- so a setting that changed the grid
	 * without changing the axis would put every level's transform on the
	 * wrong brightness, which is exactly the mistake placeLevels() exists
	 * to prevent and would be silent.  Driving it needs the curve for the
	 * ratio driven; the curves for one, two and four are measured, and
	 * their near-law `g_r(v) = g_1(v * r)` is close but not exact.
	 *
	 * One is also what the vendor settles at: its short TET is sent on
	 * every frame and equals the exposure taken once its AE has converged,
	 * rising above one only for the frames in between.
	 */
	double tetRatio_ = 1.0;
	/*
	 * The long ratio: how much more exposure the shadows wanted than the
	 * frame got, from the AGC's shadow metering, per frame.  This is the
	 * axis the vendor actually moves on -- 1.2x to 8x on every live scene
	 * measured -- and the guide curve does *not* move with it, so it is
	 * safe to drive without touching the axis.  See Agc::shadowRatio().
	 */
	double longRatio_ = 1.0;
	/* Whether the field of bases is smoothed across cells; see smooth(). */
	bool smoothing_ = true;
	bool enabled_ = true;
	/*
	 * Whether a grid is computed at all.  Off leaves the two curves running
	 * over the driver's identity grid, which is what every mainline picture
	 * was until this algorithm existed -- and init() turns it off when the
	 * tuning file's axis is not the one the model describes.
	 */
	bool gridEnabled_ = true;
	bool testPattern_ = false;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
