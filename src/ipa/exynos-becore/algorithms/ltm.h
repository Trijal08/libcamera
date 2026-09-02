/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core local tone mapping
 */

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

using ToneAdjust = std::array<uint16_t, EXYNOS_BECORE_LTM_TONE_ADJUST_POINTS>;
using GuideCurve = std::array<uint16_t, EXYNOS_BECORE_LTM_CURVE_POINTS>;

namespace algorithms {

class Ltm : public Algorithm
{
public:
	Ltm();
	~Ltm() = default;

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

	int readCurve(const ValueNode &node, const char *what, unsigned int points,
		      unsigned int one, uint16_t *out);
	void buildGuide();
	double guide(double value) const;
	double guideInverse(double coordinate) const;
	bool reduce(const exynos_ispfe_stats_thumbnail &thumbnail);
	void fitFilter(unsigned int scaleWidth, unsigned int scaleHeight);
	void dump(const exynos_ispfe_stats_thumbnail &thumbnail,
		  uint32_t sequence) const;
	void frameBase();
	void smooth();
	double cellBase(unsigned int column, unsigned int row) const;
	double correction(double base, double logLuma) const;
	double weight(double base, double logLuma) const;
	void curve(double base, std::array<double, kLevels> &slope,
		   std::array<double, kLevels> &bias) const;
	void testCell(unsigned int column, unsigned int row,
		      std::array<double, kLevels> &slope,
		      std::array<double, kLevels> &bias) const;
	void accumulate(unsigned int cell,
			const std::array<double, kLevels> &slope,
			const std::array<double, kLevels> &bias);

	std::optional<ToneAdjust> toneAdjust_;
	std::optional<GuideCurve> guide_;
	std::optional<GuideCurve> tuningGuide_;

	/*
	 * The reduced picture, as logarithms of its luma.  Every reader of it
	 * is an average, and the average that belongs on a set of brightnesses
	 * is the log one; taking the logarithm once here rather than in each
	 * of the 768 overlapping windows is also the only reason this is
	 * cheap.
	 */
	std::vector<double> logLuma_;
	/* The frame's own log-average, which every cell is placed against. */
	double logPivot_ = 0.0;
	unsigned int mapColumns_ = 0;
	unsigned int mapRows_ = 0;

	/* This frame's decision: one log-average a cell, before and after smoothing. */
	std::vector<double> base_;

	std::vector<int32_t> slope_;
	std::vector<int32_t> bias_;
	std::array<double, kLevels> knots_;
	/* The interval each level's slope is the chord across; see buildGuide(). */
	std::array<double, kLevels> chordLow_;
	std::array<double, kLevels> chordHigh_;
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

	double fullScale_ = 32727.0;
	/*
	 * How much of the computed map to apply, where one is all of it and
	 * zero is the identity grid.  It is the A/B knob rather than a second
	 * compression: turning it down walks the whole grid back toward doing
	 * nothing, not toward some other tone curve.
	 */
	double strength_ = 1.0;
	/*
	 * How much of the frame's range survives, in stops per stop about the
	 * pivot.  One is the identity; this is the one number that says how
	 * strong the tone mapping is.
	 */
	double compression_ = 0.65;
	/*
	 * How far from a cell's own base its correction still applies, in nats
	 * of brightness -- two stops.  It is what makes the grid bilateral
	 * rather than a spatially varying curve, and what stops a sky cell's
	 * correction reaching a dark treetop in the same cell.
	 */
	double reach_ = 0.8;
	/*
	 * How much of the local half to apply, where zero is a purely global
	 * tone curve and one is the whole of a cell's correction applied
	 * locally.  It is the only thing here that can make a flat surface
	 * uneven, so it is small on purpose; see correction().
	 */
	double local_ = 0.3;
	/* How far a pixel may be pulled down and pushed up; see correction(). */
	double maxDarkening_ = 0.4;
	double maxLift_ = 0.9;
	double filter_ = 0.35;
	double guideExponent_ = 0.5;
	/* Whether the exponent field is smoothed across cells; see smooth(). */
	bool smoothing_ = true;
	bool enabled_ = true;
	bool gridEnabled_ = true;
	bool testPattern_ = false;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
