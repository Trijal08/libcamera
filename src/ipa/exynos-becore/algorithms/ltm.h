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
	/* Samples of the guide curve reduce() interpolates nothing between. */
	static constexpr unsigned int kGuideTable = 1024;
	/* Bins of the local histogram each cell's curve comes out of. */
	static constexpr unsigned int kBins = 16;
	/* The scaler's filter: two directions, sixteen phases, four taps. */
	static constexpr unsigned int kFilterTaps =
		EXYNOS_ISPFE_RGB_SCALER_DIRECTIONS *
		EXYNOS_ISPFE_RGB_SCALER_PHASES *
		EXYNOS_ISPFE_RGB_SCALER_TAPS;
	/* Half-steps, so a level's slope is a chord across its own interval. */
	static constexpr unsigned int kSamples = 2 * kLevels - 1;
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
	void global();
	void smooth();
	void mapCell(unsigned int column, unsigned int row,
		     std::array<double, kLevels> &slope,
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

	/* The reduced picture the local histograms are taken from. */
	std::vector<double> coordinates_;
	/*
	 * The guide curve as a table, because reduce() applies it once per
	 * sample and the thumbnail has four times the motion map's samples.
	 * std::pow() there was measured at 0.22 ms a frame against 0.04 for
	 * this, on a curve that never moves within a stream.
	 */
	std::array<double, kGuideTable + 1> guideTable_;
	std::array<double, kBins + 1> globalCdf_{};
	std::array<double, kSamples> samples_;
	unsigned int mapColumns_ = 0;
	unsigned int mapRows_ = 0;

	/* This frame's grid before smoothing, cell-major then by level. */
	std::vector<double> cellSlope_;
	std::vector<double> cellBias_;

	std::vector<int32_t> slope_;
	std::vector<int32_t> bias_;
	std::array<double, kLevels> knots_;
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
	double strength_ = 0.5;
	double clipLimit_ = 2.0;
	double maxGain_ = 1.6;
	double filter_ = 0.35;
	double guideExponent_ = 0.5;
	/*
	 * How far each cell's curve is pulled toward the frame's own, and
	 * whether the grid is then smoothed across cells.  Together they are
	 * what stops a flat surface banding at the cell pitch; see global().
	 */
	double anchor_ = 0.5;
	bool smoothing_ = true;
	bool enabled_ = true;
	bool gridEnabled_ = true;
	bool testPattern_ = false;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
