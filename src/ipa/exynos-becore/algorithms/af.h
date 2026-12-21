/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core phase-detect autofocus
 */

#pragma once

#include <optional>
#include <stdint.h>
#include <utility>

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

namespace algorithms {

class Af : public Algorithm
{
public:
	Af() = default;
	~Af() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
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
	void collectMetadata(IPAContext &context,
			     const IPAFrameContext &frameContext,
			     ControlList &metadata) override;

private:
	std::optional<double> measure(const exynos_ispfe_stats_pdaf &pdaf,
				      int *edge) const;
	void stepTowards(IPAContext &context, int edge);

	void setMode(IPAContext &context, int32_t mode);
	void startScan(IPAContext &context);
	void endScan(IPAContext &context, int32_t state);
	void step(IPAContext &context, double phase);

	/* Where the loop believes the lens has to go per pixel of phase. */
	double slope_;

	/* The last position and phase a step was taken from, for the secant. */
	std::optional<std::pair<int32_t, double>> previous_;
	double tunedPhaseSign_ = 1.0;
	double phaseSign_ = 1.0;

	/* Frames left to ignore because the lens is still travelling. */
	unsigned int settle_ = 0;

	/* Steps taken in this scan, and consecutive frames with no peak. */
	unsigned int steps_ = 0;
	unsigned int flat_ = 0;

	/* Tuning. */
	double defaultSlope_;
	double focusedPhase_;
	double rescanPhase_;
	double minContrast_;
	unsigned int settleFrames_;
	unsigned int maxSteps_;
	unsigned int maxFlat_;
	int32_t defaultMode_;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
