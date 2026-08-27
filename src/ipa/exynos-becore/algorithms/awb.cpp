/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core auto white balance
 *
 * Grey world over the front end's white balance grid, which **is metered
 * before the gains rather than through them** -- so what it reports is the
 * illuminant itself and the gains are the estimate, not a correction to it.
 *
 * That was measured rather than assumed, and getting it the wrong way round is
 * not subtle: a closed loop multiplying the last gains by the observed ratio
 * runs away to the clamp within twenty frames while the ratio never moves,
 * because nothing it does can change what the grid sees. The check is that
 * grey world here lands on 8510 and 6703 in Q12 against the vendor's own
 * compiled-in 8473 and 6851 -- within half a percent and two percent.
 *
 * `libipa`'s AwbGrey is deliberately not used, and not because grey world is
 * beneath it. Its colour temperature comes from `ipa::estimateCCT()`, a fixed
 * generic RGB-to-XYZ matrix and McCamy's cubic; fed this sensor's own
 * calibrated locus, where the answer is definitional, it reads 3299 K at
 * 2800 K and **-183,145 K at 10,000 K**, McCamy outside its validity range. A
 * negative temperature would clamp the colour matrix table to its warmest cell
 * under a blue sky. The locus projection below is what this sensor was
 * actually calibrated with.
 */

#include "awb.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreAwb)

namespace algorithms {

int Awb::init(IPAContext &context, const ValueNode &tuningData)
{
	damping_ = tuningData["damping"].get<double>(damping_);

	for (const auto &point : tuningData["locus"].asList()) {
		auto cct = point["cct"].get<int32_t>();
		const ValueNode &chromaticity = point["chromaticity"];

		if (!cct || chromaticity.size() != 2) {
			LOG(ExynosBECoreAwb, Error)
				<< "Awb.locus wants a cct and two chromaticities"
				   " per point";
			return -EINVAL;
		}

		auto rg = chromaticity[0].get<double>();
		auto bg = chromaticity[1].get<double>();
		if (!rg || !bg || *rg <= 0.0 || *bg <= 0.0) {
			LOG(ExynosBECoreAwb, Error)
				<< "Awb.locus[" << locus_.size()
				<< "] has a chromaticity that is not positive";
			return -EINVAL;
		}

		/*
		 * The projection walks this as a polyline, so it has to be
		 * sorted -- an unsorted locus does not fail, it returns a
		 * colour temperature from the wrong segment.
		 */
		if (!locus_.empty() && *cct <= locus_.back().cct) {
			LOG(ExynosBECoreAwb, Error)
				<< "Awb.locus is not sorted at " << *cct << " K";
			return -EINVAL;
		}

		locus_.push_back({ *cct, *rg, *bg });
	}

	if (locus_.size() < 2) {
		LOG(ExynosBECoreAwb, Error)
			<< "Awb.locus has " << locus_.size()
			<< " points, which is not a polyline";
		return -EINVAL;
	}

	context.ctrlMap[&controls::ColourGains] =
		ControlInfo(0.0f, EXYNOS_ISPFE_WB_GAIN_MAX / float(EXYNOS_ISPFE_WB_GAIN_ONE),
			    1.0f);
	context.ctrlMap[&controls::ColourTemperature] =
		ControlInfo(locus_.front().cct, locus_.back().cct);

	LOG(ExynosBECoreAwb, Info)
		<< "Illuminant locus: " << locus_.size() << " points from "
		<< locus_.front().cct << " to " << locus_.back().cct << " K";

	return 0;
}

int Awb::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	/*
	 * Seeded at unity rather than at the driver's own default. Seeding at
	 * the default would need the default, and nothing reports it -- and it
	 * would make the loop's first correction relative to a number this IPA
	 * did not choose. Starting at unity costs a green first second and
	 * makes every gain afterwards this IPA's own.
	 */
	context.activeState.awb.gains = {
		EXYNOS_ISPFE_WB_GAIN_ONE, EXYNOS_ISPFE_WB_GAIN_ONE,
		EXYNOS_ISPFE_WB_GAIN_ONE, EXYNOS_ISPFE_WB_GAIN_ONE,
	};
	context.activeState.awb.colourTemperature =
		project(1.0 / (context.activeState.awb.gains[EXYNOS_ISPFE_WB_RED] /
			       double(EXYNOS_ISPFE_WB_GAIN_ONE)),
			1.0 / (context.activeState.awb.gains[EXYNOS_ISPFE_WB_BLUE] /
			       double(EXYNOS_ISPFE_WB_GAIN_ONE)));

	return 0;
}

/*
 * The nearest point on the calibrated locus polyline, in log chromaticity
 * because B/G spans a decade across it and a linear metric would let the blue
 * end decide every answer.
 */
double Awb::project(double rg, double bg) const
{
	double measured[2] = { std::log(std::max(rg, 1e-6)),
			       std::log(std::max(bg, 1e-6)) };
	double best = -1.0;
	double cct = locus_.front().cct;

	for (unsigned int i = 0; i + 1 < locus_.size(); i++) {
		const Illuminant &a = locus_[i];
		const Illuminant &b = locus_[i + 1];
		double pa[2] = { std::log(a.rg), std::log(a.bg) };
		double d[2] = { std::log(b.rg) - pa[0], std::log(b.bg) - pa[1] };
		double length = d[0] * d[0] + d[1] * d[1];
		double t = 0.0;

		if (length > 0.0)
			t = std::clamp(((measured[0] - pa[0]) * d[0] +
					(measured[1] - pa[1]) * d[1]) / length,
				       0.0, 1.0);

		double dx = measured[0] - (pa[0] + t * d[0]);
		double dy = measured[1] - (pa[1] + t * d[1]);
		double distance = std::hypot(dx, dy);

		if (best < 0.0 || distance < best) {
			best = distance;
			cct = a.cct + t * (b.cct - a.cct);
		}
	}

	return cct;
}

void Awb::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const exynos_ispfe_stats_buffer *stats,
		  [[maybe_unused]] ControlList &metadata)
{
	if (!stats || !(stats->stats_type & EXYNOS_ISPFE_STATS_AWB))
		return;

	const exynos_ispfe_stats_awb &awb = stats->awb;
	double sums[4] = {};

	for (unsigned int row = 0; row < awb.header.rows; row++) {
		for (unsigned int col = 0; col < awb.header.columns; col++) {
			const exynos_ispfe_stats_rggb_region &region =
				awb.regions[row * EXYNOS_ISPFE_STATS_COLUMNS + col];

			if (!region.usable_count)
				continue;

			for (unsigned int c = 0; c < 4; c++)
				sums[c] += static_cast<double>(region.sum[c]) /
					   region.usable_count;
		}
	}

	double green = (sums[1] + sums[2]) / 2;
	if (green <= 0.0 || sums[0] <= 0.0 || sums[3] <= 0.0)
		return;

	/*
	 * Damped, because the illuminant estimate itself is noisy frame to
	 * frame and a picture whose colour twitches is worse than one that lags.
	 */
	WhiteBalanceGains &gains = context.activeState.awb.gains;
	auto toward = [this](uint32_t gain, double wanted) {
		double next = gain + (wanted * EXYNOS_ISPFE_WB_GAIN_ONE - gain) *
				     damping_;

		return static_cast<uint32_t>(std::clamp<double>(
			std::lround(next), 1.0, EXYNOS_ISPFE_WB_GAIN_MAX));
	};

	gains[EXYNOS_ISPFE_WB_RED] =
		toward(gains[EXYNOS_ISPFE_WB_RED], green / sums[0]);
	gains[EXYNOS_ISPFE_WB_BLUE] =
		toward(gains[EXYNOS_ISPFE_WB_BLUE], green / sums[3]);

	/*
	 * The temperature comes from the *damped* gains rather than from the
	 * grid, so it lags with the colour instead of twitching ahead of it.
	 */
	context.activeState.awb.colourTemperature =
		project(double(EXYNOS_ISPFE_WB_GAIN_ONE) /
				std::max<uint32_t>(gains[EXYNOS_ISPFE_WB_RED], 1),
			double(EXYNOS_ISPFE_WB_GAIN_ONE) /
				std::max<uint32_t>(gains[EXYNOS_ISPFE_WB_BLUE], 1));

	frameContext.awb.gains = gains;
	frameContext.awb.colourTemperature =
		context.activeState.awb.colourTemperature;

	LOG(ExynosBECoreAwb, Debug)
		<< "White balance red "
		<< gains[EXYNOS_ISPFE_WB_RED] / double(EXYNOS_ISPFE_WB_GAIN_ONE)
		<< "x blue "
		<< gains[EXYNOS_ISPFE_WB_BLUE] / double(EXYNOS_ISPFE_WB_GAIN_ONE)
		<< "x (illuminant " << green / sums[0] << ", " << green / sums[3]
		<< ", " << context.activeState.awb.colourTemperature << " K)";
}

void Awb::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, ExynosBECoreParams *params)
{
	frameContext.awb.gains = context.activeState.awb.gains;
	frameContext.awb.colourTemperature =
		context.activeState.awb.colourTemperature;

	auto wb = params->frontEnd->block<ISPFEBlocks::WhiteBalance>();
	wb.setEnabled(true);

	for (unsigned int i = 0; i < EXYNOS_ISPFE_WB_GAINS; i++)
		wb->gains[i] = frameContext.awb.gains[i];
}

void Awb::collectMetadata([[maybe_unused]] IPAContext &context,
			  const IPAFrameContext &frameContext,
			  ControlList &metadata)
{
	/*
	 * libcamera's ColourGains is red and blue against green, which is what
	 * the front end takes -- the two green gains are held at unity by this
	 * algorithm and are not reported separately.
	 */
	float gains[2] = {
		static_cast<float>(frameContext.awb.gains[EXYNOS_ISPFE_WB_RED]) /
			EXYNOS_ISPFE_WB_GAIN_ONE,
		static_cast<float>(frameContext.awb.gains[EXYNOS_ISPFE_WB_BLUE]) /
			EXYNOS_ISPFE_WB_GAIN_ONE,
	};

	metadata.set(controls::ColourGains, gains);
	metadata.set(controls::ColourTemperature,
		     static_cast<int32_t>(std::lround(frameContext.awb.colourTemperature)));
}

REGISTER_IPA_ALGORITHM(Awb, "Awb")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
