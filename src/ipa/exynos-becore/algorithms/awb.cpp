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

namespace {

/*
 * One gain as the front end takes it.  The clamp is the register's, and it has
 * to be applied wherever a gain is produced -- a gain set from a request goes
 * to the same field as one the loop decided, and nothing downstream of here
 * looks at it again.
 */
uint32_t clampQ12(double q12)
{
	return static_cast<uint32_t>(std::clamp<double>(std::lround(q12), 1.0,
							EXYNOS_ISPFE_WB_GAIN_MAX));
}

uint32_t toQ12(double gain)
{
	return clampQ12(gain * EXYNOS_ISPFE_WB_GAIN_ONE);
}

} /* namespace */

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
	context.ctrlMap[&controls::AwbEnable] = ControlInfo(false, true, true);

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
	WhiteBalanceGains unity = {
		EXYNOS_ISPFE_WB_GAIN_ONE, EXYNOS_ISPFE_WB_GAIN_ONE,
		EXYNOS_ISPFE_WB_GAIN_ONE, EXYNOS_ISPFE_WB_GAIN_ONE,
	};

	context.activeState.awb.automatic.gains = unity;
	context.activeState.awb.automatic.colourTemperature = temperatureOf(unity);

	/*
	 * The manual half is seeded too, and not only for tidiness: a request
	 * that turns the loop off without saying what to replace it with has
	 * to leave the picture somewhere, and unity is the one white balance
	 * this algorithm can name without having metered anything.
	 */
	context.activeState.awb.manual = context.activeState.awb.automatic;
	context.activeState.awb.autoEnabled = true;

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

/*
 * The temperature a pair of gains stands for, which is the projection of the
 * chromaticity they were chosen to cancel.
 */
double Awb::temperatureOf(const WhiteBalanceGains &gains) const
{
	return project(double(EXYNOS_ISPFE_WB_GAIN_ONE) /
			       std::max<uint32_t>(gains[EXYNOS_ISPFE_WB_RED], 1),
		       double(EXYNOS_ISPFE_WB_GAIN_ONE) /
			       std::max<uint32_t>(gains[EXYNOS_ISPFE_WB_BLUE], 1));
}

/*
 * The gains a colour temperature asks for, which is project() run backwards.
 *
 * project() returns `a.cct + t * (b.cct - a.cct)` for the point at parameter
 * `t` along one segment of the locus in log chromaticity, so interpolating
 * that same segment at that same `t` -- in log space, not linear -- is its
 * exact inverse for any temperature on the polyline.  Round-tripped through
 * both, every kelvin from 1764 K to 15,000 K comes back within 2.9 K, and that
 * residual is the Q12 quantisation at the blue end rather than the geometry.
 *
 * **Below 1764 K the front end cannot hold the gain the locus asks for.**  A
 * neutral surface at 1500 K reads B/G 0.048, which wants 20.7x of blue against
 * a register that stops at 7.996x, so the gains clamp and read back as 1758 K.
 * Nothing is lost by it: the locus's 1500 K end is a table clamp rather than a
 * measured illuminant -- it sits at grid index -1 of the vendor's own tables --
 * and every calibrated point from 1800 K up fits, the warmest with 14 per cent
 * to spare.  The automatic loop meets the same ceiling in `toward()`, so this
 * is a property of the hardware and not of asking for a temperature by hand.
 *
 * A temperature outside the locus altogether clamps to an end point rather
 * than extrapolating: the locus is what the module was measured against, and
 * past its ends there is no measurement to continue.
 */
WhiteBalanceGains Awb::gainsFor(double cct) const
{
	unsigned int i = 0;

	while (i + 2 < locus_.size() && cct > locus_[i + 1].cct)
		i++;

	const Illuminant &a = locus_[i];
	const Illuminant &b = locus_[i + 1];
	double span = b.cct - a.cct;
	double t = span > 0.0 ? std::clamp((cct - a.cct) / span, 0.0, 1.0) : 0.0;
	double rg = std::exp(std::log(a.rg) + t * (std::log(b.rg) - std::log(a.rg)));
	double bg = std::exp(std::log(a.bg) + t * (std::log(b.bg) - std::log(a.bg)));

	return {
		toQ12(1.0 / rg), EXYNOS_ISPFE_WB_GAIN_ONE,
		EXYNOS_ISPFE_WB_GAIN_ONE, toQ12(1.0 / bg),
	};
}

/*
 * A white balance set from outside, and the contract libcamera gives it.
 *
 * `AwbEnable` false is what makes `ColourGains` and `ColourTemperature` mean
 * anything at all: with the loop running, either would be replaced by the next
 * statistics buffer.  The two are alternatives and the gains win, which is the
 * order libcamera's own reference implementation uses.
 *
 * A manual temperature here is not the dead reckoning it is elsewhere.  The
 * calibrated locus turns one of these into the other in *both* directions, so
 * gains set by hand still report the temperature they stand for -- and the
 * colour matrix and the colour LUT, which key on that temperature, follow a
 * manual white balance instead of being left wherever the loop last was.
 */
void Awb::queueRequest(IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	auto &awb = context.activeState.awb;

	const auto &enable = controls.get(controls::AwbEnable);
	if (enable && *enable != awb.autoEnabled) {
		awb.autoEnabled = *enable;
		LOG(ExynosBECoreAwb, Debug)
			<< (*enable ? "Auto" : "Manual") << " white balance";
	}

	frameContext.awb.autoEnabled = awb.autoEnabled;

	if (awb.autoEnabled)
		return;

	const auto &gains = controls.get(controls::ColourGains);
	const auto &temperature = controls.get(controls::ColourTemperature);

	if (gains) {
		awb.manual.gains[EXYNOS_ISPFE_WB_RED] = toQ12((*gains)[0]);
		awb.manual.gains[EXYNOS_ISPFE_WB_BLUE] = toQ12((*gains)[1]);
	} else if (temperature) {
		awb.manual.gains = gainsFor(*temperature);
	} else {
		return;
	}

	/*
	 * Reported from the gains rather than from what was asked for, so that
	 * a temperature past the end of the locus or a gain past the register's
	 * ceiling reads back as the one that was actually applied.
	 */
	awb.manual.colourTemperature = temperatureOf(awb.manual.gains);

	LOG(ExynosBECoreAwb, Debug)
		<< "Manual white balance red "
		<< awb.manual.gains[EXYNOS_ISPFE_WB_RED] /
			   double(EXYNOS_ISPFE_WB_GAIN_ONE)
		<< "x blue "
		<< awb.manual.gains[EXYNOS_ISPFE_WB_BLUE] /
			   double(EXYNOS_ISPFE_WB_GAIN_ONE)
		<< "x (" << awb.manual.colourTemperature << " K)";
}

/*
 * The estimate, which is updated whether or not it is the one being applied --
 * the grid is metered before the gains, so a manual white balance does not
 * change what this sees, and switching back to automatic should not have to
 * converge from wherever the manual gains left the picture.
 *
 * It writes no frame context.  This runs against whichever frame was last
 * prepared rather than the frame the statistics were metered from, so what it
 * decides belongs to no frame in particular -- and the frame it would write to
 * has already had its metadata emitted.  prepare() is where a frame's white
 * balance is chosen.
 */
void Awb::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  [[maybe_unused]] IPAFrameContext &frameContext,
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
	 * Grey world says what would make *this frame's average* neutral, which
	 * is a measurement of the scene and not of the light: content that is
	 * not itself neutral drags it, and the further from neutral the
	 * content, the further it goes.  Inverting that average directly is
	 * what leaves a warm room looking green.
	 *
	 * So the estimate is projected onto the locus this module was
	 * calibrated against before it is believed.  What comes back is the
	 * nearest illuminant the light can actually be, and the gains taken are
	 * the vendor's own for that illuminant rather than the reciprocal of an
	 * average.  It is the same move libipa's AwbBayes makes with its
	 * ctR_/ctB_ curves, without the search or the priors.
	 *
	 * It does not make grey world unbiased -- a scene that averages green
	 * still projects to a cooler illuminant than the real one -- but it
	 * bounds the error to a point on the locus instead of anywhere in the
	 * chromaticity plane.
	 */
	double cct = project(sums[0] / green, sums[3] / green);
	const WhiteBalanceGains wanted = gainsFor(cct);

	/*
	 * Damped, because the illuminant estimate itself is noisy frame to
	 * frame and a picture whose colour twitches is worse than one that lags.
	 */
	WhiteBalanceGains &gains = context.activeState.awb.automatic.gains;
	auto toward = [this](uint32_t gain, uint32_t target) {
		return clampQ12(gain + (double(target) - gain) * damping_);
	};

	gains[EXYNOS_ISPFE_WB_RED] =
		toward(gains[EXYNOS_ISPFE_WB_RED], wanted[EXYNOS_ISPFE_WB_RED]);
	gains[EXYNOS_ISPFE_WB_BLUE] =
		toward(gains[EXYNOS_ISPFE_WB_BLUE], wanted[EXYNOS_ISPFE_WB_BLUE]);

	/*
	 * Still read back from the *damped* gains rather than taken from the
	 * projection above, so that the temperature reported is the one the
	 * frame was actually corrected with.  The two agree once the loop has
	 * settled; while it is moving, the applied colour is what a consumer
	 * can see, and the colour matrix and the colour LUT key on this.
	 */
	context.activeState.awb.automatic.colourTemperature = temperatureOf(gains);

	LOG(ExynosBECoreAwb, Debug)
		<< "White balance red "
		<< gains[EXYNOS_ISPFE_WB_RED] / double(EXYNOS_ISPFE_WB_GAIN_ONE)
		<< "x blue "
		<< gains[EXYNOS_ISPFE_WB_BLUE] / double(EXYNOS_ISPFE_WB_GAIN_ONE)
		<< "x (illuminant " << green / sums[0] << ", " << green / sums[3]
		<< ", " << context.activeState.awb.automatic.colourTemperature
		<< " K)";
}

void Awb::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, ExynosBECoreParams *params)
{
	const auto &awb = context.activeState.awb;
	const auto &wanted = frameContext.awb.autoEnabled ? awb.automatic
							  : awb.manual;

	frameContext.awb.gains = wanted.gains;
	frameContext.awb.colourTemperature = wanted.colourTemperature;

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

	metadata.set(controls::AwbEnable, frameContext.awb.autoEnabled);
	metadata.set(controls::ColourGains, gains);
	metadata.set(controls::ColourTemperature,
		     static_cast<int32_t>(std::lround(frameContext.awb.colourTemperature)));
}

REGISTER_IPA_ALGORITHM(Awb, "Awb")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
