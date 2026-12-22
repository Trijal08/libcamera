/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core auto white balance
 *
 * A search along the calibrated illuminant locus for the temperature that
 * makes the most of the frame neutral, weighted by how likely that
 * temperature is at the scene's brightness.  Not grey world: what replaced it
 * is described at process(), and the picture that made the case is in
 * `research/data/camera-comparison-2026-09-01/`.
 *
 * It runs over the front end's white balance grid, which **is metered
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

#include "brightness.h"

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
	startTemperature_ = tuningData["startTemperature"].get<double>(startTemperature_);
	deltaLimit_ = tuningData["deltaLimit"].get<double>(deltaLimit_);
	priorWeight_ = tuningData["priorWeight"].get<double>(priorWeight_);
	minUsableFraction_ =
		tuningData["minUsableFraction"].get<double>(minUsableFraction_);
	maxDarkFraction_ =
		tuningData["maxDarkFraction"].get<double>(maxDarkFraction_);
	minZones_ = tuningData["minZones"].get<uint32_t>(minZones_);

	if (deltaLimit_ <= 0.0) {
		LOG(ExynosBECoreAwb, Error)
			<< "Awb.deltaLimit has to be positive -- it is the"
			   " squared error at which a region stops voting";
		return -EINVAL;
	}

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

	int ret = readPriors(tuningData);
	if (ret)
		return ret;

	context.ctrlMap[&controls::ColourGains] =
		ControlInfo(0.0f, EXYNOS_ISPFE_WB_GAIN_MAX / float(EXYNOS_ISPFE_WB_GAIN_ONE),
			    1.0f);
	context.ctrlMap[&controls::ColourTemperature] =
		ControlInfo(locus_.front().cct, locus_.back().cct);
	context.ctrlMap[&controls::AwbEnable] = ControlInfo(false, true, true);

	LOG(ExynosBECoreAwb, Info)
		<< "Illuminant locus: " << locus_.size() << " points from "
		<< locus_.front().cct << " to " << locus_.back().cct << " K, "
		<< priors_.size() << " brightness priors";

	return 0;
}

/*
 * The likelihood of each illuminant at each scene brightness, which is the
 * only part of this algorithm that is not a measurement of the module.
 *
 * It is derived rather than chosen -- `camera-becore-ccm.py` emits it from the
 * vendor's own colour matrix table, on the argument that the illuminants a
 * manufacturer ships a matrix for at a given brightness are the illuminants it
 * expects to meet there.  Above about bv 7 that table carries daylight
 * matrices only, so tungsten outdoors is what this rules out.  The bounds at
 * both ends are the locus's calibrated range rather than its extent: its four
 * outermost points are table clamps, not measured illuminants.
 *
 * Missing priors are not an error.  Without them this is the search alone,
 * which is the half that does the work; see the note at coarse search.
 */
int Awb::readPriors(const ValueNode &tuningData)
{
	const ValueNode &priors = tuningData["priors"];

	if (!priors)
		return 0;

	for (const auto &entry : priors.asList()) {
		auto bv = entry["bv"].get<double>();
		auto temperatures =
			entry["cct"].get<std::vector<double>>();
		auto probabilities =
			entry["probability"].get<std::vector<double>>();

		if (!bv || !temperatures || !probabilities ||
		    temperatures->size() != probabilities->size() ||
		    temperatures->empty()) {
			LOG(ExynosBECoreAwb, Error)
				<< "Awb.priors[" << priors_.size()
				<< "] wants a bv and equal-length cct and"
				   " probability lists";
			return -EINVAL;
		}

		/*
		 * Interpolating between two brightnesses needs them ordered,
		 * and a zero probability would make the log of it infinite --
		 * an illuminant this refuses outright rather than merely
		 * doubts is not something a prior should be able to express.
		 */
		if (!priors_.empty() && *bv <= priors_.back().bv) {
			LOG(ExynosBECoreAwb, Error)
				<< "Awb.priors is not sorted at bv " << *bv;
			return -EINVAL;
		}

		Prior prior = { *bv, {} };
		double last = 0.0;

		for (unsigned int i = 0; i < temperatures->size(); i++) {
			if ((*probabilities)[i] <= 0.0) {
				LOG(ExynosBECoreAwb, Error)
					<< "Awb.priors[" << priors_.size()
					<< "] has a probability that is not"
					   " positive";
				return -EINVAL;
			}

			if (i && (*temperatures)[i] <= last) {
				LOG(ExynosBECoreAwb, Error)
					<< "Awb.priors[" << priors_.size()
					<< "] is not sorted at "
					<< (*temperatures)[i] << " K";
				return -EINVAL;
			}

			last = (*temperatures)[i];
			prior.likelihood.push_back({ last, (*probabilities)[i] });
		}

		priors_.push_back(std::move(prior));
	}

	return 0;
}

int Awb::configure(IPAContext &context, const IPAConfigInfo &configInfo)
{
	/*
	 * A stream starts where this camera's last one ended, which is where
	 * the light most likely still is, or else at the calibrated gains of
	 * a common illuminant. Unity is no starting point: the sensor sees more
	 * green than either of the other colours, so unity gains are a green
	 * picture until the loop has caught up.
	 */
	WhiteBalanceGains start = lastGains_.value_or(gainsFor(startTemperature_));
	settled_ = lastGains_.has_value();

	/*
	 * Another sensor of the same camera was looking at this light a frame
	 * ago. Its colour temperature carries over where its gains cannot:
	 * the gains that temperature takes are this sensor's own.
	 */
	if (configInfo.colourTemperature) {
		start = gainsFor(configInfo.colourTemperature);
		settled_ = true;
	}

	context.activeState.awb.automatic.gains = start;
	context.activeState.awb.automatic.colourTemperature = temperatureOf(start);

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
Chromaticity Awb::chromaticityFor(double cct) const
{
	unsigned int i = 0;

	while (i + 2 < locus_.size() && cct > locus_[i + 1].cct)
		i++;

	const Illuminant &a = locus_[i];
	const Illuminant &b = locus_[i + 1];
	double span = b.cct - a.cct;
	double t = span > 0.0 ? std::clamp((cct - a.cct) / span, 0.0, 1.0) : 0.0;

	return {
		std::exp(std::log(a.rg) + t * (std::log(b.rg) - std::log(a.rg))),
		std::exp(std::log(a.bg) + t * (std::log(b.bg) - std::log(a.bg))),
	};
}

WhiteBalanceGains Awb::gainsFor(double cct) const
{
	const Chromaticity neutral = chromaticityFor(cct);

	return {
		toQ12(1.0 / neutral.rg), EXYNOS_ISPFE_WB_GAIN_ONE,
		EXYNOS_ISPFE_WB_GAIN_ONE, toQ12(1.0 / neutral.bg),
	};
}

/*
 * How far this frame is from neutral if the light is at `cct`, summed over the
 * metered regions -- and **saturating**, which is the whole point.
 *
 * A region that no illuminant on the locus can make grey is not evidence about
 * the light.  A blue sky is blue under every candidate, so once its error
 * passes `deltaLimit` it contributes that constant to every candidate alike
 * and stops choosing between them.  Only regions some candidate can bring near
 * neutral discriminate, which is grey-*pixel* selection written as a robust
 * loss instead of a threshold: nothing has to decide what a region *is*.
 *
 * That is what a frame of mostly sky needs, and it is what the average this
 * replaced could not do -- an average has no way to weigh a region less, so a
 * blue half-frame moved the estimate exactly as far as the sky was blue.
 * Measured on `research/data/camera-comparison-2026-09-01/`: the average of
 * that frame is within 6 per cent of neutral, which is grey world succeeding
 * at its own definition and getting the light wrong by nearly two stops of
 * red-to-blue gain ratio.
 *
 * The chromaticities are the grid's own, not the gains': the grid is metered
 * before them, so a candidate is tested against what the sensor saw rather
 * than against what the last frame was corrected with.  Upstream's equivalent
 * has to divide the applied gains back out first, and cannot be checked
 * against the ideal because its statistics have already been through them.
 */
double Awb::colourError(const std::vector<Chromaticity> &zones, double cct) const
{
	const Chromaticity neutral = chromaticityFor(cct);
	double sum = 0.0;

	for (const Chromaticity &zone : zones) {
		double deltaR = zone.rg / neutral.rg - 1.0;
		double deltaB = zone.bg / neutral.bg - 1.0;

		sum += std::min(deltaR * deltaR + deltaB * deltaB, deltaLimit_);
	}

	return sum;
}

/*
 * Whether some illuminant on the locus brings a region near enough to neutral
 * for it to choose between them.  The one nearest it stands for them all.
 */
bool Awb::votes(const Chromaticity &zone) const
{
	return colourError({ zone }, project(zone.rg, zone.bg)) < deltaLimit_;
}

/*
 * How likely `cct` is at brightness `bv`, interpolated between the two
 * brightnesses either side of it and held flat past the ends.  A brightness
 * outside the table is not extrapolated: past the ends there is no table to
 * continue, the same rule the locus follows.
 */
double Awb::priorAt(double bv, double cct) const
{
	if (priors_.empty())
		return 1.0;

	auto evaluate = [](const Prior &prior, double t) {
		const auto &points = prior.likelihood;

		if (t <= points.front().first)
			return points.front().second;
		if (t >= points.back().first)
			return points.back().second;

		for (unsigned int i = 0; i + 1 < points.size(); i++) {
			if (t > points[i + 1].first)
				continue;

			double span = points[i + 1].first - points[i].first;
			double u = span > 0.0 ? (t - points[i].first) / span : 0.0;

			return points[i].second +
			       u * (points[i + 1].second - points[i].second);
		}

		return points.back().second;
	};

	if (bv <= priors_.front().bv)
		return evaluate(priors_.front(), cct);
	if (bv >= priors_.back().bv)
		return evaluate(priors_.back(), cct);

	for (unsigned int i = 0; i + 1 < priors_.size(); i++) {
		if (bv > priors_[i + 1].bv)
			continue;

		double span = priors_[i + 1].bv - priors_[i].bv;
		double t = span > 0.0 ? (bv - priors_[i].bv) / span : 0.0;

		return evaluate(priors_[i], cct) * (1.0 - t) +
		       evaluate(priors_[i + 1], cct) * t;
	}

	return evaluate(priors_.back(), cct);
}

/*
 * The most likely illuminant: the temperature minimising the colour error less
 * the log of its prior likelihood, which is the log likelihood of the whole
 * estimate up to a constant.
 *
 * **The search is what fixes a sky, and the prior is the safety net.** Said
 * the other way round because it is tempting to believe the opposite: a prior
 * cannot rescue an error surface whose minimum is in the wrong place, and the
 * saturating error is what stops the sky putting it there. What the prior adds
 * is a refusal to believe an illuminant that the brightness makes implausible
 * -- tungsten in daylight -- and a bound at the ends of the calibrated locus.
 *
 * Stepped in mireds rather than kelvin because that is the scale the locus is
 * even in: 500 K matters at the warm end and is invisible at the cool one, and
 * a search stepped in kelvin spends most of its samples where nothing changes.
 * The step is a hundredth of the locus's own span, and the parabola through
 * the winning sample and its neighbours takes the answer below it -- the same
 * refinement upstream makes, and for the same reason, which is that the error
 * surface is smooth and the sampling is not the precision anyone wants.
 *
 * The sum is over regions and the prior is per frame, so their balance depends
 * on how many regions the grid has. That is upstream's arrangement too;
 * `priorWeight` is the knob if a grid geometry ever makes it wrong.
 */
double Awb::search(const std::vector<Chromaticity> &zones, double bv) const
{
	constexpr unsigned int kSteps = 100;

	double warmest = 1e6 / locus_.front().cct;
	double coolest = 1e6 / locus_.back().cct;
	double step = (warmest - coolest) / kSteps;
	double best = 0.0;
	unsigned int bestStep = 0;
	std::vector<double> scores;

	scores.reserve(kSteps + 1);

	for (unsigned int i = 0; i <= kSteps; i++) {
		double cct = 1e6 / (coolest + i * step);
		double score = colourError(zones, cct) -
			       priorWeight_ * std::log(priorAt(bv, cct));

		scores.push_back(score);

		if (!i || score < best) {
			best = score;
			bestStep = i;
		}
	}

	double offset = 0.0;

	if (bestStep > 0 && bestStep < kSteps) {
		double a = scores[bestStep - 1];
		double b = scores[bestStep];
		double c = scores[bestStep + 1];
		double curvature = a - 2 * b + c;

		if (curvature > 0.0)
			offset = std::clamp(0.5 * (a - c) / curvature, -1.0, 1.0);
	}

	double mired = coolest + (bestStep + offset) * step;

	return std::clamp<double>(1e6 / mired, locus_.front().cct,
				  locus_.back().cct);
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
	std::vector<Chromaticity> zones;
	unsigned int voting = 0;
	double sums[4] = {};

	zones.reserve(awb.header.rows * awb.header.columns);

	for (unsigned int row = 0; row < awb.header.rows; row++) {
		for (unsigned int col = 0; col < awb.header.columns; col++) {
			const exynos_ispfe_stats_rggb_region &region =
				awb.regions[row * EXYNOS_ISPFE_STATS_COLUMNS + col];

			if (!region.usable_count)
				continue;

			/*
			 * The hardware has already dropped the dark and the
			 * saturated samples from the sums rather than clamping
			 * them in, and it reports how many of each it dropped.
			 * A region that kept only a minority of its cell is
			 * still a mean, but of whatever survived a clipped
			 * highlight or a black shadow -- so it is thrown away
			 * here rather than trusted equally.
			 *
			 * Dark samples say more than that.  The threshold is
			 * black, so a region that dropped more than a few of
			 * them is one the noise reaches across: what it kept is
			 * the upper half of the noise, which is the same in
			 * every colour and would read as a light of its own.
			 */
			unsigned int counted = region.usable_count +
					       region.dark_count +
					       region.saturated_count;
			if (counted &&
			    (region.usable_count < minUsableFraction_ * counted ||
			     region.dark_count > maxDarkFraction_ * counted))
				continue;

			double channels[4];
			for (unsigned int c = 0; c < 4; c++)
				channels[c] = static_cast<double>(region.sum[c]) /
					      region.usable_count;

			double g = (channels[1] + channels[2]) / 2;
			if (g <= 0.0 || channels[0] <= 0.0 || channels[3] <= 0.0)
				continue;

			for (unsigned int c = 0; c < 4; c++)
				sums[c] += channels[c];

			zones.push_back({ channels[0] / g, channels[3] / g });
			if (votes(zones.back()))
				voting++;
		}
	}

	/*
	 * Too little of the frame is usable to say anything about the light,
	 * so the last estimate stands.  It is a better answer than one made
	 * from a handful of regions, and unlike a fallback illuminant it does
	 * not put a step in the picture every time a frame is marginal.
	 *
	 * Only regions that vote count.  With none, every candidate scores the
	 * same and the prior alone would choose, whatever the light is.
	 */
	if (voting < minZones_) {
		LOG(ExynosBECoreAwb, Debug)
			<< "Holding the white balance: " << voting << " of "
			<< zones.size() << " usable regions vote, "
			<< minZones_ << " wanted";
		return;
	}

	double green = (sums[1] + sums[2]) / 2;
	if (green <= 0.0 || sums[0] <= 0.0 || sums[3] <= 0.0)
		return;

	/*
	 * The illuminant the frame is most consistent with, which is not the
	 * illuminant that would make its average neutral.  What the difference
	 * is worth is a whole picture: see colourError().
	 *
	 * The temperature is the answer rather than a projection of one, so
	 * the gains taken are the vendor's own for that illuminant and the
	 * colour matrix and colour LUT that key on it are being indexed by
	 * something the search actually chose.
	 */
	double bv = brightnessValue(context);
	double cct = search(zones, bv);
	const WhiteBalanceGains wanted = gainsFor(cct);

	/*
	 * Damped, because the illuminant estimate itself is noisy frame to
	 * frame and a picture whose colour twitches is worse than one that lags.
	 */
	WhiteBalanceGains &gains = context.activeState.awb.automatic.gains;
	const double damping = settled_ ? damping_ : 1.0;
	auto toward = [damping](uint32_t gain, uint32_t target) {
		return clampQ12(gain + (double(target) - gain) * damping);
	};
	settled_ = true;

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
	lastGains_ = gains;

	/*
	 * The frame average is still reported, because it is what grey world
	 * would have answered and the gap between the two is the only thing
	 * that says this algorithm is doing anything.
	 */
	LOG(ExynosBECoreAwb, Debug)
		<< "White balance red "
		<< gains[EXYNOS_ISPFE_WB_RED] / double(EXYNOS_ISPFE_WB_GAIN_ONE)
		<< "x blue "
		<< gains[EXYNOS_ISPFE_WB_BLUE] / double(EXYNOS_ISPFE_WB_GAIN_ONE)
		<< "x (" << context.activeState.awb.automatic.colourTemperature
		<< " K, searched " << cct << " K at bv " << bv << " over "
		<< zones.size() << " regions, grey world would say "
		<< project(sums[0] / green, sums[3] / green) << " K)";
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
