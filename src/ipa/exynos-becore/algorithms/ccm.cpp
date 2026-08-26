/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core colour correction
 *
 * The colour matrix is a calibration the *scene* indexes. The vendor tunes it
 * as a two-dimensional table, brightness bands by colour temperature regions,
 * both axes overlapping so that a scene moving between cells crosses a blend
 * rather than a step -- `ghawb::CCMSelectionImpl::SelectCCM` and the
 * `FindIndexInOverlapRange` beneath it.
 *
 * `libipa`'s own Ccm cannot hold this: its Interpolator is keyed on a single
 * colour temperature, and the brightness axis is real -- 1.72 red gain in
 * daylight against 1.43 in a dim room.
 */

#include "ccm.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdlib.h>
#include <string.h>
#include <tuple>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreCcm)

namespace {

constexpr int16_t kOne = EXYNOS_BECORE_CCM_ONE;

constexpr Matrix kIdentity = {
	kOne, 0, 0,
	0, kOne, 0,
	0, 0, kOne,
};

constexpr Matrix kSwapRedBlue = {
	0, 0, kOne,
	0, kOne, 0,
	kOne, 0, 0,
};

/* Nine comma-separated Q11 coefficients, row-major, or nothing. */
bool parseMatrix(const std::string &text, Matrix &matrix)
{
	size_t pos = 0;
	unsigned int i;

	for (i = 0; i < matrix.size(); i++) {
		size_t consumed;

		try {
			matrix[i] = static_cast<int16_t>(
				std::stoi(text.substr(pos), &consumed));
		} catch (...) {
			return false;
		}

		pos += consumed;
		if (i + 1 == matrix.size())
			break;
		if (pos >= text.size() || text[pos] != ',')
			return false;
		pos++;
	}

	return i + 1 == matrix.size();
}

/*
 * The kernel's one constraint, checked here so that a wrong matrix is a line
 * in the log rather than a buffer the driver refuses and a frame that does not
 * arrive.
 */
bool rowsSumToOne(const Matrix &matrix)
{
	for (unsigned int row = 0; row < 3; row++) {
		int sum = 0;

		for (unsigned int col = 0; col < 3; col++)
			sum += matrix[row * 3 + col];

		if (sum != kOne)
			return false;
	}

	return true;
}

/*
 * The bring-up knob, when the environment set one. Unset is not a default: it
 * means the tuning file's table decides.
 */
std::optional<Matrix> selectOverride()
{
	const char *env = getenv("EXYNOS_BECORE_CCM");

	if (!env)
		return {};

	if (!strcmp(env, "identity"))
		return kIdentity;

	if (!strcmp(env, "swap"))
		return kSwapRedBlue;

	Matrix matrix = {};
	if (!parseMatrix(env, matrix)) {
		LOG(ExynosBECoreCcm, Error)
			<< "EXYNOS_BECORE_CCM=" << env
			<< " is not \"identity\", \"swap\" or nine integers;"
			   " using the tuning file";
		return {};
	}

	if (!rowsSumToOne(matrix)) {
		LOG(ExynosBECoreCcm, Error)
			<< "EXYNOS_BECORE_CCM=" << env
			<< " has a row that does not sum to " << kOne
			<< ", which the driver refuses; using the tuning file";
		return {};
	}

	return matrix;
}

/*
 * Nine floats to the block's signed Q11, with each row summing to exactly
 * 2048 -- the driver's one refusal, and what keeps the matrix
 * neutral-preserving.
 *
 * Two coefficients are rounded and the third is whatever closes the row, which
 * is the vendor's own renormalisation. Rounding all three independently misses
 * 2048 often enough that the driver would refuse roughly one buffer in three.
 */
Matrix encodeMatrix(const std::array<float, EXYNOS_BECORE_CCM_COEFFICIENTS> &matrix)
{
	Matrix out = {};

	for (unsigned int row = 0; row < 3; row++) {
		int a = std::lround(matrix[row * 3] * kOne);
		int b = std::lround(matrix[row * 3 + 1] * kOne);

		out[row * 3] = a;
		out[row * 3 + 1] = b;
		out[row * 3 + 2] = kOne - a - b;
	}

	return out;
}

/*
 * Both axes are searched the same way, so the search is written once. It is
 * `ghawb::FindIndexInOverlapRange`: stop on the first entry whose range holds
 * the value, take the next one too if that holds it as well, and clamp to the
 * nearest entry outside either end.
 *
 * The fraction runs from the lower entry towards the higher one, zero at the
 * bottom of the overlap and one at the top, so the matrix is continuous
 * wherever two ranges meet. Getting that direction wrong is not an error
 * anybody would see: it interpolates just as smoothly, backwards.
 */
template<typename T>
std::tuple<const T *, const T *, double> overlap(const std::vector<T> &entries,
						 double value)
{
	const T *end = &entries.back();

	for (const T &entry : entries) {
		if (value > entry.high)
			continue;
		if (value < entry.low)
			break;

		const T *next = &entry + 1;
		if (next <= end && value >= next->low && value <= next->high) {
			double width = entry.high - next->low;
			if (width <= 0.0)
				return { &entry, next, 0.5 };
			return { &entry, next, (value - next->low) / width };
		}

		return { &entry, &entry, 0.0 };
	}

	/*
	 * Below the lowest range, above the highest, or in a gap these tables
	 * do not have. Clamp, which is what the vendor's search does at either
	 * end -- so a warm illuminant in the brightest band, whose only regions
	 * are daylight, gets a daylight matrix rather than falling through to a
	 * dimmer band.
	 */
	if (value < entries.front().low)
		return { &entries.front(), &entries.front(), 0.0 };

	const T *below = &entries.front();
	for (const T &entry : entries)
		if (value >= entry.low)
			below = &entry;

	return { below, below, 0.0 };
}

/* Both axes, checked the same way: sane ranges, sorted by their lower bound. */
template<typename T>
bool rangesAscend(const std::vector<T> &entries, const char *what)
{
	int32_t previous = std::numeric_limits<int32_t>::min();

	for (const T &entry : entries) {
		if (entry.low > entry.high) {
			LOG(ExynosBECoreCcm, Error)
				<< what << " range " << entry.low << ".."
				<< entry.high << " is inverted";
			return false;
		}
		if (entry.low < previous) {
			LOG(ExynosBECoreCcm, Error)
				<< what << " range " << entry.low << ".."
				<< entry.high << " is out of order";
			return false;
		}
		previous = entry.low;
	}

	return !entries.empty();
}

std::optional<std::array<float, EXYNOS_BECORE_CCM_COEFFICIENTS>>
parseCoefficients(const ValueNode &node)
{
	std::array<float, EXYNOS_BECORE_CCM_COEFFICIENTS> matrix;
	unsigned int i = 0;

	if (node.size() != matrix.size()) {
		LOG(ExynosBECoreCcm, Error)
			<< "a colour matrix has " << node.size()
			<< " coefficients, not " << matrix.size();
		return {};
	}

	for (const auto &cell : node.asList()) {
		auto value = cell.get<float>();
		if (!value) {
			LOG(ExynosBECoreCcm, Error)
				<< "a colour matrix coefficient is not a number";
			return {};
		}
		matrix[i++] = *value;
	}

	/*
	 * Neutral-preserving is the hardware's one constraint on this block,
	 * and it has to hold on the floats before the encode can hold it on
	 * the integers. A tenth of a per cent is the vendor's own tolerance --
	 * its EnsureCcmRowSumToOne renormalises anything looser.
	 */
	for (unsigned int row = 0; row < 3; row++) {
		float sum = matrix[row * 3] + matrix[row * 3 + 1] +
			    matrix[row * 3 + 2];

		if (std::abs(sum - 1.0f) > 0.001f) {
			LOG(ExynosBECoreCcm, Error)
				<< "a colour matrix row sums to " << sum
				<< ", not 1";
			return {};
		}
	}

	return matrix;
}

} /* namespace */

namespace algorithms {

Ccm::Ccm()
	: override_(selectOverride())
{
	/* The block lives in the back end's buffer, which a raw stream has none of. */
	backEndOnly_ = true;
}

int Ccm::init(IPAContext &context, const ValueNode &tuningData)
{
	context.ctrlMap[&controls::ColourCorrectionMatrix] =
		ControlInfo(-8.0f, 8.0f, 0.0f);

	context.configuration.lens.aperture =
		tuningData["aperture"].get<double>(0.0);
	context.configuration.lens.baseIso =
		tuningData["base_iso"].get<double>(0.0);

	if (context.configuration.lens.aperture <= 0.0 ||
	    context.configuration.lens.baseIso <= 0.0) {
		LOG(ExynosBECoreCcm, Error)
			<< "Ccm wants a positive aperture and base_iso to index"
			   " its bands by";
		return -EINVAL;
	}

	for (const auto &entry : tuningData["bands"].asList()) {
		const ValueNode &range = entry["bv"];
		if (range.size() != 2) {
			LOG(ExynosBECoreCcm, Error)
				<< "a band's bv is not two numbers";
			return -EINVAL;
		}

		Band band = { range[0].get<int32_t>(0),
			      range[1].get<int32_t>(0), {} };

		for (const auto &child : entry["regions"].asList()) {
			const ValueNode &cct = child["cct"];
			if (cct.size() != 2) {
				LOG(ExynosBECoreCcm, Error)
					<< "a region's cct is not two numbers";
				return -EINVAL;
			}

			auto matrix = parseCoefficients(child["matrix"]);
			if (!matrix)
				return -EINVAL;

			band.regions.push_back({ cct[0].get<int32_t>(0),
						 cct[1].get<int32_t>(0),
						 *matrix });
		}

		if (!rangesAscend(band.regions, "cct"))
			return -EINVAL;

		bands_.push_back(std::move(band));
	}

	if (!rangesAscend(bands_, "bv"))
		return -EINVAL;

	unsigned int regions = 0;
	for (const Band &band : bands_)
		regions += band.regions.size();

	LOG(ExynosBECoreCcm, Info)
		<< "Colour matrices: " << bands_.size()
		<< " brightness bands over " << bands_.front().low << ".."
		<< bands_.back().high << " holding " << regions
		<< " matrices, at f/" << context.configuration.lens.aperture
		<< " and ISO " << context.configuration.lens.baseIso
		<< " at unit gain";

	if (override_)
		LOG(ExynosBECoreCcm, Info)
			<< "Colour matrix Q11 stated [" << (*override_)[0] << " "
			<< (*override_)[1] << " " << (*override_)[2] << "; "
			<< (*override_)[3] << " " << (*override_)[4] << " "
			<< (*override_)[5] << "; " << (*override_)[6] << " "
			<< (*override_)[7] << " " << (*override_)[8] << "]";

	return 0;
}

int Ccm::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	context.activeState.ccm.matrix = override_.value_or(kIdentity);

	return 0;
}

/*
 * The scene's brightness, on the scale the vendor's colour table is indexed by.
 *
 * `ghawb::CalculateBrightnessValue`: an ordinary APEX brightness value with a
 * fourth term. The first three are the textbook `Av + Tv - Sv`, with 0.32 the
 * APEX speed constant; the fourth is the measured frame luma against an 18%
 * grey card, which is what makes this a statement about the *scene* rather
 * than an arithmetic restatement of the exposure. Then `(bv + 32) * 32`, which
 * lifts the photographic range positive and gives it 1/32-stop resolution.
 *
 * **The fourth term is the weakest of the four.** The vendor takes its luma
 * from the white balance grid, which is metered before the gains, and
 * normalises it by a bit depth it is told. This takes it from the exposure
 * grid, which is metered *after* the gains and the shading, and normalises it
 * by a full scale that is itself inferred. Both errors are a scale factor on
 * one term of a sum of logarithms, so both are a constant offset in stops, and
 * the bands are 4 to 6 stops wide with 1.5-stop overlaps. Measured: the value
 * holds to 0.16 stops across a 2x change of exposure target and drifts 0.71
 * when the target pushes the grid towards clipping.
 */
double Ccm::brightnessValue(const IPAContext &context,
			    const IPAFrameContext &frameContext) const
{
	double time = frameContext.agc.exposure *
		      context.configuration.sensor.lineDuration.get<std::ratio<1>>();
	double iso = context.configuration.lens.baseIso *
		     context.camHelper->gain(frameContext.agc.gainCode);
	double aperture = context.configuration.lens.aperture;

	if (time <= 0.0 || iso <= 0.0 || aperture <= 0.0)
		return 0.0;

	double bv = 2 * std::log2(aperture) + std::log2(1.0 / time) -
		    std::log2(0.32 * iso);

	if (context.activeState.agc.luma > 0.0)
		bv += std::log2(context.activeState.agc.luma / 0.18);

	return std::max(0.0, (bv + 32.0) * 32.0);
}

Matrix Ccm::select(double bv, double cct) const
{
	auto [band, upper, weight] = overlap(bands_, bv);
	auto pick = [cct](const Band *from) {
		auto [region, next, t] = overlap(from->regions, cct);
		std::array<float, EXYNOS_BECORE_CCM_COEFFICIENTS> matrix;

		for (unsigned int i = 0; i < matrix.size(); i++)
			matrix[i] = region->matrix[i] +
				    (next->matrix[i] - region->matrix[i]) * t;

		return matrix;
	};

	auto matrix = pick(band);
	if (upper != band) {
		auto above = pick(upper);
		for (unsigned int i = 0; i < matrix.size(); i++)
			matrix[i] += (above[i] - matrix[i]) * weight;
	}

	LOG(ExynosBECoreCcm, Debug)
		<< "bv " << bv << " cct " << cct << " K: bv " << band->low
		<< ".." << band->high;

	return encodeMatrix(matrix);
}

void Ccm::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, ExynosBECoreParams *params)
{
	if (override_)
		context.activeState.ccm.matrix = *override_;
	else
		context.activeState.ccm.matrix =
			select(brightnessValue(context, frameContext),
			       frameContext.awb.colourTemperature);

	frameContext.ccm.matrix = context.activeState.ccm.matrix;

	auto ccm = params->backEnd->block<BECoreBlocks::Ccm>();
	ccm.setEnabled(true);

	for (unsigned int i = 0; i < frameContext.ccm.matrix.size(); i++)
		ccm->matrix[i] = frameContext.ccm.matrix[i];
	for (unsigned int i = 0; i < EXYNOS_BECORE_CCM_OFFSETS; i++)
		ccm->offsets[i] = 0;
}

void Ccm::collectMetadata([[maybe_unused]] IPAContext &context,
			  const IPAFrameContext &frameContext,
			  ControlList &metadata)
{
	float matrix[EXYNOS_BECORE_CCM_COEFFICIENTS];

	for (unsigned int i = 0; i < frameContext.ccm.matrix.size(); i++)
		matrix[i] = frameContext.ccm.matrix[i] / float(kOne);

	metadata.set(controls::ColourCorrectionMatrix, matrix);
}

REGISTER_IPA_ALGORITHM(Ccm, "Ccm")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
