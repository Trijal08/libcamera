/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core colour lookup table
 *
 * A 17 x 17 x 17 lattice indexed by the RGB the block derives from the
 * incoming YUV, holding the (U, V) it emits. It is the phone's saturation and
 * hue shaping over the neutral matrix in front of it, and by some way the
 * largest thing the vendor ships for this camera.
 *
 * **The samples are the chroma output rather than an offset to it**, so there
 * is no identity lattice: an all-neutral one outputs grey. What leaves the
 * picture alone is sending no block at all, which is the driver's default and
 * what this graph did until now.
 *
 * The table is two-dimensional like the colour matrices' -- scene brightness
 * by colour temperature -- and read the same way, with one difference that
 * matters: its ranges leave gaps where that table's overlap, and a value in a
 * gap blends the cells either side of it.
 */

#include "clut.h"

#include <algorithm>
#include <cmath>
#include <stdlib.h>
#include <tuple>

#include <libcamera/base/log.h>

#include "brightness.h"

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreClut)

namespace {

/*
 * Where a value falls in an ordered list of ranges, and how far between two of
 * them, so that the lattice is continuous everywhere.
 *
 * This is the same shape as the colour matrix table's search and deliberately
 * not the same function. That one is `ghawb::FindIndexInOverlapRange`, whose
 * tables overlap and which clamps in a gap it never meets; this is Lyric's own
 * tuning-tree walk over tables that are all gap. Sharing one implementation
 * would assert the two are the same code, which nothing here has shown.
 *
 * The fraction runs from the lower entry towards the higher one, so zero
 * returns the entry itself and the two ends clamp.
 */
template<typename T>
std::tuple<const T *, const T *, double> between(const std::vector<T> &entries,
						 double value)
{
	const T &first = entries.front();
	const T &last = entries.back();

	if (value <= first.low)
		return { &first, &first, 0.0 };
	if (value >= last.high)
		return { &last, &last, 0.0 };

	for (size_t i = 0; i < entries.size(); i++) {
		const T &entry = entries[i];

		if (value <= entry.high) {
			/* Inside this one, and possibly the next one too. */
			if (i + 1 < entries.size() &&
			    value >= entries[i + 1].low) {
				double width = entry.high - entries[i + 1].low;
				if (width <= 0.0)
					return { &entry, &entries[i + 1], 0.5 };
				return { &entry, &entries[i + 1],
					 (value - entries[i + 1].low) / width };
			}
			return { &entry, &entry, 0.0 };
		}

		/* Past this one and short of the next: in the gap between. */
		if (i + 1 < entries.size() && value < entries[i + 1].low) {
			double width = entries[i + 1].low - entry.high;
			if (width <= 0.0)
				return { &entry, &entries[i + 1], 0.5 };
			return { &entry, &entries[i + 1],
				 (value - entry.high) / width };
		}
	}

	return { &last, &last, 0.0 };
}

/*
 * One lattice, written as a list per red plane rather than as 4,913 samples in
 * a row. **`libcamera`'s YAML parser refuses any list longer than 1,000**, and
 * the tuning file's shape is that limit's doing rather than a preference --
 * the split is on the slowest axis, so a plane is one red value and the flat
 * order the block wants falls out of concatenating them.
 */
bool readLattice(const ValueNode &node, ChromaLattice &lattice,
		 const char *what)
{
	constexpr unsigned int kPlane = EXYNOS_BECORE_CLUT_AXIS_NODES *
					EXYNOS_BECORE_CLUT_AXIS_NODES;

	if (node.size() != EXYNOS_BECORE_CLUT_AXIS_NODES) {
		LOG(ExynosBECoreClut, Error)
			<< what << " has " << node.size() << " planes, expected "
			<< EXYNOS_BECORE_CLUT_AXIS_NODES;
		return false;
	}

	unsigned int i = 0;
	for (const auto &plane : node.asList()) {
		if (plane.size() != kPlane) {
			LOG(ExynosBECoreClut, Error)
				<< what << " plane " << (i / kPlane) << " has "
				<< plane.size() << " samples, expected " << kPlane;
			return false;
		}

		for (const auto &sample : plane.asList()) {
			auto value = sample.get<uint16_t>();
			if (!value || *value > EXYNOS_BECORE_CLUT_MAX) {
				LOG(ExynosBECoreClut, Error)
					<< what << " node " << i << " is not a"
					   " sample of 0.."
					<< EXYNOS_BECORE_CLUT_MAX;
				return false;
			}
			lattice[i++] = *value;
		}
	}

	/*
	 * Black and white have no hue. The driver refuses a lattice whose grey
	 * axis is not neutral, and the reason it can is that a lattice which
	 * fails this is what a stream written one sample out of step looks
	 * like -- so it is worth failing on here, where the tuning file can be
	 * named, rather than on a buffer the driver rejects every frame.
	 */
	for (unsigned int corner : { 0u, EXYNOS_BECORE_CLUT_NODES - 1u }) {
		if (lattice[corner] != EXYNOS_BECORE_CLUT_NEUTRAL) {
			LOG(ExynosBECoreClut, Error)
				<< what << " node " << corner << " is "
				<< lattice[corner] << ", not neutral";
			return false;
		}
	}

	return true;
}

} /* namespace */

namespace algorithms {

Clut::Clut()
{
	/* The block lives in the back end's buffer, which a raw stream has none of. */
	backEndOnly_ = true;

	/*
	 * A bring-up knob, and the only way to see what this block is worth:
	 * sending no block is not the same as sending a neutral one, so there
	 * is no lattice that turns it off. What turns it off is silence.
	 */
	enabled_ = !getenv("EXYNOS_BECORE_CLUT_OFF");
}

int Clut::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	for (const auto &entry : tuningData["bands"].asList()) {
		const ValueNode &range = entry["bv"];
		if (range.size() != 2) {
			LOG(ExynosBECoreClut, Error)
				<< "a band's bv is not two numbers";
			return -EINVAL;
		}

		ClutBand band = { range[0].get<double>(0.0),
				  range[1].get<double>(0.0), {} };

		for (const auto &child : entry["regions"].asList()) {
			const ValueNode &cct = child["cct"];
			if (cct.size() != 2) {
				LOG(ExynosBECoreClut, Error)
					<< "a region's cct is not two numbers";
				return -EINVAL;
			}

			ClutRegion region = { cct[0].get<double>(0.0),
					      cct[1].get<double>(0.0), {}, {} };

			if (!readLattice(child["lut_u"], region.lutU, "lut_u") ||
			    !readLattice(child["lut_v"], region.lutV, "lut_v"))
				return -EINVAL;

			if (region.low >= region.high) {
				LOG(ExynosBECoreClut, Error)
					<< "cct [" << region.low << ", "
					<< region.high << "] is not a range";
				return -EINVAL;
			}
			band.regions.push_back(std::move(region));
		}

		if (band.regions.empty() || band.low >= band.high) {
			LOG(ExynosBECoreClut, Error)
				<< "a band is empty or is not a range";
			return -EINVAL;
		}
		bands_.push_back(std::move(band));
	}

	if (bands_.empty()) {
		LOG(ExynosBECoreClut, Error) << "Clut has no bands to walk";
		return -EINVAL;
	}

	unsigned int cells = 0;
	for (const ClutBand &band : bands_)
		cells += band.regions.size();

	LOG(ExynosBECoreClut, Info)
		<< "Colour lattice: " << bands_.size() << " brightness bands over "
		<< bands_.front().low << ".." << bands_.back().high
		<< " stops holding " << cells << " cells of "
		<< EXYNOS_BECORE_CLUT_NODES << " nodes";

	return 0;
}

void Clut::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		   IPAFrameContext &frameContext, ExynosBECoreParams *params)
{
	if (bands_.empty() || !enabled_)
		return;

	double bv = brightnessValue(context, frameContext);
	double cct = frameContext.awb.colourTemperature;

	/*
	 * The four cells this frame sits between, and the two weights, found
	 * once: the walk is over three bands of two regions, so doing it inside
	 * the node loop would repeat it 19,652 times for the same answer.
	 */
	auto [band, aboveBand, bandWeight] = between(bands_, bv);
	auto [region, nextRegion, regionWeight] = between(band->regions, cct);
	auto [above, nextAbove, aboveWeight] = between(aboveBand->regions, cct);

	auto pick = [](const ChromaLattice &a, const ChromaLattice &b,
		       unsigned int node, double t) {
		return a[node] + (b[node] - a[node]) * t;
	};

	auto clut = params->backEnd->block<BECoreBlocks::Clut>();
	clut.setEnabled(true);

	/*
	 * Interpolating the *samples* rather than the floats they were encoded
	 * from costs at most one count of 1024 -- measured, by
	 * `tools/camera-becore-clut.py --check` against captured vendor
	 * lattices -- and it keeps the encode stated in one place, in the tool
	 * that carried the table across, instead of restating it here.
	 */
	for (unsigned int node = 0; node < EXYNOS_BECORE_CLUT_NODES; node++) {
		double u = pick(region->lutU, nextRegion->lutU, node, regionWeight);
		double v = pick(region->lutV, nextRegion->lutV, node, regionWeight);

		if (aboveBand != band) {
			u += (pick(above->lutU, nextAbove->lutU, node, aboveWeight)
			      - u) * bandWeight;
			v += (pick(above->lutV, nextAbove->lutV, node, aboveWeight)
			      - v) * bandWeight;
		}

		clut->lut_u[node] = std::clamp<int>(std::lround(u), 0,
						    EXYNOS_BECORE_CLUT_MAX);
		clut->lut_v[node] = std::clamp<int>(std::lround(v), 0,
						    EXYNOS_BECORE_CLUT_MAX);
	}

	LOG(ExynosBECoreClut, Debug)
		<< "bv " << bv << " cct " << cct << " K: band " << band->low
		<< ".." << band->high << " at " << bandWeight << ", cct region "
		<< region->low << ".." << region->high << " at " << regionWeight;
}

REGISTER_IPA_ALGORITHM(Clut, "Clut")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
