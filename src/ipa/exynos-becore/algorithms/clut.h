/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core colour lookup table
 */

#pragma once

#include <array>
#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

using ChromaLattice = std::array<uint16_t, EXYNOS_BECORE_CLUT_NODES>;

/*
 * One cell of the vendor's table: the lattice in force over one range of
 * colour temperature, inside one range of scene brightness.
 *
 * The two ranges leave *gaps* rather than overlapping, which is the opposite
 * convention to the colour matrix table's, and the gap is where the blend
 * happens rather than the overlap.
 */
struct ClutRegion {
	double low;
	double high;
	ChromaLattice lutU;
	ChromaLattice lutV;
};

struct ClutBand {
	double low;
	double high;
	std::vector<ClutRegion> regions;
};

namespace algorithms {

class Clut : public Algorithm
{
public:
	Clut();
	~Clut() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     ExynosBECoreParams *params) override;

private:
	std::vector<ClutBand> bands_;
	bool enabled_ = true;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
