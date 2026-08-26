/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro front end lens shading correction
 *
 * The only stage in the graph that corrects shading, and it sits upstream of
 * both metering grids, so changing it moves them.
 *
 * What ships is the *golden* module's factory calibration, which is measurably
 * not what the vendor stack programs for this unit -- the tuning file says so
 * where it is written down. `libipa`'s LscTable and LscPolynomial are the wrong
 * shape for it: this is a measured four-channel table on the block's own 33x25
 * lattice, not a polynomial and not a table libipa would resample.
 *
 * Sent once per streaming session rather than per frame. The block asks for
 * that in as many words -- it is a calibration of one unit at one readout, it
 * does not move with the scene -- and at 6,600 bytes it is by far the largest
 * thing a parameters buffer here carries.
 */

#include "lsc.h"

#include <string.h>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::exynos_becore {

LOG_DEFINE_CATEGORY(ExynosBECoreLsc)

namespace algorithms {

/*
 * A gain below unity is a channel being turned *down*, which no shading
 * correction wants and which the driver refuses, so it is caught here for the
 * same reason the tone curve's checks are.
 */
int Lsc::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	const ValueNode &node = tuningData["gains"];
	ShadingGrid grid;
	unsigned int row = 0;

	if (node.size() != EXYNOS_ISPFE_LSC_ROWS) {
		LOG(ExynosBECoreLsc, Error)
			<< "Lsc.gains has " << node.size() << " rows, not "
			<< EXYNOS_ISPFE_LSC_ROWS;
		return -EINVAL;
	}

	for (const auto &line : node.asList()) {
		unsigned int i = 0;

		if (line.size() != kShadingRowValues) {
			LOG(ExynosBECoreLsc, Error)
				<< "Lsc.gains row " << row << " has "
				<< line.size() << " values, not "
				<< kShadingRowValues;
			return -EINVAL;
		}

		for (const auto &cell : line.asList()) {
			auto value = cell.get<uint16_t>();

			if (!value || *value < EXYNOS_ISPFE_LSC_GAIN_ONE) {
				LOG(ExynosBECoreLsc, Error)
					<< "Lsc.gains[" << row << "][" << i
					<< "] is not a gain of at least "
					<< EXYNOS_ISPFE_LSC_GAIN_ONE;
				return -EINVAL;
			}

			grid[row * kShadingRowValues + i++] = *value;
		}

		row++;
	}

	grid_ = grid;

	LOG(ExynosBECoreLsc, Info)
		<< "Shading grid Q12: centre "
		<< grid[(EXYNOS_ISPFE_LSC_ROWS / 2) * kShadingRowValues +
			(EXYNOS_ISPFE_LSC_COLUMNS / 2) * EXYNOS_ISPFE_WB_GAINS]
		<< ", red corner " << grid[0];

	return 0;
}

int Lsc::configure([[maybe_unused]] IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	/*
	 * A new stream gets the grid again. The driver's copy survives a
	 * session, but nothing here should depend on that -- and re-sending one
	 * buffer at the start of a capture costs nothing.
	 */
	sent_ = false;

	return 0;
}

void Lsc::prepare([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  [[maybe_unused]] IPAFrameContext &frameContext,
		  ExynosBECoreParams *params)
{
	if (!grid_ || sent_)
		return;

	auto lsc = params->frontEnd->block<ISPFEBlocks::LensShading>();
	lsc.setEnabled(true);

	memcpy(&lsc->gains[0][0][0], grid_->data(),
	       grid_->size() * sizeof((*grid_)[0]));
	sent_ = true;
}

REGISTER_IPA_ALGORITHM(Lsc, "Lsc")

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
