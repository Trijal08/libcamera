/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core control algorithm interface
 */

#pragma once

#include <libcamera/controls.h>

#include <libipa/algorithm.h>

#include "module.h"

namespace libcamera {

namespace ipa::exynos_becore {

class Algorithm : public libcamera::ipa::Algorithm<Module>
{
public:
	/*
	 * What this algorithm decided for a frame, as controls the application
	 * can read back.
	 *
	 * `libipa`'s convention is to emit metadata from `process()`, and this
	 * is the other half rather than a replacement for it. `process()` does
	 * have a frame here -- a statistics buffer's sequence is the frame it
	 * was metered from and the handler resolves which request that became
	 * -- so a *measurement* is reported from there.
	 *
	 * What cannot be is everything decided in `prepare()`: those values
	 * apply to a frame that has not been captured yet, and the frame whose
	 * statistics come back next is an older one. Reporting them from
	 * `process()` would attribute this frame's decision to that frame. So
	 * they are collected here, straight after `prepare()`, on the frame
	 * they are about to be applied to.
	 *
	 * A frame whose statistics never arrive keeps this half and loses the
	 * other, which is the right way round.
	 */
	virtual void collectMetadata([[maybe_unused]] IPAContext &context,
				     [[maybe_unused]] const IPAFrameContext &frameContext,
				     [[maybe_unused]] ControlList &metadata)
	{
	}

	/* A raw stream has no back-end parameters buffer for a block to go in. */
	bool backEndOnly_ = false;
};

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
