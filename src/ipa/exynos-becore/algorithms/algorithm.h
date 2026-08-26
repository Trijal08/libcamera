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
	 * `libipa`'s convention is to emit metadata from `process()`, and that
	 * is wrong for this graph: the statistics buffers are **not paired with
	 * requests here**. The front end's stats node counts its own buffers,
	 * the frame each was metered from is named only inside the payload, and
	 * nothing carries that number back to a request -- an open item on the
	 * kernel side. So `process()` has no frame to attribute anything to.
	 *
	 * Everything worth reporting is decided in `prepare()` instead, where
	 * the frame *is* known, because it is what this IPA is about to apply
	 * to that frame. This runs straight after it.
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
