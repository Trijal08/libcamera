/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core IPA module
 */

#pragma once

#include <linux/media/samsung/exynos-ispfe-config.h>

#include <libcamera/ipa/exynos-becore_ipa_interface.h>

#include <libipa/module.h>

#include "ipa_context.h"
#include "params.h"

namespace libcamera {

namespace ipa::exynos_becore {

/*
 * The statistics type is the front end's buffer rather than the back end's,
 * because the back end produces none: every measurement in this graph is made
 * before LMP hands the picture over.
 */
using Module = ipa::Module<IPAContext, IPAFrameContext, IPAConfigInfo,
			   ExynosBECoreParams, exynos_ispfe_stats_buffer>;

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
