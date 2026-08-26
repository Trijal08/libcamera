/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro front end metering thresholds
 */

#pragma once

#include "algorithm.h"

namespace libcamera {

namespace ipa::exynos_becore {

namespace algorithms {

class Metering : public Algorithm
{
public:
	Metering() = default;
	~Metering() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     ExynosBECoreParams *params) override;

private:
	exynos_ispfe_params_metering thresholds_ = {};
	int32_t sent_ = 0;
	bool haveSent_ = false;
};

} /* namespace algorithms */

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
