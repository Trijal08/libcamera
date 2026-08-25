/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core ISP parameters
 *
 * The driver's parameters buffer is the generic V4L2 ISP one, so all this
 * carries is the table that maps a block to its type number and its struct.
 * V4L2Params does the rest -- the buffer header, the version, the per-block
 * headers and their sizes.
 *
 * All eight of BE-core's block types are listed even though the IPA fills one
 * of them today. The table is what a new algorithm needs to exist before it
 * can be written, and a name here costs nothing.
 */

#pragma once

#include <stdint.h>

#include <linux/media/samsung/exynos-becore-config.h>
#include <linux/videodev2.h>

#include <libipa/v4l2_params.h>

namespace libcamera {

namespace ipa::exynos_becore {

enum class BECoreBlocks : uint16_t {
	Ccm,
	LtmCurve,
	Clut,
	Gamma,
	Sharpen,
	Yuvnr,
	ByrDns,
	Dmsc,
};

namespace details {

template<BECoreBlocks B>
struct block_type {
};

#define BECORE_DEFINE_BLOCK_TYPE(id, cfgType, blkType)			\
template<>								\
struct block_type<BECoreBlocks::id> {					\
	using type = struct exynos_becore_params_##cfgType;		\
	static constexpr exynos_becore_params_block_type blockType =	\
		exynos_becore_params_block_type::EXYNOS_BECORE_PARAM_##blkType; \
}

BECORE_DEFINE_BLOCK_TYPE(Ccm,		ccm,		BLOCK_CCM);
BECORE_DEFINE_BLOCK_TYPE(LtmCurve,	ltm_curve,	BLOCK_LTM_CURVE);
BECORE_DEFINE_BLOCK_TYPE(Clut,		clut,		BLOCK_CLUT);
BECORE_DEFINE_BLOCK_TYPE(Gamma,		gamma,		BLOCK_GAMMA);
BECORE_DEFINE_BLOCK_TYPE(Sharpen,	sharpen,	BLOCK_SHARPEN);
BECORE_DEFINE_BLOCK_TYPE(Yuvnr,		yuvnr,		BLOCK_YUVNR);
BECORE_DEFINE_BLOCK_TYPE(ByrDns,	byr_dns,	BLOCK_BYR_DNS);
BECORE_DEFINE_BLOCK_TYPE(Dmsc,		dmsc,		BLOCK_DMSC);

struct param_traits {
	using id_type = BECoreBlocks;

	template<id_type Id>
	using id_to_details = block_type<Id>;
};

} /* namespace details */

class BECoreParams : public V4L2Params<details::param_traits>
{
public:
	BECoreParams(Span<uint8_t> data)
		: V4L2Params(data, V4L2_ISP_PARAMS_VERSION_V1)
	{
	}
};

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
