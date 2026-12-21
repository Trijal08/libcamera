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
 * All of BE-core's block types are listed even though the IPA fills only some
 * of them today. The table is what a new algorithm needs to exist before it
 * can be written, and a name here costs nothing.
 */

#pragma once

#include <stdint.h>

#include <linux/media/samsung/exynos-becore-config.h>
#include <linux/media/samsung/exynos-ispfe-config.h>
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
	LtmToneAdjust,
	LtmGrid,
	Crop,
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
BECORE_DEFINE_BLOCK_TYPE(LtmToneAdjust,	ltm_tone_adjust, BLOCK_LTM_TONE_ADJUST);
BECORE_DEFINE_BLOCK_TYPE(LtmGrid,	ltm_grid,	BLOCK_LTM_GRID);
BECORE_DEFINE_BLOCK_TYPE(Crop,		crop,		BLOCK_CROP);

struct param_traits {
	using id_type = BECoreBlocks;

	template<id_type Id>
	using id_to_details = block_type<Id>;
};

} /* namespace details */

class BECoreParams : public V4L2Params<details::param_traits>
{
public:
	BECoreParams(std::span<uint8_t> data)
		: V4L2Params(data, V4L2_ISP_PARAMS_VERSION_V1)
	{
	}
};

/*
 * The front end has a parameters node of its own, with its own block numbering
 * -- two nodes on one media device, and the block type is only unique within a
 * buffer. Four block types: the white balance gains, which are applied before
 * the front end meters, so they are both what balances the picture and what
 * the statistics are measured through; the metering thresholds; the lens
 * shading grid, which is the only stage in the graph that corrects shading and
 * is upstream of those same statistics; and the linear-RGB scaler's resampling
 * filter, which is the one thing about the thumbnail the driver cannot state
 * for itself.
 */
enum class ISPFEBlocks : uint16_t {
	WhiteBalance,
	Metering,
	LensShading,
	RgbScaler,
};

namespace details {

template<ISPFEBlocks B>
struct ispfe_block_type {
};

template<>
struct ispfe_block_type<ISPFEBlocks::WhiteBalance> {
	using type = struct exynos_ispfe_params_white_balance;
	static constexpr exynos_ispfe_params_block_type blockType =
		exynos_ispfe_params_block_type::EXYNOS_ISPFE_PARAM_BLOCK_WHITE_BALANCE;
};

template<>
struct ispfe_block_type<ISPFEBlocks::Metering> {
	using type = struct exynos_ispfe_params_metering;
	static constexpr exynos_ispfe_params_block_type blockType =
		exynos_ispfe_params_block_type::EXYNOS_ISPFE_PARAM_BLOCK_METERING;
};

template<>
struct ispfe_block_type<ISPFEBlocks::LensShading> {
	using type = struct exynos_ispfe_params_lens_shading;
	static constexpr exynos_ispfe_params_block_type blockType =
		exynos_ispfe_params_block_type::EXYNOS_ISPFE_PARAM_BLOCK_LENS_SHADING;
};

template<>
struct ispfe_block_type<ISPFEBlocks::RgbScaler> {
	using type = struct exynos_ispfe_params_rgb_scaler;
	static constexpr exynos_ispfe_params_block_type blockType =
		exynos_ispfe_params_block_type::EXYNOS_ISPFE_PARAM_BLOCK_RGB_SCALER;
};

struct ispfe_param_traits {
	using id_type = ISPFEBlocks;

	template<id_type Id>
	using id_to_details = ispfe_block_type<Id>;
};

} /* namespace details */

class ISPFEParams : public V4L2Params<details::ispfe_param_traits>
{
public:
	ISPFEParams(std::span<uint8_t> data)
		: V4L2Params(data, V4L2_ISP_PARAMS_VERSION_V1)
	{
	}
};

/*
 * What an algorithm's prepare() is handed.
 *
 * Two parameters nodes on one media device, and a block type is only unique
 * within a buffer, so this is a pair rather than one buffer. Most algorithms
 * reach for exactly one end of it; the exposure loop reaches for neither,
 * because it drives the sensor over V4L2 controls instead.
 *
 * A raw stream has a front end and no back end at all, so `backEnd` is null
 * there and an algorithm that needs it declares `backEndOnly_`.
 */
struct ExynosBECoreParams {
	BECoreParams *backEnd;
	ISPFEParams *frontEnd;
};

} /* namespace ipa::exynos_becore */

} /* namespace libcamera */
