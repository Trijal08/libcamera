/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Samsung GDC lens distortion correction
 */

#include "libcamera/internal/converter/converter_exynos_gdc.h"

#include <algorithm>
#include <cmath>
#include <span>

#include <linux/exynos-gdc.h>

#include <libcamera/base/log.h>

#include <libcamera/controls.h>
#include <libcamera/formats.h>
#include <libcamera/stream.h>

#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/v4l2_videodevice.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(Converter)

/**
 * \class libcamera::ConverterExynosGDC
 * \brief Lens distortion correction on the Samsung GDC
 *
 * The GDC of Samsung camera back ends warps a frame through a grid of 65 x 65
 * vertices, the corners of 64 x 64 equal cells over the frame, each moved by
 * a displacement that says where in the input the output pixel under it is
 * taken from. This class drives it as a memory-to-memory converter and builds
 * that grid from a lens's distortion model, for the part of the sensor's array
 * a frame covers.
 */

namespace {

constexpr unsigned int kCells = 64;
constexpr unsigned int kVertices = kCells + 1;

} /* namespace */

ConverterExynosGDC::ConverterExynosGDC(std::shared_ptr<MediaDevice> media)
	: converter_(std::move(media))
{
	converter_.inputBufferReady.connect(&inputBufferReady,
					    &Signal<FrameBuffer *>::emit);
	converter_.outputBufferReady.connect(&outputBufferReady,
					     &Signal<FrameBuffer *>::emit);
}

/**
 * \brief Find the GDC
 * \param[in] enumerator The device enumerator
 * \return The converter, or null if there is no usable GDC
 */
std::unique_ptr<ConverterExynosGDC>
ConverterExynosGDC::create(DeviceEnumerator *enumerator)
{
	DeviceMatch dm("exynos-becore");
	dm.add("exynos-gdc-source");
	dm.add("exynos-gdc-sink");

	std::shared_ptr<MediaDevice> media = enumerator->search(dm);
	if (!media)
		return {};

	std::unique_ptr<ConverterExynosGDC> gdc{ new ConverterExynosGDC(media) };
	if (!gdc->converter_.isValid()) {
		LOG(Converter, Warning)
			<< "Found the GDC at " << media->deviceNode()
			<< " but cannot use it";
		return {};
	}

	return gdc;
}

/**
 * \brief Tell whether the GDC can correct frames of a format and size
 * \param[in] format The pixel format
 * \param[in] size The frame size
 * \return True if it can
 */
bool ConverterExynosGDC::supports(const PixelFormat &format, const Size &size) const
{
	ConverterExynosGDC *self = const_cast<ConverterExynosGDC *>(this);
	const std::vector<PixelFormat> formats = self->converter_.formats(format);
	if (std::find(formats.begin(), formats.end(), format) == formats.end())
		return false;

	return self->converter_.sizes(size).contains(size);
}

/**
 * \brief Configure the GDC
 * \param[in] inputCfg The frames to correct
 * \param[in] outputCfg The stream the corrected frames go to
 *
 * The GDC keeps format and size: the output is the input, warped.
 *
 * \return 0 on success or a negative error code otherwise
 */
int ConverterExynosGDC::configure(const StreamConfiguration &inputCfg,
				  const StreamConfiguration &outputCfg)
{
	int ret = converter_.configure(inputCfg, { outputCfg });
	if (ret)
		return ret;

	stream_ = outputCfg.stream();
	size_ = outputCfg.size;
	warp_.reset();

	return 0;
}

/**
 * \brief Start the GDC
 * \return 0 on success or a negative error code otherwise
 */
int ConverterExynosGDC::start()
{
	return converter_.start();
}

/**
 * \brief Stop the GDC, returning every buffer it holds
 */
void ConverterExynosGDC::stop()
{
	converter_.stop();
	warp_.reset();
}

/**
 * \brief Correct a frame
 * \param[in] input The frame
 * \param[in] output The buffer the corrected frame goes to
 * \return 0 on success or a negative error code otherwise
 */
int ConverterExynosGDC::queueBuffers(FrameBuffer *input, FrameBuffer *output)
{
	return converter_.queueBuffers(input, { { stream_, output } });
}

/**
 * \brief Set the correction for the frames that follow
 * \param[in] lens The lens the frames were taken through
 * \param[in] crop The part of the lens's array the frames cover
 * \param[in] transform How the frames are flipped against the array
 *
 * The grid is only rebuilt and handed to the device when something changed.
 *
 * \return 0 on success or a negative error code otherwise
 */
int ConverterExynosGDC::setWarp(const Lens &lens, const Rectangle &crop,
				const Transform &transform)
{
	const Warp warp{ lens, crop, transform };
	if (warp_ == warp)
		return 0;

	std::vector<uint32_t> map = displacementMap(lens, crop, transform);

	ControlList ctrls;
	ctrls.set(V4L2_CID_EXYNOS_GDC_DISPLACEMENT_MAP,
		  std::span<const int32_t>(reinterpret_cast<const int32_t *>(map.data()),
				      map.size()));

	int ret = converter_.applyControls(stream_, ctrls);
	if (ret)
		return ret;

	warp_ = warp;
	return 0;
}

/*
 * The output is the ideal image the lens would have made without distortion,
 * at its own focal length and over the same crop. For each vertex, find the
 * point of the array it shows, distort it as the lens does, and take the
 * displacement from the vertex to where that lands in the frame.
 *
 * The model is in the array as it is read. A flip mirrors the centre, and
 * turns the sign of the tangential coefficient along the flipped axis.
 */
std::vector<uint32_t>
ConverterExynosGDC::displacementMap(const Lens &lens, const Rectangle &crop,
				    const Transform &transform) const
{
	const bool hflip = !!(transform & Transform::HFlip);
	const bool vflip = !!(transform & Transform::VFlip);

	const double f = lens.focalLength;
	const double cx = hflip ? lens.array.width - lens.centre[0] : lens.centre[0];
	const double cy = vflip ? lens.array.height - lens.centre[1] : lens.centre[1];
	const auto &[k1, k2, p1v, p2v, k3] = lens.coefficients;
	const double p1 = vflip ? -p1v : p1v;
	const double p2 = hflip ? -p2v : p2v;

	const double scaleX = static_cast<double>(crop.width) / size_.width;
	const double scaleY = static_cast<double>(crop.height) / size_.height;

	auto q4 = [](double pixels) {
		long v = std::lround(pixels * 16);
		return static_cast<uint16_t>(std::clamp<long>(v, INT16_MIN, INT16_MAX));
	};

	std::vector<uint32_t> map(kVertices * kVertices);

	for (unsigned int r = 0; r < kVertices; r++) {
		for (unsigned int c = 0; c < kVertices; c++) {
			const double u = static_cast<double>(c) * size_.width / kCells;
			const double v = static_cast<double>(r) * size_.height / kCells;

			const double x = (crop.x + u * scaleX - cx) / f;
			const double y = (crop.y + v * scaleY - cy) / f;
			const double r2 = x * x + y * y;
			const double radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3));

			const double xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
			const double yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;

			const double su = (cx + f * xd - crop.x) / scaleX;
			const double sv = (cy + f * yd - crop.y) / scaleY;

			map[r * kVertices + c] = static_cast<uint32_t>(q4(sv - v)) << 16 |
						 q4(su - u);
		}
	}

	return map;
}

/**
 * \var ConverterExynosGDC::inputBufferReady
 * \brief A signal emitted when the GDC is done reading a frame
 */

/**
 * \var ConverterExynosGDC::outputBufferReady
 * \brief A signal emitted when a corrected frame is complete
 */

} /* namespace libcamera */
