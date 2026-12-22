/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Samsung GDC lens distortion correction
 */

#pragma once

#include <array>
#include <memory>
#include <optional>
#include <stdint.h>
#include <vector>

#include <libcamera/base/signal.h>

#include <libcamera/geometry.h>
#include <libcamera/transform.h>

#include "libcamera/internal/converter/converter_v4l2_m2m.h"

namespace libcamera {

class DeviceEnumerator;
class FrameBuffer;
class PixelFormat;
class Stream;
struct StreamConfiguration;

class ConverterExynosGDC
{
public:
	/*
	 * A lens as the distortion model sees it, in pixels of its sensor's
	 * full array: the focal length, the centre of distortion, and the
	 * OpenCV coefficients k1, k2, p1, p2 and k3 about it.
	 */
	struct Lens {
		double focalLength;
		double centre[2];
		std::array<double, 5> coefficients;
		Size array;

		bool operator==(const Lens &other) const = default;
	};

	static std::unique_ptr<ConverterExynosGDC> create(DeviceEnumerator *enumerator);

	bool supports(const PixelFormat &format, const Size &size) const;

	int configure(const StreamConfiguration &inputCfg,
		      const StreamConfiguration &outputCfg);
	int start();
	void stop();

	int queueBuffers(FrameBuffer *input, FrameBuffer *output);
	int setWarp(const Lens &lens, const Rectangle &crop,
		    const Transform &transform);

	Signal<FrameBuffer *> inputBufferReady;
	Signal<FrameBuffer *> outputBufferReady;

private:
	ConverterExynosGDC(std::shared_ptr<MediaDevice> media);

	std::vector<uint32_t> displacementMap(const Lens &lens,
					      const Rectangle &crop,
					      const Transform &transform) const;

	V4L2M2MConverter converter_;
	const Stream *stream_ = nullptr;
	Size size_;

	struct Warp {
		Lens lens;
		Rectangle crop;
		Transform transform;

		bool operator==(const Warp &other) const = default;
	};
	std::optional<Warp> warp_;
};

} /* namespace libcamera */
