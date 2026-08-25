/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Pipeline handler for the Google zumapro camera pipeline: the Exynos ISPFE
 * receiver and the BE-core RGBP/YUVP/MCSC back end.
 *
 * The graph is fixed. ISPFE registers the media device and every link in it is
 * ENABLED and IMMUTABLE, so there is no path to choose:
 *
 *   imx712 -> "exynos-ispfe csis1" -> "exynos-ispfe capture"     (raw Bayer)
 *                                  -> "exynos-becore input"      (the back end)
 *
 * The other three nodes -- the front end's statistics, the back end's
 * processed capture and its parameters -- carry no links at all and are found
 * by name. That is deliberate in the driver: the back end takes its frames
 * across an in-kernel producer interface rather than over a media link, so the
 * only thing a link could describe here is the Bayer stream, and it does.
 *
 * This handler drives the *processed* path: the back end's MCSC output, which
 * is the picture the hardware produced rather than one a GPU debayered. The
 * raw node is left alone; libcamera's `simple` handler already drives it with
 * the software ISP, and the two can run at the same time.
 *
 * Named after the ISP rather than the receiver, which is what mali-c55 does
 * with its own RZ/G2L CRU.
 */

#include <algorithm>
#include <map>
#include <memory>
#include <vector>

#include <linux/media-bus-format.h>
#include <linux/videodev2.h>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/camera.h>
#include <libcamera/control_ids.h>
#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>
#include <libcamera/geometry.h>
#include <libcamera/request.h>
#include <libcamera/stream.h>

#include "libcamera/internal/camera.h"
#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(ExynosBECore)

namespace {

/* The entity names the driver registers, which are the handler's contract. */
constexpr const char *kReceiverName = "exynos-ispfe csis1";
constexpr const char *kRawName = "exynos-ispfe capture";
constexpr const char *kStatsName = "exynos-ispfe statistics";
constexpr const char *kInputName = "exynos-becore input";
constexpr const char *kOutputName = "exynos-becore MCSC NV21 capture";
constexpr const char *kParamsName = "exynos-becore parameters";

} /* namespace */

class ExynosBECoreCameraData : public Camera::Private
{
public:
	ExynosBECoreCameraData(PipelineHandler *pipe,
			       std::shared_ptr<MediaDevice> media)
		: Camera::Private(pipe), media_(std::move(media))
	{
	}

	int init(MediaEntity *sensorEntity);
	void imageBufferReady(FrameBuffer *buffer);

	/*
	 * The one size the back end produces. The processed node reports its
	 * scaled raster and ignores what S_FMT asks for -- the raster is a
	 * debugfs write in the driver today -- so the supported size is
	 * whatever the node says at match time rather than a range.
	 */
	Size outputSize() const { return outputSize_; }

	std::shared_ptr<MediaDevice> media_;
	std::unique_ptr<CameraSensor> sensor_;
	std::unique_ptr<V4L2Subdevice> receiver_;
	std::unique_ptr<V4L2Subdevice> input_;
	std::unique_ptr<V4L2VideoDevice> output_;
	Stream stream_;

private:
	Size outputSize_;
};

class ExynosBECoreCameraConfiguration : public CameraConfiguration
{
public:
	ExynosBECoreCameraConfiguration(ExynosBECoreCameraData *data)
		: CameraConfiguration(), data_(data)
	{
	}

	Status validate() override;

private:
	ExynosBECoreCameraData *data_;
};

class PipelineHandlerExynosBECore : public PipelineHandler
{
public:
	PipelineHandlerExynosBECore(CameraManager *manager)
		: PipelineHandler(manager)
	{
	}

	std::unique_ptr<CameraConfiguration>
	generateConfiguration(Camera *camera, Span<const StreamRole> roles) override;
	int configure(Camera *camera, CameraConfiguration *config) override;

	int exportFrameBuffers(Camera *camera, Stream *stream,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers) override;

	int start(Camera *camera, const ControlList *controls) override;
	void stopDevice(Camera *camera) override;

	int queueRequestDevice(Camera *camera, Request *request) override;

	bool match(DeviceEnumerator *enumerator) override;

private:
	ExynosBECoreCameraData *cameraData(Camera *camera)
	{
		return static_cast<ExynosBECoreCameraData *>(camera->_d());
	}
};

/* -----------------------------------------------------------------------------
 * Camera data
 */

int ExynosBECoreCameraData::init(MediaEntity *sensorEntity)
{
	sensor_ = CameraSensorFactoryBase::create(sensorEntity);
	if (!sensor_)
		return -ENODEV;

	receiver_ = V4L2Subdevice::fromEntityName(media_.get(), kReceiverName);
	if (!receiver_ || receiver_->open())
		return -ENODEV;

	input_ = V4L2Subdevice::fromEntityName(media_.get(), kInputName);
	if (!input_ || input_->open())
		return -ENODEV;

	output_ = V4L2VideoDevice::fromEntityName(media_.get(), kOutputName);
	if (!output_ || output_->open())
		return -ENODEV;

	output_->bufferReady.connect(this, &ExynosBECoreCameraData::imageBufferReady);

	/*
	 * Take the output size from the node itself. A driver that grew a
	 * settable one would report a range here instead, and this is the one
	 * place that would have to notice.
	 */
	V4L2DeviceFormat format;
	int ret = output_->getFormat(&format);
	if (ret)
		return ret;

	if (format.fourcc != V4L2PixelFormat(V4L2_PIX_FMT_NV21)) {
		LOG(ExynosBECore, Error)
			<< "The processed node reports " << format.fourcc
			<< ", not NV21";
		return -EINVAL;
	}

	outputSize_ = format.size;
	properties_ = sensor_->properties();

	LOG(ExynosBECore, Info)
		<< "Back end produces " << outputSize_ << " NV21 from "
		<< sensor_->model();

	return 0;
}

void ExynosBECoreCameraData::imageBufferReady(FrameBuffer *buffer)
{
	PipelineHandler *pipe = Camera::Private::pipe();
	Request *request = buffer->request();

	/* A cancelled buffer takes the whole request with it. */
	if (buffer->metadata().status == FrameMetadata::FrameCancelled) {
		for (const auto &[stream, b] : request->buffers()) {
			b->_d()->cancel();
			pipe->completeBuffer(request, b);
		}

		pipe->completeRequest(request);
		return;
	}

	request->_d()->metadata().set(controls::SensorTimestamp,
				buffer->metadata().timestamp);

	pipe->completeBuffer(request, buffer);
	pipe->completeRequest(request);
}

/* -----------------------------------------------------------------------------
 * Configuration
 */

CameraConfiguration::Status ExynosBECoreCameraConfiguration::validate()
{
	Status status = Valid;

	if (config_.empty())
		return Invalid;

	if (orientation != Orientation::Rotate0) {
		orientation = Orientation::Rotate0;
		status = Adjusted;
	}

	if (config_.size() > 1) {
		config_.resize(1);
		status = Adjusted;
	}

	StreamConfiguration &cfg = config_[0];

	if (cfg.pixelFormat != formats::NV21) {
		cfg.pixelFormat = formats::NV21;
		status = Adjusted;
	}

	/*
	 * One size, and it is the hardware's. Adjusting rather than refusing is
	 * what lets an application ask for what it wants and be told what it
	 * gets, which is the whole point of validate().
	 */
	if (cfg.size != data_->outputSize()) {
		cfg.size = data_->outputSize();
		status = Adjusted;
	}

	if (cfg.bufferCount < 4) {
		cfg.bufferCount = 4;
		status = Adjusted;
	}

	V4L2DeviceFormat format;
	format.fourcc = data_->output_->toV4L2PixelFormat(cfg.pixelFormat);
	format.size = cfg.size;

	if (data_->output_->tryFormat(&format))
		return Invalid;

	cfg.stride = format.planes[0].bpl;
	cfg.frameSize = format.planes[0].size;
	cfg.setStream(&data_->stream_);

	return status;
}

std::unique_ptr<CameraConfiguration>
PipelineHandlerExynosBECore::generateConfiguration(Camera *camera,
						   Span<const StreamRole> roles)
{
	ExynosBECoreCameraData *data = cameraData(camera);
	std::unique_ptr<CameraConfiguration> config =
		std::make_unique<ExynosBECoreCameraConfiguration>(data);

	if (roles.empty())
		return config;

	if (roles.size() > 1) {
		LOG(ExynosBECore, Error)
			<< "Only one stream is supported";
		return nullptr;
	}

	/*
	 * Raw is the front end's node and libcamera's `simple` handler already
	 * drives it. Say so rather than silently handing back a processed
	 * stream under a raw role.
	 */
	if (roles[0] == StreamRole::Raw) {
		LOG(ExynosBECore, Error)
			<< "The raw role belongs to the front end's own node";
		return nullptr;
	}

	std::map<PixelFormat, std::vector<SizeRange>> formats{
		{ formats::NV21, { SizeRange{ data->outputSize() } } },
	};

	StreamConfiguration cfg(StreamFormats{ formats });
	cfg.pixelFormat = formats::NV21;
	cfg.size = data->outputSize();
	cfg.bufferCount = 4;

	config->addConfiguration(cfg);
	config->validate();

	return config;
}

int PipelineHandlerExynosBECore::configure(Camera *camera,
					   CameraConfiguration *config)
{
	ExynosBECoreCameraData *data = cameraData(camera);
	StreamConfiguration &cfg = config->at(0);
	int ret;

	/*
	 * The sensor has one mode and the front end has one program for it, so
	 * this states the chain rather than choosing it. Each hop is still set
	 * explicitly: link validation compares the two ends of every immutable
	 * link at STREAMON, and a subdev left at a stale format fails there
	 * with nothing saying which one it was.
	 */
	V4L2SubdeviceFormat sensorFormat = {};
	sensorFormat.code = MEDIA_BUS_FMT_SRGGB10_1X10;
	sensorFormat.size = data->sensor_->resolution();

	ret = data->sensor_->setFormat(&sensorFormat);
	if (ret)
		return ret;

	ret = data->receiver_->setFormat(0, &sensorFormat);
	if (ret)
		return ret;

	ret = data->receiver_->setFormat(1, &sensorFormat);
	if (ret)
		return ret;

	/*
	 * The back end's sink pad reports what the producer sends and refuses
	 * to be told otherwise -- its set_fmt is its get_fmt -- so this is a
	 * read that checks the two agree rather than a write.
	 */
	V4L2SubdeviceFormat inputFormat = sensorFormat;
	ret = data->input_->setFormat(0, &inputFormat);
	if (ret)
		return ret;

	if (inputFormat.size != sensorFormat.size ||
	    inputFormat.code != sensorFormat.code) {
		LOG(ExynosBECore, Error)
			<< "The back end sees " << inputFormat
			<< " where the front end sends " << sensorFormat;
		return -EINVAL;
	}

	V4L2DeviceFormat outputFormat;
	outputFormat.fourcc = data->output_->toV4L2PixelFormat(cfg.pixelFormat);
	outputFormat.size = cfg.size;

	ret = data->output_->setFormat(&outputFormat);
	if (ret)
		return ret;

	if (outputFormat.size != cfg.size ||
	    outputFormat.fourcc != data->output_->toV4L2PixelFormat(cfg.pixelFormat)) {
		LOG(ExynosBECore, Error)
			<< "The processed node took " << outputFormat
			<< " where " << cfg.toString() << " was configured";
		return -EINVAL;
	}

	cfg.setStream(&data->stream_);

	return 0;
}

/* -----------------------------------------------------------------------------
 * Buffers and streaming
 */

int PipelineHandlerExynosBECore::exportFrameBuffers(Camera *camera,
						    [[maybe_unused]] Stream *stream,
						    std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	ExynosBECoreCameraData *data = cameraData(camera);
	unsigned int count = data->stream_.configuration().bufferCount;

	return data->output_->exportBuffers(count, buffers);
}

int PipelineHandlerExynosBECore::start(Camera *camera,
				       [[maybe_unused]] const ControlList *controls)
{
	ExynosBECoreCameraData *data = cameraData(camera);
	unsigned int count = data->stream_.configuration().bufferCount;

	int ret = data->output_->importBuffers(count);
	if (ret)
		return ret;

	ret = data->output_->streamOn();
	if (ret) {
		data->output_->releaseBuffers();
		return ret;
	}

	return 0;
}

void PipelineHandlerExynosBECore::stopDevice(Camera *camera)
{
	ExynosBECoreCameraData *data = cameraData(camera);

	data->output_->streamOff();
	data->output_->releaseBuffers();
}

int PipelineHandlerExynosBECore::queueRequestDevice(Camera *camera,
						    Request *request)
{
	ExynosBECoreCameraData *data = cameraData(camera);
	FrameBuffer *buffer = request->findBuffer(&data->stream_);

	if (!buffer) {
		LOG(ExynosBECore, Error)
			<< "Request has no buffer for the processed stream";
		return -ENOENT;
	}

	return data->output_->queueBuffer(buffer);
}

/* -----------------------------------------------------------------------------
 * Match
 */

bool PipelineHandlerExynosBECore::match(DeviceEnumerator *enumerator)
{
	DeviceMatch dm("exynos-ispfe");

	dm.add(kReceiverName);
	dm.add(kRawName);
	dm.add(kStatsName);
	dm.add(kInputName);
	dm.add(kOutputName);
	dm.add(kParamsName);

	std::shared_ptr<MediaDevice> media = acquireMediaDevice(enumerator, dm);
	if (!media)
		return false;

	std::vector<MediaEntity *> sensors =
		media->locateEntities(MEDIA_ENT_F_CAM_SENSOR);
	if (sensors.empty()) {
		LOG(ExynosBECore, Error) << "No sensor in the graph";
		return false;
	}

	/*
	 * One sensor: the front end has one CSI receiver instance per media
	 * device and this SoC's other two cameras have no driver yet. A second
	 * one would want a Camera each, which is a loop over this and a back
	 * end that can be told which producer to take -- neither exists.
	 */
	std::unique_ptr<ExynosBECoreCameraData> data =
		std::make_unique<ExynosBECoreCameraData>(this, media);

	if (data->init(sensors[0]))
		return false;

	std::set<Stream *> streams{ &data->stream_ };
	const std::string id = data->sensor_->id();
	std::shared_ptr<Camera> camera =
		Camera::create(std::move(data), id, streams);
	registerCamera(std::move(camera));

	return true;
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerExynosBECore, "exynos-becore")

} /* namespace libcamera */
