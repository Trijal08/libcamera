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
 *   imx712 -> "exynos-ispfe csis"  -> "exynos-ispfe capture"     (raw Bayer)
 *                                  -> "exynos-becore input"      (the back end)
 *
 * The other three nodes -- the front end's statistics, the back end's
 * processed capture and its parameters -- carry no links at all and are found
 * by name. That is deliberate in the driver: the back end takes its frames
 * across an in-kernel producer interface rather than over a media link, so the
 * only thing a link could describe here is the Bayer stream, and it does.
 *
 * It offers both of the graph's outputs, and they are **alternatives rather
 * than siblings**: the raw Bayer the receiver writes, or the picture the back
 * end produced from it. The driver arbitrates a single owner and refuses the
 * second STREAMON with -EBUSY, because the receiver runs one captured PDMA
 * program per session and the two paths are two different programs. So a
 * configuration asks for one or the other, and asking for both is refused
 * here with a reason rather than at STREAMON with an errno.
 *
 * There is a Camera per sensor, and they are alternatives for the same reason
 * and refused the same way: one receiver, one owner, one program. A second
 * camera is refused at configure() and start() while the first runs, because
 * configuring it would take the first capture's sensor link away -- see
 * otherCameraRunning().
 *
 * Named after the ISP rather than the receiver, which is what mali-c55 does
 * with its own RZ/G2L CRU.
 */

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <deque>
#include <iterator>
#include <map>
#include <optional>
#include <memory>
#include <unordered_map>
#include <vector>

#include <linux/media-bus-format.h>
#include <linux/media.h>
#include <linux/videodev2.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/ipa/exynos-becore_ipa_interface.h>
#include <libcamera/ipa/exynos-becore_ipa_proxy.h>

#include <libcamera/camera.h>
#include <libcamera/control_ids.h>
#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>
#include <libcamera/geometry.h>
#include <libcamera/property_ids.h>
#include <libcamera/request.h>
#include <libcamera/stream.h>

#include "libcamera/internal/camera.h"
#include "libcamera/internal/camera_manager.h"
#include "libcamera/internal/camera_lens.h"
#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/converter/converter_exynos_gdc.h"
#include "libcamera/internal/delayed_controls.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/global_configuration.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"
#include "libcamera/internal/value_node.h"
#include "libcamera/internal/yaml_parser.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(ExynosBECore)

namespace {

/*
 * How many requests the core may have in flight with this handler, and
 * therefore how many parameters buffers each of the two metadata nodes needs:
 * queueRequestDevice() takes one of each and holds it until the driver
 * completes them, so the two numbers are the same number and are written once.
 *
 * PipelineHandler's default is 32, which this used to take while allocating a
 * stream's bufferCount -- four -- parameters buffers. That mismatch is
 * invisible in a steady preview, where the application's own buffer recycling
 * keeps the requests in flight down to the buffer count, and it is fatal the
 * moment anything holds a frame back: the fifth request in flight is refused
 * -ENOBUFS, its image buffer never returns to circulation, and the stream
 * starves with the last frame still on screen. Every handler with a per-request
 * resource sets this -- mali-c55, rkisp1 and simple all do.
 */
static constexpr unsigned int kMaxQueuedRequests = 8;
static constexpr unsigned int kSpareParamsBuffers = 2;

/*
 * How fast the GDC warps, in pixels a second: a 1920x1440 frame takes 3.7 ms
 * at the clock the back end holds for a stream of 30 frames a second, and it
 * is taken here with room to spare.
 */
static constexpr double kWarpPixelRate = 600e6;

/* What a camera runs at until an application says: 30 frames a second */
static constexpr utils::Duration kDefaultFrameDuration = 1.0s / 30;

/* A mode counts as fast enough for a duration it misses by this little */
static constexpr double kFrameDurationMargin = 1.02;

/* How far outside a lens's view a crop may be before the lens is left: 1/32 */
static constexpr int kLensMargin = 32;

/* The largest picture the back end makes in one go: wider ones it makes in halves */
constexpr Size kWholePictureSize{ 4160, 3120 };
/* The processed path's default raster; see generateConfiguration(). */
constexpr Size kDefaultOutputSize{ 4000, 3000 };
/* The largest default for a viewfinder or a recording; see generateConfiguration(). */
constexpr Size kViewfinderMaxSize{ 1920, 1440 };

/* The entity names the driver registers, which are the handler's contract. */
constexpr const char *kReceiverName = "exynos-ispfe csis";
constexpr const char *kRawName = "exynos-ispfe capture";
constexpr const char *kStatsName = "exynos-ispfe statistics";
constexpr const char *kInputName = "exynos-becore input";
constexpr const char *kOutputName = "exynos-becore MCSC NV21 capture";
constexpr const char *kParamsName = "exynos-becore parameters";
constexpr const char *kFrontParamsName = "exynos-ispfe parameters";

/*
 * The four 10-bit Bayer mosaics the front end can deliver, each as the triple
 * that has to agree: what V4L2 calls it on the raw node, what the subdev chain
 * calls it, and what libcamera offers an application. The driver's own
 * ispfe_formats[] is the same set.
 */
struct BayerFormat {
	V4L2PixelFormat fourcc;
	unsigned int code;
	PixelFormat pixelFormat;
};

const BayerFormat kBayerFormats[] = {
	{ V4L2PixelFormat(V4L2_PIX_FMT_SRGGB10), MEDIA_BUS_FMT_SRGGB10_1X10, formats::SRGGB10 },
	{ V4L2PixelFormat(V4L2_PIX_FMT_SBGGR10), MEDIA_BUS_FMT_SBGGR10_1X10, formats::SBGGR10 },
	{ V4L2PixelFormat(V4L2_PIX_FMT_SGRBG10), MEDIA_BUS_FMT_SGRBG10_1X10, formats::SGRBG10 },
	{ V4L2PixelFormat(V4L2_PIX_FMT_SGBRG10), MEDIA_BUS_FMT_SGBRG10_1X10, formats::SGBRG10 },
};

const BayerFormat *bayerFormat(unsigned int code)
{
	for (const BayerFormat &fmt : kBayerFormats) {
		if (fmt.code == code)
			return &fmt;
	}

	return nullptr;
}

/*
 * The half of a tuning file's name that says which camera, for a phone whose
 * sensors do not all have distinct models. Null when the sensor publishes no
 * location, which is what a device tree without an `orientation` property
 * gives.
 */
const char *locationName(const ControlList &props)
{
	const auto &location = props.get(properties::Location);
	if (!location)
		return nullptr;

	switch (*location) {
	case properties::LocationFront:
		return "front";
	case properties::LocationBack:
		return "back";
	case properties::LocationExternal:
		return "external";
	default:
		return nullptr;
	}
}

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
	int loadIPA();
	int allocateParamsBuffers(unsigned int count);
	void freeParamsBuffers();
	int allocateStatsBuffers(unsigned int count);
	void freeStatsBuffers();
	void imageBufferReady(FrameBuffer *buffer);
	void warpInputReady(FrameBuffer *buffer);
	void warpOutputReady(FrameBuffer *buffer);
	void warpBufferReleased(FrameBuffer *buffer);
	void paramsBufferReady(FrameBuffer *buffer);
	void frontParamsBufferReady(FrameBuffer *buffer)
	{
		availableFrontParams_.push_back(buffer);
	}
	void releaseFrame(Request *request);
	void metadataReady(unsigned int frame, const ControlList &metadata,
			   bool complete);
	void paramsComputed(unsigned int frame, unsigned int bytesused,
			    unsigned int frontEndBytesused);
	void statsBufferReady(FrameBuffer *buffer);
	void setSensorControls(const ControlList &controls,
			       const ControlList &lensControls);

	/*
	 * The one size the back end produces. The processed node reports its
	 * scaled raster and ignores what S_FMT asks for -- the raster is a
	 * debugfs write in the driver today -- so the supported size is
	 * whatever the node says at match time rather than a range.
	 */
	Size outputSize() const { return outputSize_; }

	Size rawSize() const { return rawSize_; }
	Size sensorSize() const { return mode_->size; }

	/* One of the sensor's modes, and the shortest frame it can take in it */
	struct SensorMode {
		Size size;
		utils::Duration minFrameDuration;
	};
	int probeModes();
	const SensorMode *modeFor(const Size &size) const;
	Size largestMode() const;
	Size largestStream() const;
	/* The bounds of the processed streams its own sensor fills */
	Size lensStream() const { return kWholePictureSize.expandedTo(largestMode()); }
	/* Whether its sensor has a mode for the owner's stream */
	bool fillsStream() const
	{
		return owner_->streamSize_.width <= lensStream().width;
	}
	/* The back end crops only pictures it makes in one go */
	bool canZoom() const { return mode_->size.width <= kWholePictureSize.width; }
	utils::Duration minFrameDuration() const;
	utils::Duration minFrameDuration(const Size &size) const;
	/* The shortest frame of the stream configured */
	utils::Duration frameDuration() const
	{
		return std::max(owner_->minDuration_, mode_->minFrameDuration);
	}
	int setSensorFormat(V4L2SubdeviceFormat *format,
			    Transform transform = Transform::Identity);
	void setFrameLimits(const ControlList &controls);

	std::vector<SensorMode> modes_;
	const SensorMode *defaultMode_ = nullptr;
	const SensorMode *mode_ = nullptr;
	/* The duration it was last configured for */
	utils::Duration configuredFor_ = 0s;
	/* How long a frame may take, as the owner was last asked */
	utils::Duration minDuration_ = kDefaultFrameDuration;
	utils::Duration maxDuration_ = kDefaultFrameDuration;
	/* The size of the stream the owner is configured for */
	Size streamSize_;

	/*
	 * Which of the receiver's pads this camera arrives on and which one it
	 * leaves by. Discovered rather than assumed: the receiver carries a
	 * sink pad per camera, so the source's index depends on how many the
	 * device tree describes.
	 */
	unsigned int sinkPad_ = 0;
	unsigned int sourcePad_ = 0;
	MediaLink *sinkLink_ = nullptr;
	MediaEntity *receiverEntity_ = nullptr;

	/* Make this camera the one the receiver is listening to. */
	int selectCamera();

	/*
	 * The mosaic this camera's sensor delivers, discovered at match: the
	 * media-bus code for the subdev chain and the pixel format for the
	 * stream, which are two names for one fact.
	 */
	PixelFormat rawFormat() const { return rawFormat_; }
	unsigned int sensorCode() const { return sensorCode_; }

	/* The node a configured stream runs on, and the stream it fills. */
	V4L2VideoDevice *activeDevice()
	{
		return rawActive_ ? raw_.get() : output_.get();
	}
	Stream *activeStream()
	{
		return rawActive_ ? &owner_->rawStream_ : &owner_->stream_;
	}

	std::shared_ptr<MediaDevice> media_;
	std::unique_ptr<CameraSensor> sensor_;
	std::unique_ptr<V4L2Subdevice> receiver_;
	std::unique_ptr<V4L2Subdevice> input_;
	std::unique_ptr<V4L2VideoDevice> output_;
	std::unique_ptr<V4L2VideoDevice> raw_;
	std::unique_ptr<V4L2VideoDevice> params_;
	std::unique_ptr<V4L2VideoDevice> frontParams_;
	std::unique_ptr<V4L2VideoDevice> stats_;
	std::unique_ptr<DelayedControls> delayedCtrls_;

	/* What the IPA's algorithms take, merged into the camera's own list. */
	ControlInfoMap ipaControls_;
	void updateControls();

	Stream stream_;
	Stream rawStream_;
	bool rawActive_ = false;

	std::unique_ptr<ipa::exynos_becore::IPAProxyExynosBECore> ipa_;
	std::vector<std::unique_ptr<FrameBuffer>> paramsBuffers_;
	std::vector<FrameBuffer *> availableParams_;
	std::vector<std::unique_ptr<FrameBuffer>> frontParamsBuffers_;
	std::vector<FrameBuffer *> availableFrontParams_;
	std::vector<std::unique_ptr<FrameBuffer>> statsBuffers_;
	static constexpr unsigned int frontParamsCookieBase = 32;
	static constexpr unsigned int statsCookieBase = 64;

	/*
	 * One entry per request in flight, keyed by the frame number the IPA is
	 * told, because that number is all it hands back.
	 */
	struct FrameInfo {
		Request *request;
		FrameBuffer *params;
		FrameBuffer *frontParams;
		FrameBuffer *image;
		/*
		 * Where the back end writes it while the GDC corrects this lens,
		 * the part of the array it covers, and when it was taken
		 */
		FrameBuffer *warpInput = nullptr;
		Rectangle crop = {};
		uint64_t timestamp = 0;
		/* Its picture is back from the driver. */
		bool imageDone = false;
		/* Its statistics went to the IPA and an answer is coming. */
		bool statsIssued = false;
		/* That answer arrived, so its metadata is complete. */
		bool statsDone = false;
	};
	std::map<unsigned int, FrameInfo> frames_;
	unsigned int frame_ = 0;

	/*
	 * Which request a statistics buffer belongs to.
	 *
	 * Both nodes number a frame the same way, but libcamera does not hand
	 * that number over: V4L2VideoDevice subtracts the first sequence it
	 * sees on each node, and the two anchor differently -- the statistics
	 * node's first buffers carry no frame and anchor it at zero, while the
	 * processed node's first buffer is the third frame of the stream.  So
	 * the two are a fixed distance apart and neither is the request.
	 *
	 * The distance is measured rather than assumed, from the one thing the
	 * two buffers share exactly: the frame's end timestamp, which both now
	 * carry from the front end.  Every processed buffer re-measures it, so
	 * a dropped frame costs one frame of attribution rather than corrupting
	 * it from there on.
	 */
	std::map<uint64_t, unsigned int> statsFrameByTimestamp_;
	std::map<uint64_t, unsigned int> imageFrameByTimestamp_;
	std::optional<int> statsFrameOffset_;
	static constexpr unsigned int kStatsTimestampsTracked = 8;

	void completeFrame(std::map<unsigned int, FrameInfo>::iterator it);
	void imageArrived(std::map<unsigned int, FrameInfo>::iterator it,
			  uint64_t timestamp);
	void queueImage(FrameInfo &info);
	void cancelFrame(Request *request);

	/*
	 * The lens's distortion, as k1, k2, p1, p2 and k3 about centre_, and
	 * the GDC that corrects it. While it does, the back end writes into
	 * warpBuffers_ and the GDC into the application's buffers.
	 */
	std::optional<std::array<double, 5>> distortion_;
	ConverterExynosGDC *gdc_ = nullptr;
	bool warping_ = false;
	std::vector<std::unique_ptr<FrameBuffer>> warpBuffers_;
	std::vector<FrameBuffer *> availableWarp_;
	ConverterExynosGDC::Lens warpLens() const
	{
		return { focalLength_, { centre_[0], centre_[1] }, *distortion_,
			 sensor_->resolution() };
	}

	/*
	 * A camera can be read through several sensors that look the same way,
	 * as a phone's ultrawide, wide and telephoto do: ScalerCrop is then in
	 * the widest one's pixel array, and each request is read through the
	 * narrowest sensor whose view covers it. The widest owns the others
	 * and is the camera; lenses_ lists all of them, widest first, and is
	 * empty for a camera that is one sensor.
	 */
	std::vector<ExynosBECoreCameraData *> lenses_;
	std::vector<std::unique_ptr<ExynosBECoreCameraData>> ownedLenses_;
	/* The lens whose view is the camera's default, its "1x": the widest unless named */
	ExynosBECoreCameraData *primary_ = this;
	ExynosBECoreCameraData *owner_ = this;
	ExynosBECoreCameraData *active_ = this;
	/* The same, for generateConfiguration(), which runs in the application's thread */
	std::atomic<const ExynosBECoreCameraData *> shown_ = this;
	void setActive(ExynosBECoreCameraData *lens) { shown_ = active_ = lens; }

	/*
	 * Its focal length, where its line of sight meets its pixel array, and
	 * how bright it records a scene against the widest at one exposure
	 */
	double focalLength_ = 0.0;
	double centre_[2] = {};
	double sensitivity_ = 1.0;

	/* The flips it is read with, and where that puts its array in the owner's */
	Transform transform_ = Transform::Identity;
	Rectangle field_;
	bool usable_ = true;

	void placeLenses();
	void keepControls(const ControlList &controls);
	Rectangle alignCrop(const Rectangle &crop) const;
	std::vector<ExynosBECoreCameraData *> lensesInUse() const;
	ExynosBECoreCameraData *lensFor(const Rectangle &crop) const;
	Rectangle toSensor(const Rectangle &crop) const
	{
		return crop.transformedBetween(field_, Rectangle(sensor_->resolution()));
	}
	Rectangle toCamera(const Rectangle &crop) const
	{
		return crop.transformedBetween(Rectangle(sensor_->resolution()), field_);
	}

	/*
	 * What the owner was last asked to show, the lens it is switching to,
	 * and the requests held until it has
	 */
	Rectangle zoom_;
	ExynosBECoreCameraData *switchTo_ = nullptr;
	std::deque<Request *> waiting_;

	/*
	 * Every control the application has set and not changed since, for a
	 * lens taking over: an application sets a mode once, and the lens it
	 * set it on is not the one that needs it now. controlsStale_ marks a
	 * lens configured since it was last sent them.
	 */
	ControlList appControls_{ controls::controls };
	bool controlsStale_ = false;

	/*
	 * The scene as the owner last measured it -- the exposure it took, in
	 * microseconds at unity gain, and its colour temperature -- and the
	 * lens that measured it
	 */
	double sceneExposure_ = 0.0;
	int32_t sceneTemperature_ = 0;
	const ExynosBECoreCameraData *sceneLens_ = nullptr;

private:
	Size outputSize_;
	Size rawSize_;
	PixelFormat rawFormat_;
	unsigned int sensorCode_ = 0;
};

class ExynosBECoreCameraConfiguration : public CameraConfiguration
{
public:
	ExynosBECoreCameraConfiguration(ExynosBECoreCameraData *data)
		: CameraConfiguration(), data_(data)
	{
	}

	Status validate() override;

	/* What the sensor can actually deliver of a requested orientation. */
	Transform combinedTransform_ = Transform::Identity;

	/* Which of the two paths validate() settled on. */
	bool raw() const { return raw_; }

private:
	ExynosBECoreCameraData *data_;
	bool raw_ = false;
};

class PipelineHandlerExynosBECore : public PipelineHandler
{
public:
	PipelineHandlerExynosBECore(CameraManager *manager)
		: PipelineHandler(manager, kMaxQueuedRequests)
	{
	}

	std::unique_ptr<CameraConfiguration>
	generateConfiguration(Camera *camera, std::span<const StreamRole> roles) override;
	int configure(Camera *camera, CameraConfiguration *config) override;

	int exportFrameBuffers(Camera *camera, Stream *stream,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers) override;

	int start(Camera *camera, const ControlList *controls) override;
	void stopDevice(Camera *camera) override;

	int queueRequestDevice(Camera *camera, Request *request) override;

	bool match(DeviceEnumerator *enumerator) override;

	void switchLens(ExynosBECoreCameraData *camera);

private:
	ExynosBECoreCameraData *cameraData(Camera *camera)
	{
		return static_cast<ExynosBECoreCameraData *>(camera->_d());
	}

	bool otherCameraRunning(Camera *camera) const;

	int configureLens(ExynosBECoreCameraData *lens,
			  const StreamConfiguration &cfg);
	int openActuators(ExynosBECoreCameraData *owner);
	void closeActuators(ExynosBECoreCameraData *owner);
	int startLens(ExynosBECoreCameraData *lens);
	void stopLens(ExynosBECoreCameraData *lens);
	void stopWarp(ExynosBECoreCameraData *lens);
	int queueFrame(ExynosBECoreCameraData *lens, Request *request);
	void processWaiting(ExynosBECoreCameraData *camera);
	void groupLenses(std::vector<std::unique_ptr<ExynosBECoreCameraData>> &cameras);

	Camera *activeCamera_ = nullptr;

	/* The GDC, and the lens it is correcting */
	std::unique_ptr<ConverterExynosGDC> gdc_;
	ExynosBECoreCameraData *warpLens_ = nullptr;
};

/* -----------------------------------------------------------------------------
 * Camera data
 */

int ExynosBECoreCameraData::init(MediaEntity *sensorEntity)
{
	sensor_ = CameraSensorFactoryBase::create(sensorEntity);
	if (!sensor_)
		return -ENODEV;

	field_ = Rectangle(sensor_->resolution());
	zoom_ = field_;

	receiver_ = V4L2Subdevice::fromEntityName(media_.get(), kReceiverName);
	if (!receiver_ || receiver_->open())
		return -ENODEV;

	receiverEntity_ = media_->getEntityByName(kReceiverName);
	if (!receiverEntity_)
		return -ENODEV;

	/*
	 * The receiver has a sink pad per camera and one source pad after
	 * them, so neither index is a constant. This camera's sink is the one
	 * a link reaches from its own sensor.
	 */
	bool haveSink = false, haveSource = false;
	for (MediaPad *pad : receiverEntity_->pads()) {
		if (pad->flags() & MEDIA_PAD_FL_SOURCE) {
			sourcePad_ = pad->index();
			haveSource = true;
			continue;
		}

		for (MediaLink *link : pad->links()) {
			if (link->source()->entity() != sensorEntity)
				continue;

			sinkPad_ = pad->index();
			sinkLink_ = link;
			haveSink = true;
		}
	}

	if (!haveSink || !haveSource) {
		LOG(ExynosBECore, Error)
			<< "No pad pair on " << kReceiverName << " for "
			<< sensorEntity->name();
		return -ENODEV;
	}

	input_ = V4L2Subdevice::fromEntityName(media_.get(), kInputName);
	if (!input_ || input_->open())
		return -ENODEV;

	output_ = V4L2VideoDevice::fromEntityName(media_.get(), kOutputName);
	if (!output_ || output_->open())
		return -ENODEV;

	output_->bufferReady.connect(this, &ExynosBECoreCameraData::imageBufferReady);

	raw_ = V4L2VideoDevice::fromEntityName(media_.get(), kRawName);
	if (!raw_ || raw_->open())
		return -ENODEV;

	raw_->bufferReady.connect(this, &ExynosBECoreCameraData::imageBufferReady);

	params_ = V4L2VideoDevice::fromEntityName(media_.get(), kParamsName);
	if (!params_ || params_->open())
		return -ENODEV;

	params_->bufferReady.connect(this, &ExynosBECoreCameraData::paramsBufferReady);

	frontParams_ = V4L2VideoDevice::fromEntityName(media_.get(),
						       kFrontParamsName);
	if (!frontParams_ || frontParams_->open())
		return -ENODEV;

	frontParams_->bufferReady.connect(this,
					  &ExynosBECoreCameraData::frontParamsBufferReady);

	stats_ = V4L2VideoDevice::fromEntityName(media_.get(), kStatsName);
	if (!stats_ || stats_->open())
		return -ENODEV;

	stats_->bufferReady.connect(this, &ExynosBECoreCameraData::statsBufferReady);

	/*
	 * The measured control delays: two frames for exposure, both gains and
	 * vertical blanking. Analogue gain is two rather than the one libcamera
	 * ordinarily assumes, which is the whole reason they were measured --
	 * a handler that took the default would attribute the wrong gain to a
	 * frame on every step of an AGC.
	 */
	std::unordered_map<uint32_t, DelayedControls::ControlParams> delays = {
		{ V4L2_CID_ANALOGUE_GAIN, { 2, false } },
		{ V4L2_CID_EXPOSURE, { 2, false } },
		/* First, because the exposure is bounded by it */
		{ V4L2_CID_VBLANK, { 2, true } },
	};
	delayedCtrls_ = std::make_unique<DelayedControls>(sensor_->device(),
							  delays);
	receiver_->frameStart.connect(delayedCtrls_.get(),
				      &DelayedControls::applyControls);

	/*
	 * Take both sizes from the nodes themselves. A driver that grew a
	 * settable output raster would report a range on the processed one, and
	 * this is the place that would have to notice.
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

	ret = raw_->getFormat(&format);
	if (ret)
		return ret;

	/*
	 * Which mosaic the receiver delivers is the sensor's, not a constant:
	 * this phone's front camera reads out with both flip bits set, which
	 * turns the same part's RGGB into BGGR. So take it from the sensor, and
	 * keep the pair -- the media-bus code for the subdev chain, the pixel
	 * format for the stream -- rather than recomputing either. Not from the
	 * raw node: every camera shares it, so it holds whatever order the last
	 * camera to stream left there.
	 */
	const auto *bayer = decltype(bayerFormat(0)){};
	for (unsigned int code : sensor_->mbusCodes()) {
		bayer = bayerFormat(code);
		if (bayer)
			break;
	}
	if (!bayer) {
		LOG(ExynosBECore, Error)
			<< sensor_->model() << " offers no 10-bit Bayer mosaic";
		return -EINVAL;
	}

	rawFormat_ = bayer->pixelFormat;
	sensorCode_ = bayer->code;
	rawSize_ = format.size;
	properties_ = sensor_->properties();

	LOG(ExynosBECore, Info)
		<< "Back end produces " << outputSize_ << " NV21, receiver "
		<< rawSize_ << " " << rawFormat_ << ", from " << sensor_->model();

	return 0;
}

/*
 * One camera feeds the receiver at a time, and the driver refuses a second
 * enabled sink link rather than switching silently -- so the one in the way
 * has to be dropped first, and only then is ours taken up.
 *
 * A single-camera graph has nothing to choose and its link is immutable, which
 * the kernel reports by refusing any flag change; both loops skip those, so
 * this is a no-op there rather than an error.
 */
int ExynosBECoreCameraData::selectCamera()
{
	for (MediaPad *pad : receiverEntity_->pads()) {
		if (!(pad->flags() & MEDIA_PAD_FL_SINK))
			continue;

		for (MediaLink *link : pad->links()) {
			if (link == sinkLink_ ||
			    link->flags() & MEDIA_LNK_FL_IMMUTABLE ||
			    !(link->flags() & MEDIA_LNK_FL_ENABLED))
				continue;

			int ret = link->setEnabled(false);
			if (ret)
				return ret;
		}
	}

	if (sinkLink_->flags() & (MEDIA_LNK_FL_IMMUTABLE | MEDIA_LNK_FL_ENABLED))
		return 0;

	return sinkLink_->setEnabled(true);
}

/*
 * Place each lens's pixel array, as it is read, in the widest one's. What
 * sets the scale is the ratio of focal lengths, and what sets the offset is
 * where each lens's line of sight meets its array -- its centre_, measured
 * with the lenses read the same way up as the widest is unflipped. They are
 * all flipped alike from there, so each centre flips with the widest's. The
 * baseline between the lenses is left out: the views agree at a distance and
 * drift apart up close.
 */
void ExynosBECoreCameraData::placeLenses()
{
	auto centre = [this](const ExynosBECoreCameraData *lens) {
		const Size size = lens->sensor_->resolution();
		double x = lens->centre_[0];
		double y = lens->centre_[1];

		if (!!(transform_ & Transform::HFlip))
			x = size.width - x;
		if (!!(transform_ & Transform::VFlip))
			y = size.height - y;

		return std::pair{ x, y };
	};

	const auto [x, y] = centre(this);

	for (ExynosBECoreCameraData *lens : lenses_) {
		const double scale = focalLength_ / lens->focalLength_;
		const auto [lx, ly] = centre(lens);
		const Size size = lens->sensor_->resolution();

		lens->field_ = Rectangle(std::lround(x - lx * scale),
					 std::lround(y - ly * scale),
					 std::lround(size.width * scale),
					 std::lround(size.height * scale));
	}
}

/*
 * Move a crop towards the line of sight of each narrower lens as it shrinks
 * towards that lens's view: none of the way at twice the view's width, and
 * all of it by the width of that view. A lens's view is rarely
 * centred in the widest's -- a telephoto's is a tilt away -- and a crop that
 * stayed put would fit it only far past where its view is narrow enough, and
 * then jump. Moved while it zooms, the view drifts instead; the crop applied
 * is the one reported, so an application sees where it went.
 */
Rectangle ExynosBECoreCameraData::alignCrop(const Rectangle &crop) const
{
	Point from = field_.center();
	double dx = 0.0, dy = 0.0;

	for (const ExynosBECoreCameraData *lens : lenses_) {
		if (lens == this || !lens->usable_)
			continue;

		const Rectangle &field = lens->field_;
		const double start = 2.0 * field.width;
		const double end = field.width;
		const double t = std::clamp((start - crop.width) / (start - end), 0.0, 1.0);
		const Point to = field.center();

		dx += t * (to.x - from.x);
		dy += t * (to.y - from.y);
		from = to;
	}

	return crop.translatedBy(Point(std::lround(dx), std::lround(dy)))
		.enclosedIn(field_);
}

/* Triggers act once, on the lens they were sent to; the rest stay set */
void ExynosBECoreCameraData::keepControls(const ControlList &controls)
{
	for (const auto &[id, value] : controls) {
		if (id == controls::AF_TRIGGER || id == controls::draft::AE_PRECAPTURE_TRIGGER)
			continue;

		appControls_.set(id, value);
	}
}

/*
 * The lenses a stream may use, widest first: those that fill it at the frame
 * rate asked for, when there are any, and else those that fill it.
 */
std::vector<ExynosBECoreCameraData *> ExynosBECoreCameraData::lensesInUse() const
{
	const utils::Duration limit = minDuration_ * kFrameDurationMargin;
	std::vector<ExynosBECoreCameraData *> filling, fast;

	for (ExynosBECoreCameraData *lens : lenses_) {
		if (!lens->usable_ || !lens->fillsStream())
			continue;

		filling.push_back(lens);
		if (lens->minFrameDuration(streamSize_) <= limit)
			fast.push_back(lens);
	}

	return fast.empty() ? filling : fast;
}

/*
 * The narrowest lens that sees all of a crop. A lens takes over as soon as the
 * crop is no larger than its view, and is left only for one a margin larger, so
 * a zoom held at a lens's edge does not switch back and forth.
 *
 * The widest of the lenses in use has the crops that none of them sees all of,
 * and shows what it sees.
 */
ExynosBECoreCameraData *ExynosBECoreCameraData::lensFor(const Rectangle &crop) const
{
	if (lenses_.empty() || rawActive_)
		return active_;

	const std::vector<ExynosBECoreCameraData *> lenses = lensesInUse();

	for (auto it = lenses.rbegin(); it != lenses.rend(); ++it) {
		ExynosBECoreCameraData *lens = *it;
		const Rectangle &field = lens->field_;
		const int dx = field.width / kLensMargin;
		const int dy = field.height / kLensMargin;
		const Rectangle reach(field.x - dx, field.y - dy,
				      field.width + 2 * dx, field.height + 2 * dy);

		if (lens != active_ &&
		    (crop.width > field.width || crop.height > field.height))
			continue;

		if (crop.enclosedIn(reach) == crop)
			return lens;
	}

	return lenses.empty() ? lenses_.front() : lenses.front();
}

/*
 * What each of the sensor's modes can do, which only the sensor set to it says:
 * how short a frame can be is its line length and its smallest blanking.
 */
int ExynosBECoreCameraData::probeModes()
{
	std::vector<Size> sizes = sensor_->sizes(sensorCode());
	std::sort(sizes.begin(), sizes.end());

	for (const Size &size : sizes) {
		V4L2SubdeviceFormat format = {};
		format.code = sensorCode();
		format.size = size;

		IPACameraSensorInfo info{};
		int ret = sensor_->setFormat(&format);
		if (!ret)
			ret = sensor_->sensorInfo(&info);
		if (ret)
			return ret;
		if (format.size != size || !info.pixelRate)
			continue;

		const utils::Duration line = info.minLineLength * 1.0s / info.pixelRate;
		modes_.push_back({ size, info.minFrameLength * line });

		LOG(ExynosBECore, Debug)
			<< sensor_->model() << " " << size << " takes "
			<< modes_.back().minFrameDuration << " a frame";
	}

	return modes_.empty() ? -EINVAL : 0;
}

utils::Duration ExynosBECoreCameraData::minFrameDuration() const
{
	return std::min_element(modes_.begin(), modes_.end(),
				[](const SensorMode &a, const SensorMode &b) {
					return a.minFrameDuration < b.minFrameDuration;
				})->minFrameDuration;
}

/*
 * How short a frame can be at a stream size: that of the fastest of the modes
 * modeFor() may take for it, or of the default one when none is as wide.
 */
utils::Duration ExynosBECoreCameraData::minFrameDuration(const Size &size) const
{
	utils::Duration shortest = 0s;

	if (rawActive_ || size.width > kWholePictureSize.width)
		return modeFor(size)->minFrameDuration;

	for (const SensorMode &mode : modes_) {
		if (mode.size.width < size.width ||
		    mode.size.width > defaultMode_->size.width)
			continue;
		if (!shortest || mode.minFrameDuration < shortest)
			shortest = mode.minFrameDuration;
	}

	return shortest ? shortest : defaultMode_->minFrameDuration;
}

/* The size of the widest mode */
Size ExynosBECoreCameraData::largestMode() const
{
	return std::max_element(modes_.begin(), modes_.end(),
				[](const SensorMode &a, const SensorMode &b) {
					return a.size.width < b.size.width;
				})->size;
}

/* The bounds of the processed streams that any of the camera's sensors fills */
Size ExynosBECoreCameraData::largestStream() const
{
	Size largest = lensStream();

	for (const ExynosBECoreCameraData *lens : lenses_)
		largest.expandTo(lens->lensStream());

	return largest;
}

/*
 * The mode for a stream of a size, at the frame rate the owner was asked for.
 *
 * A stream wider than what the back end makes in one go takes the narrowest mode
 * that is as wide, and the rate that has. No other stream takes a mode wider
 * than the default one, which shows as much and is read out faster.
 *
 * The default one, which reads the whole array, up to the rate cameras run at.
 * Above it, of those fast enough the one that keeps the most width, and of
 * those as wide the one closest to the stream's shape: rows the crop drops cost
 * a frame as much as those it keeps. When none is fast enough, the fastest, if
 * any is faster than the default. None is narrower than the stream: a rate is
 * not worth a picture scaled up.
 */
const ExynosBECoreCameraData::SensorMode *
ExynosBECoreCameraData::modeFor(const Size &size) const
{
	const utils::Duration limit = owner_->minDuration_ * kFrameDurationMargin;

	if (!rawActive_ && size.width > kWholePictureSize.width) {
		const SensorMode *wide = nullptr;
		for (const SensorMode &mode : modes_)
			if (mode.size.width >= size.width &&
			    (!wide || mode.size.width < wide->size.width))
				wide = &mode;

		return wide ? wide : defaultMode_;
	}

	if (rawActive_ || (owner_->minDuration_ * kFrameDurationMargin >= kDefaultFrameDuration &&
			   defaultMode_->minFrameDuration <= limit))
		return defaultMode_;

	const double ratio = static_cast<double>(size.width) / size.height;
	auto mismatch = [&](const SensorMode &mode) {
		return std::abs(static_cast<double>(mode.size.width) / mode.size.height - ratio);
	};

	const SensorMode *best = nullptr;
	for (const SensorMode &mode : modes_) {
		if (mode.minFrameDuration > limit || mode.size.width < size.width ||
		    mode.size.width > defaultMode_->size.width)
			continue;
		if (!best || mode.size.width > best->size.width ||
		    (mode.size.width == best->size.width && mismatch(mode) < mismatch(*best)))
			best = &mode;
	}
	if (best)
		return best;

	best = defaultMode_;
	for (const SensorMode &mode : modes_)
		if (mode.size.width >= size.width &&
		    mode.size.width <= defaultMode_->size.width &&
		    mode.minFrameDuration * kFrameDurationMargin < best->minFrameDuration)
			best = &mode;

	return best;
}

/*
 * Set the sensor's format, with the blanking that format starts with.
 *
 * A sensor keeps the blanking of its last stream if the format doesn't change,
 * and the exposure control's range goes with it. The IPA takes that range to be
 * that of the default blanking, the only one it is told.
 */
int ExynosBECoreCameraData::setSensorFormat(V4L2SubdeviceFormat *format,
					    Transform transform)
{
	const ControlInfoMap &infoMap = sensor_->controls();
	const auto vblank = infoMap.find(V4L2_CID_VBLANK);

	if (vblank != infoMap.end()) {
		ControlList controls(infoMap);

		controls.set(V4L2_CID_VBLANK, vblank->second.def().get<int32_t>());
		int ret = sensor_->setControls(&controls);
		if (ret)
			return ret;
	}

	return sensor_->setFormat(format, transform);
}

/* Take the frame duration an application asks for, if this request does */
void ExynosBECoreCameraData::setFrameLimits(const ControlList &controls)
{
	const auto limits = controls.get(controls::FrameDurationLimits);
	if (!limits || (*limits)[0] <= 0)
		return;

	minDuration_ = std::chrono::microseconds((*limits)[0]);
	maxDuration_ = std::chrono::microseconds(std::max((*limits)[0], (*limits)[1]));
}

int ExynosBECoreCameraData::loadIPA()
{
	ipa_ = pipe()->createIPA<ipa::exynos_becore::IPAProxyExynosBECore>(1, 1);
	if (!ipa_)
		return -ENOENT;

	ipa_->metadataReady.connect(this, &ExynosBECoreCameraData::metadataReady);
	ipa_->paramsComputed.connect(this, &ExynosBECoreCameraData::paramsComputed);
	ipa_->setSensorControls.connect(this, &ExynosBECoreCameraData::setSensorControls);

	/*
	 * The values this camera was calibrated with live in a tuning file
	 * rather than in the kernel, which is ADR 0009's boundary: the driver
	 * describes the hardware and defaults every block to an identity or a
	 * bypass, so everything that makes a frame look like a photograph
	 * comes from here.
	 *
	 * The model alone does not name a camera on this phone: two of its
	 * three are the same part and both answer "imx712". What separates
	 * them is where they point, which the sensor already publishes as
	 * properties::Location -- so the lookup goes most specific first, this
	 * camera before its sensor model in general before nothing at all. A
	 * module that has been calibrated gets its own values; one that has
	 * not gets its model's, which is the same silicon behind a different
	 * lens; and a sensor nobody has characterised renders through the
	 * driver's identity rather than through an unrelated camera's values.
	 */
	const std::string model = sensor_->model();
	const char *location = locationName(sensor_->properties());

	std::string tuningFile;
	if (location)
		tuningFile = ipa_->configurationFile(model + "_" + location + ".yaml",
						    model + ".yaml");
	else
		tuningFile = ipa_->configurationFile(model + ".yaml",
						    "uncalibrated.yaml");

	/* Neither of the first two existed. */
	if (tuningFile.empty())
		tuningFile = ipa_->configurationFile("uncalibrated.yaml", "");

	/*
	 * The sensor mode, which is the largest one the sensor offers unless
	 * the camera's tuning names another. A mode is a property of the
	 * module as much as of the sensor -- the same part can sit behind a
	 * lens that covers less of it, and its vendor then runs it cropped --
	 * and the tuning file is where this camera, rather than its model,
	 * is described.
	 */
	int ret = probeModes();
	if (ret)
		return ret;

	Size sensorSize = sensor_->resolution();
	File file(tuningFile);
	if (file.open(File::OpenModeFlag::ReadOnly)) {
		std::unique_ptr<ValueNode> tuning = YamlParser::parse(file);
		std::optional<std::vector<uint32_t>> size =
			tuning ? (*tuning)["sensorSize"].get<std::vector<uint32_t>>()
			       : std::nullopt;

		if (size && size->size() == 2)
			sensorSize = Size((*size)[0], (*size)[1]);
		else if (size)
			LOG(ExynosBECore, Error)
				<< "sensorSize in " << tuningFile << " is not [ width, height ]";
	}

	auto named = std::find_if(modes_.begin(), modes_.end(),
				  [&](const SensorMode &mode) {
					  return mode.size == sensorSize;
				  });
	if (named == modes_.end()) {
		LOG(ExynosBECore, Error)
			<< sensor_->model() << " has no " << sensorSize << " mode";
		return -EINVAL;
	}
	defaultMode_ = mode_ = &*named;

	/* What describes the sensor below describes the mode it is in */
	V4L2SubdeviceFormat format = {};
	format.code = sensorCode();
	format.size = mode_->size;
	ret = setSensorFormat(&format);
	if (ret)
		return ret;

	IPACameraSensorInfo sensorInfo{};
	ret = sensor_->sensorInfo(&sensorInfo);
	if (ret)
		return ret;

	/*
	 * The focus actuator, if the sensor reports one: it reaches libcamera
	 * as an ancillary entity behind the sensor, and the CameraSensor builds
	 * a CameraLens for it. Only whether it exists goes over at init, so
	 * that the IPA can decide whether to advertise autofocus; its controls
	 * go over with each configuration instead.
	 */
	bool lensPresent = sensor_->focusLens();
	if (!lensPresent)
		LOG(ExynosBECore, Debug)
			<< "No focus lens; this camera is fixed focus";
	else
		sensor_->focusLens()->close();

	ret = ipa_->init(IPASettings{ tuningFile, sensor_->model() },
			 sensorInfo, sensor_->controls(), lensPresent,
			 &ipaControls_);
	if (ret)
		return ret;

	updateControls();

	return 0;
}

/*
 * The camera advertises what the IPA's algorithms registered.
 *
 * Rebuilt twice: once here at match, so that an application can list the
 * controls before it configures anything, and again after every
 * configuration -- most of the ranges are the sensor's and do not exist until
 * one names it.
 */
void ExynosBECoreCameraData::updateControls()
{
	ControlInfoMap::Map controls;

	for (const auto &control : ipaControls_)
		controls[control.first] = control.second;

	/*
	 * As fast as any of the camera's sensors that fill the stream makes it,
	 * and as slow as is any use. Before a configuration names a stream size,
	 * as fast as they get at all.
	 */
	utils::Duration fastest = minFrameDuration(streamSize_);
	for (const ExynosBECoreCameraData *lens : lenses_)
		if (lens->fillsStream())
			fastest = std::min(fastest, lens->minFrameDuration(streamSize_));

	const int64_t defaultDuration = kDefaultFrameDuration.get<std::micro>();
	controls[&controls::FrameDurationLimits] =
		ControlInfo(static_cast<int64_t>(fastest.get<std::micro>()),
			    static_cast<int64_t>(200000), defaultDuration);

	if (lenses_.empty()) {
		controlInfo_ = ControlInfoMap(std::move(controls), controls::controls);
		return;
	}

	/* What any of the lenses takes, as the widest takes it where they differ */
	for (const ExynosBECoreCameraData *lens : lenses_)
		for (const auto &control : lens->ipaControls_)
			controls.try_emplace(control.first, control.second);

	/*
	 * ScalerCrop spans the view of the widest lens in use down to what the
	 * narrowest reaches. The main lens has the default, when it is in use.
	 */
	const std::vector<ExynosBECoreCameraData *> lenses = lensesInUse();
	const Rectangle largest = lenses.empty() ? field_ : lenses.front()->field_;
	const bool primary = std::find(lenses.begin(), lenses.end(), primary_) != lenses.end();
	Rectangle smallest = largest;
	for (const ExynosBECoreCameraData *lens : lenses) {
		auto crop = lens->ipaControls_.find(&controls::ScalerCrop);
		if (crop == lens->ipaControls_.end())
			continue;

		smallest = lens->toCamera(crop->second.min().get<Rectangle>());
	}

	if (active_->canZoom())
		controls[&controls::ScalerCrop] = ControlInfo(smallest, largest,
							     primary ? primary_->field_ : largest);
	else
		controls[&controls::ScalerCrop] =
			ControlInfo(active_->field_, active_->field_, active_->field_);

	controlInfo_ = ControlInfoMap(std::move(controls), controls::controls);
}

/*
 * What the IPA decided for a frame, as controls the application can read.
 *
 * It arrives with the parameters rather than with the statistics, because the
 * statistics are not paired with requests here and so cannot say which frame
 * they describe.  What the IPA reports is therefore what it is *applying* to
 * this frame -- the colour matrix, the white balance gains and the illuminant
 * it estimated -- and not what the sensor was doing, which this file reports
 * itself from its own DelayedControls when the image arrives.
 */
/*
 * Drop a frame's bookkeeping and give back whatever of it this handler still
 * holds. Only the parameters buffers a paramsComputed() never reached are
 * still ours; it nulls them as it hands them on.
 */
void ExynosBECoreCameraData::releaseFrame(Request *request)
{
	for (auto it = frames_.begin(); it != frames_.end(); ++it) {
		if (it->second.request != request)
			continue;

		if (it->second.params)
			availableParams_.push_back(it->second.params);
		if (it->second.frontParams)
			availableFrontParams_.push_back(it->second.frontParams);

		frames_.erase(it);
		return;
	}
}

void ExynosBECoreCameraData::metadataReady(unsigned int frame,
					   const ControlList &metadata,
					   bool complete)
{
	auto it = frames_.find(frame);
	if (it == frames_.end())
		return;

	ControlList &requestMetadata = it->second.request->_d()->metadata();
	requestMetadata.merge(metadata);

	/* They arrive apart: the exposure with the statistics, the rest before */
	const auto exposure = metadata.get(controls::ExposureTime);
	const auto gain = metadata.get(controls::AnalogueGain);
	if (exposure && gain) {
		owner_->sceneExposure_ = *exposure * *gain;
		owner_->sceneLens_ = this;
	}

	const auto temperature = metadata.get(controls::ColourTemperature);
	if (temperature) {
		owner_->sceneTemperature_ = *temperature;
		owner_->sceneLens_ = this;
	}

	/* A lens of several reports its crop in the camera's coordinates */
	const auto crop = metadata.get(controls::ScalerCrop);
	if (crop && owner_ != this)
		requestMetadata.set(controls::ScalerCrop, toCamera(*crop));

	if (!complete)
		return;

	it->second.statsDone = true;

	if (it->second.imageDone)
		completeFrame(it);
}

/*
 * A frame is finished when both of its halves are in: the picture, and the
 * metadata the IPA can only compose once the frame's own statistics exist --
 * its exposure, its gain and its black level.
 *
 * Which half arrives first is a property of the path, not of a frame. A
 * processed buffer is written by MCSC at the end of the whole back end and
 * lands about sixteen milliseconds after the statistics; a raw buffer is the
 * receiver's own write and lands within a few hundred microseconds of them,
 * ahead of them every time. So both halves call this and only the second one
 * finds the other already there.
 */
void ExynosBECoreCameraData::completeFrame(std::map<unsigned int, FrameInfo>::iterator it)
{
	PipelineHandler *pipe = Camera::Private::pipe();
	Request *request = it->second.request;
	FrameBuffer *image = it->second.image;

	if (it->second.params || it->second.frontParams)
		LOG(ExynosBECore, Warning)
			<< "Frame " << it->first
			<< " completed still holding its parameters";
	if (it->second.params)
		availableParams_.push_back(it->second.params);
	if (it->second.frontParams)
		availableFrontParams_.push_back(it->second.frontParams);

	frames_.erase(it);

	pipe->completeBuffer(request, image);
	pipe->completeRequest(request);

	/*
	 * The last frame of a lens being switched away from. The switch stops
	 * the devices whose completions brought us here, so it runs once they
	 * have returned.
	 */
	if (owner_->switchTo_ && frames_.empty())
		static_cast<PipelineHandlerExynosBECore *>(pipe)->invokeMethod(
			&PipelineHandlerExynosBECore::switchLens,
			ConnectionTypeQueued, owner_);
}

/*
 * The parameters the IPA composed for a frame, and the point at which the
 * frame is actually queued: the buffer has to reach the driver before the run
 * that consumes it, and the run is started by the image buffer arriving.
 */
void ExynosBECoreCameraData::paramsComputed(unsigned int frame,
					    unsigned int bytesused,
					    unsigned int frontEndBytesused)
{
	auto it = frames_.find(frame);
	if (it == frames_.end()) {
		/*
		 * The frame went away between fillParams() and this answer.
		 * Whoever removed it owns its buffers, so this is only a leak
		 * if nobody did -- worth seeing rather than swallowing.
		 */
		LOG(ExynosBECore, Warning)
			<< "Parameters for frame " << frame
			<< " arrived after it went away";
		return;
	}

	FrameInfo &info = it->second;

	/* A frame that keeps the parameters in force queues none of its own */
	if (!bytesused && !frontEndBytesused) {
		if (info.params)
			availableParams_.push_back(info.params);
		availableFrontParams_.push_back(info.frontParams);
		info.params = nullptr;
		info.frontParams = nullptr;
		queueImage(info);
		return;
	}

	/* A raw stream has no back-end buffer to have filled. */
	if (info.params)
		info.params->_d()->metadata().planes()[0].bytesused = bytesused;
	info.frontParams->_d()->metadata().planes()[0].bytesused =
		frontEndBytesused;

	/*
	 * Either way the frame stops holding them: queued, they come back
	 * through the driver's completion, and refused, they go back here. So
	 * a non-null pointer in a FrameInfo means exactly "still ours", which
	 * is what releaseFrame() needs to know.
	 */
	if (info.params) {
		int ret = params_->queueBuffer(info.params);
		if (ret) {
			LOG(ExynosBECore, Error)
				<< "Cannot queue the parameters buffer: " << ret;
			availableParams_.push_back(info.params);
		}
		info.params = nullptr;
	}

	int ret = frontParams_->queueBuffer(info.frontParams);
	if (ret) {
		LOG(ExynosBECore, Error)
			<< "Cannot queue the front end's parameters buffer: "
			<< ret;
		availableFrontParams_.push_back(info.frontParams);
	}
	info.frontParams = nullptr;

	queueImage(info);
}

/* Queue a frame's buffer to the node that writes it, which starts its run */
void ExynosBECoreCameraData::queueImage(FrameInfo &info)
{
	FrameBuffer *image = info.image;
	if (warping_) {
		if (availableWarp_.empty()) {
			LOG(ExynosBECore, Error)
				<< "No buffer is free for the GDC's input";
			cancelFrame(info.request);
			return;
		}

		image = availableWarp_.back();
		availableWarp_.pop_back();
		info.warpInput = image;
	}

	int ret = activeDevice()->queueBuffer(image);
	if (ret) {
		LOG(ExynosBECore, Error)
			<< "Cannot queue the capture buffer: " << ret;
		if (warping_) {
			info.warpInput = nullptr;
			availableWarp_.push_back(image);
		}
	}
}

void ExynosBECoreCameraData::paramsBufferReady(FrameBuffer *buffer)
{
	availableParams_.push_back(buffer);
}

/*
 * A frame's statistics, handed to the IPA with the sensor controls that were
 * in force when it was metered rather than the ones in force now: the
 * statistics are two frames behind the last write, so a step taken against
 * what is set today would be a step taken twice.
 */
void ExynosBECoreCameraData::statsBufferReady(FrameBuffer *buffer)
{
	if (buffer->metadata().status == FrameMetadata::FrameCancelled)
		return;

	unsigned int sequence = buffer->metadata().sequence;

	/*
	 * The controls handed over are this frame's own, because the buffer's
	 * sequence is the frame it was metered from and DelayedControls is
	 * indexed by the same numbering -- it is driven by the front end's
	 * frame starts.  That is exact with no bookkeeping in between, and it
	 * is what the loop steps from.
	 */
	ControlList sensorControls = delayedCtrls_->get(sequence);

	/*
	 * Attributing it to a *request* is the other half, and needs the
	 * distance between this node's numbering and the processed node's --
	 * see statsFrameByTimestamp_.  Until a processed buffer has measured
	 * it there is nothing to attribute to, which costs the first frame of
	 * a stream and no more.
	 */
	statsFrameByTimestamp_[buffer->metadata().timestamp] = sequence;
	while (statsFrameByTimestamp_.size() > kStatsTimestampsTracked)
		statsFrameByTimestamp_.erase(statsFrameByTimestamp_.begin());

	/*
	 * And measured from this side too, for the path where this half is the
	 * one that arrives second.
	 */
	if (!statsFrameOffset_) {
		auto image = imageFrameByTimestamp_.find(buffer->metadata().timestamp);
		if (image != imageFrameByTimestamp_.end()) {
			statsFrameOffset_ = static_cast<int>(sequence) -
					    static_cast<int>(image->second);
			imageFrameByTimestamp_.erase(image);
		}
	}

	if (statsFrameOffset_) {
		int frame = static_cast<int>(sequence) - *statsFrameOffset_;

		/*
		 * An older frame that was never metered has nothing coming:
		 * the front end publishes statistics in order, so once they
		 * have passed a frame it will not be measured. Let it finish
		 * with the metadata it has rather than holding it forever. One
		 * whose statistics did go to the IPA is left alone -- its
		 * answer is on its way and completing it now would drop it.
		 */
		for (auto it = frames_.begin();
		     it != frames_.end() && static_cast<int>(it->first) < frame;) {
			auto next = std::next(it);

			if (it->second.imageDone && !it->second.statsIssued)
				completeFrame(it);

			it = next;
		}

		auto it = frames_.end();
		if (frame >= 0)
			it = frames_.find(frame);

		if (it != frames_.end()) {
			it->second.statsIssued = true;
			ipa_->processStats(frame, buffer->cookie(), sensorControls);
		}
	}

	stats_->queueBuffer(buffer);
}

/*
 * The two things the IPA drives directly, in one call because they are decided
 * together and a frame is exposed and focused at once.
 *
 * The sensor's half goes through DelayedControls, which knows how many frames
 * this sensor takes to apply a write. The lens does not: a focus write is an
 * i2c transaction the actuator acts on immediately and there is nothing to
 * queue it behind, so it goes straight to the subdev.
 */
void ExynosBECoreCameraData::setSensorControls(const ControlList &controls,
					       const ControlList &lensControls)
{
	ControlList sensorControls = controls;

	delayedCtrls_->push(sensorControls);

	CameraLens *lens = sensor_->focusLens();
	if (!lens || !lensControls.contains(V4L2_CID_FOCUS_ABSOLUTE))
		return;

	int32_t position = lensControls.get(V4L2_CID_FOCUS_ABSOLUTE).get<int32_t>();

	/*
	 * The actuator only answers while the module is powered, and the module
	 * is powered by the sensor's own sequence -- so a write outside a
	 * stream times out on this controller's fixed 100 ms rather than being
	 * refused. Nothing here can be outside one: the IPA only decides a
	 * position from a frame's statistics.
	 */
	if (lens->setFocusPosition(position))
		LOG(ExynosBECore, Warning)
			<< "The lens did not take position " << position;
}

void ExynosBECoreCameraData::imageBufferReady(FrameBuffer *buffer)
{
	PipelineHandler *pipe = Camera::Private::pipe();

	/* While the GDC corrects this lens, every buffer here is its input */
	if (warping_) {
		warpInputReady(buffer);
		return;
	}

	Request *request = buffer->request();

	/* A cancelled buffer takes the whole request with it. */
	if (buffer->metadata().status == FrameMetadata::FrameCancelled) {
		/*
		 * And its parameters buffers, which nothing else will return:
		 * a frame cancelled before the IPA answered never reached
		 * paramsComputed(), so they were never queued and no driver
		 * completion is coming for them.
		 */
		releaseFrame(request);

		for (const auto &[stream, b] : request->buffers()) {
			b->_d()->cancel();
			pipe->completeBuffer(request, b);
		}

		pipe->completeRequest(request);
		return;
	}

	request->_d()->metadata().set(controls::SensorTimestamp,
				buffer->metadata().timestamp);

	for (auto it = frames_.begin(); it != frames_.end(); ++it) {
		if (it->second.request != request)
			continue;

		imageArrived(it, buffer->metadata().timestamp);
		return;
	}

	LOG(ExynosBECore, Warning)
		<< "A buffer completed for a request this handler is"
		   " not tracking";

	pipe->completeBuffer(request, buffer);
	pipe->completeRequest(request);
}

/*
 * A frame's picture is in: from the back end, or from the GDC after it.
 */
void ExynosBECoreCameraData::imageArrived(std::map<unsigned int, FrameInfo>::iterator it,
					  uint64_t timestamp)
{
	/*
	 * How far this node's numbering runs ahead of the requests,
	 * and therefore how to attribute a statistics buffer.  Both
	 * buffers of one frame carry the frame's end timestamp, which
	 * is what pairs them; the statistics half was recorded when it
	 * arrived, which is always before this.
	 *
	 * Re-measured every frame rather than learned once, so a
	 * dropped frame costs one frame of attribution instead of
	 * corrupting it from there on.
	 *
	 * What the sensor was doing for this frame is no longer
	 * reported here.  It has to be said beside the analogue gain,
	 * in one list, and the gain can only come from the IPA -- it
	 * is the IPA that holds the sensor's gain law.  Reporting the
	 * exposure from here meant looking DelayedControls up with
	 * this buffer's sequence, and libcamera has already subtracted
	 * this node's anchor from that, so it was two frames stale --
	 * measured, and stale exactly while the exposure was moving.
	 */
	auto stats = statsFrameByTimestamp_.find(timestamp);
	if (stats != statsFrameByTimestamp_.end()) {
		statsFrameOffset_ =
			static_cast<int>(stats->second) -
			static_cast<int>(it->first);
		statsFrameByTimestamp_.erase(stats);
	} else if (!statsFrameOffset_) {
		/*
		 * This half arrived first, so it is the one that has
		 * to be remembered: on the raw path it always does,
		 * and a distance measured only from here is never
		 * measured at all there.
		 */
		imageFrameByTimestamp_[timestamp] =
			it->first;
		while (imageFrameByTimestamp_.size() > kStatsTimestampsTracked)
			imageFrameByTimestamp_.erase(imageFrameByTimestamp_.begin());
	}

	it->second.imageDone = true;

	/*
	 * Nothing should still be held at this point: paramsComputed()
	 * nulls both as it hands them on, and it has run by now because
	 * it is what queued this image buffer.  completeFrame() returns
	 * them rather than dropping them, and says so, which keeps that
	 * an assertion instead of a slow leak.
	 *
	 * The frame finishes here only if its metadata is already
	 * complete.  Otherwise it is held and completeFrame() is called
	 * from metadataReady() instead -- which is the ordinary case on
	 * the raw path, where this buffer beats its own statistics by a
	 * few hundred microseconds.  Before the distance between the
	 * two nodes has been measured nothing can be attributed at all,
	 * so a frame is never held on that account.
	 */
	if (statsFrameOffset_ && !it->second.statsDone)
		return;

	completeFrame(it);
}

/* A cancelled frame takes the whole request with it */
void ExynosBECoreCameraData::cancelFrame(Request *request)
{
	PipelineHandler *pipe = Camera::Private::pipe();

	releaseFrame(request);

	for (const auto &[stream, b] : request->buffers()) {
		b->_d()->cancel();
		pipe->completeBuffer(request, b);
	}

	pipe->completeRequest(request);
}

/*
 * A frame from the back end, for the GDC to correct into the application's
 * buffer: over the part of the array the frame was asked to cover.
 */
void ExynosBECoreCameraData::warpInputReady(FrameBuffer *buffer)
{
	auto it = std::find_if(frames_.begin(), frames_.end(),
			       [&](const auto &frame) {
				       return frame.second.warpInput == buffer;
			       });
	if (it == frames_.end()) {
		availableWarp_.push_back(buffer);
		return;
	}

	Request *request = it->second.request;

	if (buffer->metadata().status == FrameMetadata::FrameCancelled) {
		it->second.warpInput = nullptr;
		availableWarp_.push_back(buffer);
		cancelFrame(request);
		return;
	}

	it->second.timestamp = buffer->metadata().timestamp;
	request->_d()->metadata().set(controls::SensorTimestamp,
				it->second.timestamp);

	int ret = gdc_->setWarp(warpLens(), it->second.crop, transform_);
	if (!ret)
		ret = gdc_->queueBuffers(buffer, it->second.image);
	if (ret) {
		LOG(ExynosBECore, Error)
			<< "Cannot correct frame " << it->first << ": " << ret;
		it->second.warpInput = nullptr;
		availableWarp_.push_back(buffer);
		cancelFrame(request);
	}
}

/* A corrected frame, in the application's buffer */
void ExynosBECoreCameraData::warpOutputReady(FrameBuffer *buffer)
{
	auto it = std::find_if(frames_.begin(), frames_.end(),
			       [&](const auto &frame) {
				       return frame.second.image == buffer;
			       });
	if (it == frames_.end())
		return;

	if (buffer->metadata().status == FrameMetadata::FrameCancelled) {
		cancelFrame(it->second.request);
		return;
	}

	imageArrived(it, it->second.timestamp);
}

/* The GDC has read a frame, and its buffer can take another */
void ExynosBECoreCameraData::warpBufferReleased(FrameBuffer *buffer)
{
	for (auto &[frame, info] : frames_) {
		if (info.warpInput == buffer)
			info.warpInput = nullptr;
	}

	availableWarp_.push_back(buffer);
}

/* -----------------------------------------------------------------------------
 * Access
 */

/*
 * One camera at a time, for the same reason as one role at a time: the
 * cameras are sensors in front of one receiver, and the receiver has one front
 * end, one owner and one captured PDMA program per session.
 *
 * Any number of them may be *acquired*, as with rkisp1's sensors sharing one
 * ISP: an application switching cameras acquires the next before it releases
 * the last, and refusing that acquire breaks every switch. What is refused is
 * configuring or starting one while another runs. configure() selects a camera
 * by enabling its sink link and dropping the others, and doing that under a
 * running capture would change the camera the capture is reading without it
 * being told -- so the running camera is tracked from start() to stop(), and
 * every other camera is told -EBUSY until then.
 */
bool PipelineHandlerExynosBECore::otherCameraRunning(Camera *camera) const
{
	if (!activeCamera_ || activeCamera_ == camera)
		return false;

	LOG(ExynosBECore, Error)
		<< "Cannot use " << camera->id() << " while "
		<< activeCamera_->id() << " is running: the receiver runs one camera at a time";
	return true;
}

/* -----------------------------------------------------------------------------
 * Configuration
 */

CameraConfiguration::Status ExynosBECoreCameraConfiguration::validate()
{
	Status status = Valid;

	if (config_.empty())
		return Invalid;

	/*
	 * The sensor is mounted a quarter turn from upright, and only part of
	 * that can be undone: a sensor's flips turn the image half a turn, but
	 * a quarter turn is a transpose, which neither the front end nor MCSC
	 * does. So ask the sensor what is achievable rather than asserting
	 * Rotate0: it reports back what its flips can reach, which configure()
	 * then has it read with. Claiming Rotate0 would tell an application the
	 * frame is upright when it is 90 degrees off.
	 */
	Orientation requested = orientation;
	combinedTransform_ = data_->sensor_->computeTransform(&orientation);
	if (orientation != requested)
		status = Adjusted;

	if (config_.size() > 1) {
		config_.resize(1);
		status = Adjusted;
	}

	StreamConfiguration &cfg = config_[0];

	/*
	 * The format decides which of the graph's two outputs this is. An
	 * application that asked for the raw role got this sensor's mosaic
	 * from generateConfiguration(); one that built a configuration by hand
	 * and named a format neither node offers gets the processed path,
	 * which is the one it almost certainly wanted.
	 */
	const PixelFormat rawFormat = data_->rawFormat();

	raw_ = cfg.pixelFormat == rawFormat;

	const PixelFormat wanted = raw_ ? rawFormat : formats::NV21;

	if (cfg.pixelFormat != wanted) {
		cfg.pixelFormat = wanted;
		status = Adjusted;
	}

	/*
	 * The raw path has exactly one size, because it is the sensor's readout
	 * and the front end runs a program captured for it. The processed path
	 * does not: MCSC's scaler takes a range, so a requested size is carried
	 * through to the node and whatever the node clamps it to is the answer.
	 *
	 * Delegating the clamp rather than repeating its rule here is the point.
	 * The bounds are the driver's -- it will not upscale past the chain, and
	 * both extents are even -- and a second copy of them in userspace would
	 * be a copy to keep in step.
	 */
	if (raw_ && cfg.size != data_->rawSize()) {
		cfg.size = data_->rawSize();
		status = Adjusted;
	}

	/*
	 * The node offers what the back end can make of the largest sensor
	 * there may be, so what these sensors can fill is for here to say.
	 * Instead of a picture they don't fill they give one of the default
	 * raster: up to that size the node takes any shape in every mode, while
	 * just below its limit it depends on the mode the sensor is in by then.
	 */
	if (!raw_) {
		Size largest = data_->largestStream();

		if (cfg.size.width > largest.width || cfg.size.height > largest.height) {
			if (largest == kWholePictureSize)
				largest = kDefaultOutputSize;
			cfg.size = largest.boundedToAspectRatio(cfg.size);
			status = Adjusted;
		}
	}

	if (cfg.bufferCount < 4) {
		cfg.bufferCount = 4;
		status = Adjusted;
	}

	V4L2VideoDevice *dev = raw_ ? data_->raw_.get() : data_->output_.get();

	V4L2DeviceFormat format;
	format.fourcc = dev->toV4L2PixelFormat(cfg.pixelFormat);
	format.size = cfg.size;
	format.colorSpace = cfg.colorSpace;

	if (dev->tryFormat(&format))
		return Invalid;

	if (cfg.size != format.size) {
		cfg.size = format.size;
		status = Adjusted;
	}

	/* Publish what the node actually produces, including its quantization. */
	if (cfg.colorSpace != format.colorSpace) {
		cfg.colorSpace = format.colorSpace;
		status = Adjusted;
	}

	cfg.stride = format.planes[0].bpl;
	cfg.frameSize = format.planes[0].size;
	cfg.setStream(raw_ ? &data_->rawStream_ : &data_->stream_);

	return status;
}

std::unique_ptr<CameraConfiguration>
PipelineHandlerExynosBECore::generateConfiguration(Camera *camera,
						   std::span<const StreamRole> roles)
{
	ExynosBECoreCameraData *data = cameraData(camera);
	std::unique_ptr<CameraConfiguration> config =
		std::make_unique<ExynosBECoreCameraConfiguration>(data);

	if (roles.empty())
		return config;

	/*
	 * One at a time, and the driver is why: it arbitrates a single owner
	 * over the receiver and refuses the second STREAMON with -EBUSY,
	 * because the raw path and the back end's are two different captured
	 * PDMA programs and it runs one per session. Refusing here with a
	 * reason beats being refused later with an errno.
	 */
	if (roles.size() > 1) {
		LOG(ExynosBECore, Error)
			<< "The raw and processed paths are alternatives; "
			   "the receiver runs one program at a time";
		return nullptr;
	}

	const bool raw = roles[0] == StreamRole::Raw;
	const PixelFormat pixelFormat = raw ? data->rawFormat() : formats::NV21;
	/*
	 * The processed default is stated rather than read back from the node.
	 * The node holds whatever it was last set to, so reading it would make
	 * the default depend on what some earlier process happened to ask for --
	 * a capture at 640x480 would leave the next one defaulting to 640x480.
	 *
	 * 4000x3000 is the driver's own power-on raster and the size every
	 * captured vendor program and every comparison in this project uses.
	 */
	Size size = raw ? data->rawSize() : kDefaultOutputSize;

	/*
	 * A viewfinder or a recording needs a screen-sized stream, not the
	 * full raster: handing an application twelve megabytes a frame to scale
	 * down itself runs the preview at a fraction of the sensor's rate, when
	 * the back end's scaler does the same job for nothing. 4:3 like the
	 * full raster, bounded like rkisp1's viewfinder default.
	 */
	if (roles[0] == StreamRole::Viewfinder || roles[0] == StreamRole::VideoRecording)
		size = size.boundedTo(kViewfinderMaxSize);

	/*
	 * What the node says it takes, rather than the one size it happens to
	 * be set to. The raw node really does offer one; the processed node
	 * enumerates the scaler's range, and reporting it is what lets an
	 * application pick a size instead of being handed one. As much of that
	 * range as the sensor behind the lens in use fills, that is: a larger
	 * stream is valid if another of the camera's lenses fills it, but moves
	 * the camera to that lens.
	 */
	V4L2VideoDevice *dev = raw ? data->raw_.get() : data->output_.get();
	std::vector<SizeRange> ranges;

	for (const auto &[fourcc, sizes] : dev->formats()) {
		if (fourcc != dev->toV4L2PixelFormat(pixelFormat))
			continue;
		ranges = sizes;
		break;
	}

	if (ranges.empty())
		ranges = { SizeRange{ size } };

	if (!raw) {
		const Size largest = data->shown_.load()->lensStream();

		for (SizeRange &range : ranges)
			range.max.boundTo(largest.alignedDownTo(range.hStep,
								range.vStep));
	}

	std::map<PixelFormat, std::vector<SizeRange>> formats{
		{ pixelFormat, ranges },
	};

	StreamConfiguration cfg(StreamFormats{ formats });
	cfg.pixelFormat = pixelFormat;
	cfg.size = size;
	cfg.bufferCount = 4;

	config->addConfiguration(cfg);
	config->validate();

	return config;
}

int PipelineHandlerExynosBECore::configureLens(ExynosBECoreCameraData *data,
						const StreamConfiguration &cfg)
{
	int ret;

	/*
	 * The sensor has one mode and the front end has one program for it, so
	 * this states the chain rather than choosing it. Each hop is still set
	 * explicitly: link validation compares the two ends of every immutable
	 * link at STREAMON, and a subdev left at a stale format fails there
	 * with nothing saying which one it was.
	 */
	ret = data->selectCamera();
	if (ret)
		return ret;

	data->mode_ = data->modeFor(cfg.size);
	data->configuredFor_ = data->owner_->minDuration_;

	V4L2SubdeviceFormat sensorFormat = {};
	sensorFormat.code = data->sensorCode();
	sensorFormat.size = data->sensorSize();

	/* The flips the configuration settled on, which also decide the mosaic */
	ret = data->setSensorFormat(&sensorFormat, data->transform_);
	if (ret)
		return ret;

	ret = data->receiver_->setFormat(data->sinkPad_, &sensorFormat);
	if (ret)
		return ret;

	ret = data->receiver_->setFormat(data->sourcePad_, &sensorFormat);
	if (ret)
		return ret;

	/*
	 * The back end's sink pad is not set, and not checked either. Its
	 * set_fmt is its get_fmt, and what it reports is what *link validation*
	 * last saw the producer send -- so before the first stream it is stale
	 * by construction, and comparing it here refuses a configuration that
	 * is perfectly good. The driver reads the live value itself at
	 * STREAMON, off the remote pad, and refuses there if it cannot place
	 * it. Logged rather than acted on.
	 */
	V4L2SubdeviceFormat inputFormat = {};
	if (!data->input_->getFormat(0, &inputFormat))
		LOG(ExynosBECore, Debug)
			<< "The back end's sink pad last saw " << inputFormat;

	V4L2VideoDevice *dev = data->activeDevice();

	V4L2DeviceFormat outputFormat;
	outputFormat.fourcc = dev->toV4L2PixelFormat(cfg.pixelFormat);
	outputFormat.size = cfg.size;
	outputFormat.colorSpace = cfg.colorSpace;

	ret = dev->setFormat(&outputFormat);
	if (ret)
		return ret;

	if (outputFormat.size != cfg.size ||
	    outputFormat.fourcc != dev->toV4L2PixelFormat(cfg.pixelFormat) ||
	    outputFormat.colorSpace != cfg.colorSpace) {
		LOG(ExynosBECore, Error)
			<< "The node took " << outputFormat
			<< " where " << cfg.toString() << " was configured";
		return -EINVAL;
	}

	/*
	 * A lens with distortion is corrected on the GDC when it can keep up:
	 * the back end writes the frame into a buffer of the pipeline's own,
	 * and the GDC warps it into the application's.
	 */
	data->warping_ = false;
	if (data->gdc_ && data->distortion_ && !data->rawActive_ &&
	    cfg.size.width * cfg.size.height <=
		    kWarpPixelRate * data->frameDuration().get<std::ratio<1>>() &&
	    data->gdc_->supports(cfg.pixelFormat, cfg.size)) {
		StreamConfiguration input = cfg;
		input.stride = outputFormat.planes[0].bpl;
		input.frameSize = 0;

		ret = data->gdc_->configure(input, cfg);
		if (ret)
			LOG(ExynosBECore, Warning)
				<< "Cannot set the GDC up, leaving "
				<< data->sensor_->id() << " uncorrected: " << ret;
		else
			data->warping_ = true;
	}

	if (data->warping_)
		LOG(ExynosBECore, Info)
			<< "Correcting the distortion of " << data->sensor_->id()
			<< " on the GDC";

	{
		ipa::exynos_becore::IPAConfigInfo ipaConfig{};

		ipaConfig.raw = data->rawActive_;
		ipaConfig.zoom = !data->rawActive_ && data->canZoom();
		ipaConfig.mirrored = !!(data->transform_ & Transform::HFlip);
		ipaConfig.minFrameDuration = data->frameDuration().get<std::micro>();
		ipaConfig.maxFrameDuration =
			std::max(data->frameDuration(), data->owner_->maxDuration_).get<std::micro>();
		data->controlsStale_ = true;

		/*
		 * The light carries over to the next stream, and from one lens
		 * to another, as bright as each records it. The colour
		 * temperature only from another: a lens picking up where it
		 * left off has its own gains to start from.
		 */
		const ExynosBECoreCameraData *owner = data->owner_;
		const ExynosBECoreCameraData *last = owner->sceneLens_;
		if (last) {
			ipaConfig.exposure = owner->sceneExposure_ *
					     last->sensitivity_ / data->sensitivity_;
			if (last != data)
				ipaConfig.colourTemperature = owner->sceneTemperature_;
		}

		ret = data->sensor_->sensorInfo(&ipaConfig.sensorInfo);
		if (ret)
			return ret;

		/* What ScalerCrop can cover in this mode: what the sensor reads */
		data->properties_.set(properties::ScalerCropMaximum,
				      ipaConfig.sensorInfo.analogCrop);

		ipaConfig.sensorControls = data->sensor_->controls();

		/*
		 * The actuator's controls, sent with every configuration and
		 * never kept across one: configure() resets the control
		 * serializer, and a map the IPA held from before that has
		 * dangling ControlIds. Handing over the map rather than a range
		 * is what lets the IPA build a ControlList the actuator will
		 * accept.
		 */
		CameraLens *lens = data->sensor_->focusLens();
		if (lens)
			ipaConfig.lensControls = lens->controls();

		/*
		 * The crop the chain is taken from, asked of the driver rather
		 * than derived here: the processed node reports the rectangle
		 * it is programmed with through the selection API, and one of
		 * the IPA's tuning trees is keyed on its ratio to the chain.
		 * A node that does not answer leaves the rectangle empty and
		 * the IPA falls back to a ratio of 1.
		 */
		/*
		 * Only the back end has a crop to report, and only its tuning
		 * trees are keyed on one.  A raw configuration leaves the
		 * rectangle empty, which is the same fallback a node that does
		 * not answer produces.
		 */
		ipaConfig.chain = outputFormat.size;
		if (!data->rawActive_ &&
		    dev->getSelection(V4L2_SEL_TGT_CROP, &ipaConfig.crop))
			LOG(ExynosBECore, Warning)
				<< "The processed node does not report its crop;"
				   " the noise reducer will meter as unscaled";

		ret = data->ipa_->configure(ipaConfig, &data->ipaControls_);
		if (ret)
			return ret;

		data->updateControls();

		V4L2DeviceFormat statsFormat;
		statsFormat.fourcc = V4L2PixelFormat(V4L2_META_FMT_ISPFE_STATS);
		ret = data->stats_->setFormat(&statsFormat);
		if (ret)
			return ret;

		V4L2DeviceFormat frontFormat;
		frontFormat.fourcc = V4L2PixelFormat(V4L2_META_FMT_ISPFE_PARAMS);
		ret = data->frontParams_->setFormat(&frontFormat);
		if (ret)
			return ret;

		if (!data->rawActive_) {
			V4L2DeviceFormat paramsFormat;
			paramsFormat.fourcc =
				V4L2PixelFormat(V4L2_META_FMT_BECORE_PARAMS);
			ret = data->params_->setFormat(&paramsFormat);
			if (ret)
				return ret;
		}
	}

	LOG(ExynosBECore, Info)
		<< "Configured the " << (data->rawActive_ ? "raw" : "processed")
		<< " path at " << cfg.toString() << " from " << data->sensor_->id()
		<< " in its " << data->mode_->size << " mode, "
		<< utils::Duration(1.0s) / data->frameDuration() << " fps";

	return 0;
}

int PipelineHandlerExynosBECore::configure(Camera *camera,
					   CameraConfiguration *config)
{
	ExynosBECoreCameraData *data = cameraData(camera);
	auto *exynosConfig = static_cast<ExynosBECoreCameraConfiguration *>(config);
	StreamConfiguration &cfg = config->at(0);

	if (otherCameraRunning(camera))
		return -EBUSY;

	data->rawActive_ = exynosConfig->raw();
	data->streamSize_ = cfg.size;
	/* The rate of the last stream is not this one's */
	data->minDuration_ = kDefaultFrameDuration;
	data->maxDuration_ = kDefaultFrameDuration;
	data->transform_ = exynosConfig->combinedTransform_;

	/*
	 * The other lenses are read the way up the widest settled on, so the
	 * view does not turn as they take over. One that cannot be is not used.
	 */
	for (const auto &lens : data->ownedLenses_) {
		Orientation orientation = config->orientation;

		lens->rawActive_ = data->rawActive_;
		lens->transform_ = lens->sensor_->computeTransform(&orientation);
		lens->usable_ = orientation == config->orientation;
		if (!lens->usable_)
			LOG(ExynosBECore, Warning)
				<< lens->sensor_->id() << " cannot be read "
				<< config->orientation << "; it is left out";
	}

	if (!data->lenses_.empty())
		data->placeLenses();

	data->setActive(data->lensFor(data->zoom_));

	int ret = configureLens(data->active_, cfg);
	if (ret)
		return ret;

	if (!data->lenses_.empty()) {
		data->properties_.set(properties::ScalerCropMaximum, data->field_);
		data->updateControls();
	}

	cfg.setStream(data->activeStream());

	return 0;
}

/* -----------------------------------------------------------------------------
 * Buffers and streaming
 */

int PipelineHandlerExynosBECore::exportFrameBuffers(Camera *camera,
						    [[maybe_unused]] Stream *stream,
						    std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	ExynosBECoreCameraData *data = cameraData(camera)->active_;
	unsigned int count = data->activeStream()->configuration().bufferCount;

	return data->activeDevice()->exportBuffers(count, buffers);
}

int PipelineHandlerExynosBECore::start(Camera *camera,
				       const ControlList *controls)
{
	ExynosBECoreCameraData *owner = cameraData(camera);

	if (otherCameraRunning(camera))
		return -EBUSY;

	if (controls) {
		if (!owner->lenses_.empty())
			owner->keepControls(*controls);
		owner->setFrameLimits(*controls);
	}

	/*
	 * A crop to start at may call for another lens than configure() chose,
	 * and a frame rate for another lens or another mode of its sensor.
	 */
	const auto crop = controls ? controls->get(controls::ScalerCrop) : std::nullopt;
	if (crop && !owner->lenses_.empty())
		owner->zoom_ = owner->alignCrop(*crop);

	const StreamConfiguration &cfg = owner->activeStream()->configuration();
	ExynosBECoreCameraData *lens = owner->lensFor(owner->zoom_);
	if (controls && (lens != owner->active_ || lens->configuredFor_ != owner->minDuration_)) {
		int ret = configureLens(lens, cfg);
		if (ret)
			return ret;

		owner->setActive(lens);
	}

	/* The frame rate decides which lenses there are to zoom across */
	if (!owner->lenses_.empty())
		owner->updateControls();

	int ret = openActuators(owner);
	if (ret)
		return ret;

	ret = startLens(owner->active_);
	if (ret) {
		closeActuators(owner);
		return ret;
	}

	activeCamera_ = camera;

	return 0;
}

/*
 * The focus actuators are powered while their devices are open, so they are
 * open only while the camera streams. All of a camera's are: opening one takes
 * its driver tens of milliseconds, which a switch between lenses would show.
 */
int PipelineHandlerExynosBECore::openActuators(ExynosBECoreCameraData *owner)
{
	std::vector<ExynosBECoreCameraData *> lenses = owner->lenses_;
	if (lenses.empty())
		lenses.push_back(owner);

	for (ExynosBECoreCameraData *data : lenses) {
		CameraLens *actuator = data->sensor_->focusLens();
		if (!actuator)
			continue;

		int ret = actuator->open();
		if (ret) {
			closeActuators(owner);
			return ret;
		}
	}

	return 0;
}

void PipelineHandlerExynosBECore::closeActuators(ExynosBECoreCameraData *owner)
{
	std::vector<ExynosBECoreCameraData *> lenses = owner->lenses_;
	if (lenses.empty())
		lenses.push_back(owner);

	for (ExynosBECoreCameraData *data : lenses) {
		CameraLens *actuator = data->sensor_->focusLens();
		if (actuator)
			actuator->close();
	}
}

int PipelineHandlerExynosBECore::startLens(ExynosBECoreCameraData *data)
{
	V4L2VideoDevice *dev = data->activeDevice();
	unsigned int count = data->activeStream()->configuration().bufferCount;
	int ret;

	/* The back end clocks itself to finish each frame before the next */
	if (!data->rawActive_ && dev->setFrameDuration(data->frameDuration()))
		LOG(ExynosBECore, Debug) << "The back end takes no frame rate";

	if (data->warping_) {
		/* One frame in each buffer the application has, and two at the GDC */
		data->warpBuffers_.clear();
		data->availableWarp_.clear();
		ret = dev->allocateBuffers(count + 2, &data->warpBuffers_);
		if (ret < 0)
			return ret;

		for (const std::unique_ptr<FrameBuffer> &buffer : data->warpBuffers_)
			data->availableWarp_.push_back(buffer.get());

		ret = data->gdc_->start();
		if (ret) {
			stopWarp(data);
			dev->releaseBuffers();
			return ret;
		}

		warpLens_ = data;
	} else {
		ret = dev->importBuffers(count);
		if (ret)
			return ret;
	}

	/*
	 * The front end runs for **both** paths, and only the back end's own
	 * parameters are skipped for a raw stream.
	 *
	 * It used to skip all of this, which left a raw stream with no
	 * statistics, no IPA and -- because the frame-start signal is what
	 * drives DelayedControls -- nothing writing the sensor at all. A raw
	 * capture then ran at whatever exposure the sensor was last left at,
	 * which from cold is every pixel clipped [HW 2026-09-04]. The receiver
	 * meters the frame it is writing, above everything the pixel pipeline
	 * does, so the statistics are as valid there as here.
	 */
	{
		/*
		 * Sized by the request cap rather than by the stream's buffer
		 * count: what consumes one is a request in flight, and the
		 * application chooses its own buffer count -- it imports its
		 * own dma-bufs and may have more of them than this handler
		 * ever offered. The spares are for a frame whose image is
		 * delivered before its parameters are: they come back through
		 * nodes of their own, and the application may have queued the
		 * next request by then.
		 */
		ret = data->allocateParamsBuffers(kMaxQueuedRequests +
						  kSpareParamsBuffers);
		if (ret) {
			stopWarp(data);
			dev->releaseBuffers();
			return ret;
		}

		ret = data->allocateStatsBuffers(count);
		if (ret) {
			data->freeParamsBuffers();
			stopWarp(data);
			dev->releaseBuffers();
			return ret;
		}

		ret = data->ipa_->start();
		if (ret) {
			data->freeStatsBuffers();
			data->freeParamsBuffers();
			stopWarp(data);
			dev->releaseBuffers();
			return ret;
		}

		data->delayedCtrls_->reset();
		data->statsFrameByTimestamp_.clear();
		data->imageFrameByTimestamp_.clear();
		data->statsFrameOffset_.reset();
		data->receiver_->setFrameStartEnabled(true);

		ret = data->rawActive_ ? 0 : data->params_->streamOn();
		if (!ret)
			ret = data->frontParams_->streamOn();
		if (!ret)
			ret = data->stats_->streamOn();
		if (ret) {
			data->receiver_->setFrameStartEnabled(false);
			data->frontParams_->streamOff();
			if (!data->rawActive_)
				data->params_->streamOff();
			data->ipa_->stop();
			data->freeStatsBuffers();
			data->freeParamsBuffers();
			stopWarp(data);
			dev->releaseBuffers();
			return ret;
		}

		/*
		 * The statistics node has no request of its own: its buffers go
		 * round on their own, queued here and re-queued as they come
		 * back, because a frame produces statistics whether or not
		 * anything asked for them.
		 */
		for (const std::unique_ptr<FrameBuffer> &buffer : data->statsBuffers_)
			data->stats_->queueBuffer(buffer.get());
	}

	ret = dev->streamOn();
	if (ret) {
		data->stats_->streamOff();
		data->frontParams_->streamOff();
		if (!data->rawActive_)
			data->params_->streamOff();
		data->receiver_->setFrameStartEnabled(false);
		data->ipa_->stop();
		data->freeStatsBuffers();
		data->freeParamsBuffers();
		stopWarp(data);
		dev->releaseBuffers();
		return ret;
	}

	return 0;
}

void PipelineHandlerExynosBECore::stopDevice(Camera *camera)
{
	ExynosBECoreCameraData *owner = cameraData(camera);

	activeCamera_ = nullptr;
	owner->switchTo_ = nullptr;

	stopLens(owner->active_);
	closeActuators(owner);

	/* Requests held for a switch never reached a device */
	while (!owner->waiting_.empty()) {
		cancelRequest(owner->waiting_.front());
		owner->waiting_.pop_front();
	}
}

void PipelineHandlerExynosBECore::stopLens(ExynosBECoreCameraData *data)
{
	V4L2VideoDevice *dev = data->activeDevice();

	/*
	 * The IPA first: stopping it delivers the parameters it had already
	 * computed, and paramsComputed() queues buffers with them. The devices
	 * have to be there to take those, and to give them back below.
	 */
	data->receiver_->setFrameStartEnabled(false);
	data->ipa_->stop();

	dev->streamOff();
	stopWarp(data);

	data->stats_->streamOff();
	data->frontParams_->streamOff();
	if (!data->rawActive_)
		data->params_->streamOff();
	data->freeStatsBuffers();
	data->freeParamsBuffers();

	/*
	 * Anything still tracked never reached the driver, so streamOff() above
	 * did not cancel it: queueRequestDevice() records the frame and asks
	 * the IPA for parameters, and the image buffer is only queued later
	 * from paramsComputed().  A request whose round trip had not come back
	 * has nothing in the video device to be cancelled, nothing else will
	 * ever complete it, and PipelineHandler::stop() asserts that the
	 * camera's queue is empty -- so dropping the bookkeeping on its own
	 * aborts the process.  Anything the driver did complete is already out
	 * of frames_, so this cancels exactly the ones nobody else will.
	 */
	while (!data->frames_.empty()) {
		auto it = data->frames_.begin();

		/*
		 * A frame held for statistics that are no longer coming has its
		 * picture, complete and back from the driver: only its metadata
		 * stops here, so it is completed rather than cancelled.
		 */
		if (it->second.imageDone) {
			data->completeFrame(it);
			continue;
		}

		Request *request = it->second.request;

		data->releaseFrame(request);

		for (const auto &[stream, buffer] : request->buffers()) {
			buffer->_d()->cancel();
			completeBuffer(request, buffer);
		}

		completeRequest(request);
	}

	dev->releaseBuffers();
	data->availableWarp_.clear();
	data->warpBuffers_.clear();
}

/* Stop the GDC, which hands back what it holds, cancelled */
void PipelineHandlerExynosBECore::stopWarp(ExynosBECoreCameraData *data)
{
	if (warpLens_ != data)
		return;

	gdc_->stop();
	warpLens_ = nullptr;
}

int PipelineHandlerExynosBECore::queueRequestDevice(Camera *camera,
						    Request *request)
{
	ExynosBECoreCameraData *owner = cameraData(camera);

	if (owner->lenses_.empty())
		return queueFrame(owner, request);

	owner->waiting_.push_back(request);
	processWaiting(owner);

	return 0;
}

/*
 * Hand held requests on to the lens in use, in order, until one calls for
 * another lens. That one waits, with all behind it, for the lens in use to
 * finish what it has, and switchLens() to change over.
 */
void PipelineHandlerExynosBECore::processWaiting(ExynosBECoreCameraData *owner)
{
	while (!owner->waiting_.empty() && !owner->switchTo_) {
		Request *request = owner->waiting_.front();
		const auto crop = request->controls().get(controls::ScalerCrop);
		const Rectangle zoom = crop ? owner->alignCrop(*crop) : owner->zoom_;

		owner->setFrameLimits(request->controls());

		/* Another lens, or another mode of this one's sensor */
		ExynosBECoreCameraData *lens = owner->lensFor(zoom);
		if (lens != owner->active_ ||
		    (lens->configuredFor_ != owner->minDuration_ &&
		     lens->modeFor(owner->activeStream()->configuration().size) != lens->mode_)) {
			owner->switchTo_ = lens;
			if (owner->active_->frames_.empty())
				switchLens(owner);
			return;
		}

		owner->waiting_.pop_front();
		owner->zoom_ = zoom;
		owner->keepControls(request->controls());

		if (queueFrame(lens, request))
			cancelRequest(request);
	}
}

void PipelineHandlerExynosBECore::switchLens(ExynosBECoreCameraData *owner)
{
	ExynosBECoreCameraData *from = owner->active_;
	ExynosBECoreCameraData *to = owner->switchTo_;

	if (!to || !from->frames_.empty())
		return;

	const StreamConfiguration &cfg = owner->activeStream()->configuration();

	LOG(ExynosBECore, Debug)
		<< "Switching from " << from->sensor_->id()
		<< " to " << to->sensor_->id();

	stopLens(from);

	int ret = configureLens(to, cfg);
	if (!ret)
		ret = startLens(to);
	if (ret) {
		LOG(ExynosBECore, Error)
			<< "Cannot switch to " << to->sensor_->id() << ": " << ret;

		/* Carry on with the lens that worked, and leave this one out */
		to->usable_ = false;
		to = from;
		ret = configureLens(to, cfg);
		if (!ret)
			ret = startLens(to);
	}

	owner->switchTo_ = nullptr;
	owner->setActive(to);

	if (ret) {
		while (!owner->waiting_.empty()) {
			cancelRequest(owner->waiting_.front());
			owner->waiting_.pop_front();
		}
		return;
	}

	processWaiting(owner);
}

int PipelineHandlerExynosBECore::queueFrame(ExynosBECoreCameraData *data,
					    Request *request)
{
	FrameBuffer *buffer = request->findBuffer(data->activeStream());

	if (!buffer) {
		LOG(ExynosBECore, Error)
			<< "Request has no buffer for the configured stream";
		return -ENOENT;
	}

	if ((!data->rawActive_ && data->availableParams_.empty()) ||
	    data->availableFrontParams_.empty()) {
		/*
		 * Say how the pools got empty, because "none free" does not
		 * distinguish the three ways it can happen and they want
		 * different fixes.  `frames_` is what this handler thinks is in
		 * flight: at kMaxQueuedRequests the core is simply keeping us
		 * full and the pools are the wrong size; above it, requests are
		 * completing without releasing, so the cap is not bounding what
		 * holds a buffer; well below it, the buffers were lost by a
		 * path that took them and neither queued nor returned them.
		 */
		LOG(ExynosBECore, Error)
			<< "No parameters buffer is free: becore "
			<< data->availableParams_.size() << "/"
			<< data->paramsBuffers_.size() << ", ispfe "
			<< data->availableFrontParams_.size() << "/"
			<< data->frontParamsBuffers_.size() << ", "
			<< data->frames_.size() << " frames in flight, cap "
			<< kMaxQueuedRequests;
		return -ENOBUFS;
	}

	FrameBuffer *params = nullptr;
	if (!data->rawActive_) {
		params = data->availableParams_.back();
		data->availableParams_.pop_back();
	}
	FrameBuffer *frontParams = data->availableFrontParams_.back();
	data->availableFrontParams_.pop_back();

	unsigned int frame = data->frame_++;
	data->frames_[frame] = { request, params, frontParams, buffer };
	data->frames_[frame].crop = data->owner_->lenses_.empty()
				  ? Rectangle(data->sensor_->resolution())
				  : data->toSensor(data->owner_->zoom_);

	/*
	 * What the application asked for on this request, before anything
	 * composes the parameters that carry it.
	 */
	if (data->owner_->lenses_.empty()) {
		data->ipa_->queueRequest(frame, request->controls());
	} else {
		/*
		 * Every request of a camera of several lenses says where its
		 * view is, and the first to a lens since it was configured what
		 * the application set before -- the request's own wins.
		 */
		ControlList controls = request->controls();
		if (data->controlsStale_) {
			controls.merge(data->owner_->appControls_);
			data->controlsStale_ = false;
		}
		controls.set(controls::ScalerCrop, data->toSensor(data->owner_->zoom_));
		data->ipa_->queueRequest(frame, controls);
	}

	/*
	 * Asynchronous: the buffers are queued from paramsComputed(), so that
	 * the parameters reach the driver before the frame that consumes them.
	 */
	/*
	 * The back-end cookie is meaningless for a raw stream and the IPA does
	 * not read it: it was told at configure() that this stream has no back
	 * end, and skips the algorithms whose block would have gone there.
	 */
	data->ipa_->fillParams(frame, params ? params->cookie() : 0,
			       frontParams->cookie());

	return 0;
}

int ExynosBECoreCameraData::allocateParamsBuffers(unsigned int count)
{
	/* A raw stream has no back end, so it has no block to put in one. */
	int ret = rawActive_ ? 0 : params_->allocateBuffers(count, &paramsBuffers_);
	if (ret < 0)
		return ret;

	ret = frontParams_->allocateBuffers(count, &frontParamsBuffers_);
	if (ret < 0) {
		params_->releaseBuffers();
		paramsBuffers_.clear();
		return ret;
	}

	std::vector<IPABuffer> ipaBuffers;
	for (auto [i, buffer] : utils::enumerate(paramsBuffers_)) {
		std::span<const FrameBuffer::Plane> planes = buffer->planes();

		buffer->setCookie(i);
		ipaBuffers.emplace_back(buffer->cookie(),
					std::vector<FrameBuffer::Plane>{
						planes.begin(), planes.end() });
		availableParams_.push_back(buffer.get());
	}

	for (auto [i, buffer] : utils::enumerate(frontParamsBuffers_)) {
		std::span<const FrameBuffer::Plane> planes = buffer->planes();

		buffer->setCookie(i + frontParamsCookieBase);
		ipaBuffers.emplace_back(buffer->cookie(),
					std::vector<FrameBuffer::Plane>{
						planes.begin(), planes.end() });
		availableFrontParams_.push_back(buffer.get());
	}

	ipa_->mapBuffers(ipaBuffers, false);

	return 0;
}

int ExynosBECoreCameraData::allocateStatsBuffers(unsigned int count)
{
	int ret = stats_->allocateBuffers(count, &statsBuffers_);
	if (ret < 0)
		return ret;

	std::vector<IPABuffer> ipaBuffers;
	for (auto [i, buffer] : utils::enumerate(statsBuffers_)) {
		std::span<const FrameBuffer::Plane> planes = buffer->planes();

		/* Distinct from the parameters buffers', which start at zero. */
		buffer->setCookie(i + statsCookieBase);
		ipaBuffers.emplace_back(buffer->cookie(),
					std::vector<FrameBuffer::Plane>{
						planes.begin(), planes.end() });
	}

	ipa_->mapBuffers(ipaBuffers, true);

	return 0;
}

void ExynosBECoreCameraData::freeStatsBuffers()
{
	std::vector<IPABuffer> ipaBuffers;
	for (const std::unique_ptr<FrameBuffer> &buffer : statsBuffers_) {
		std::span<const FrameBuffer::Plane> planes = buffer->planes();

		ipaBuffers.emplace_back(buffer->cookie(),
					std::vector<FrameBuffer::Plane>{
						planes.begin(), planes.end() });
	}

	ipa_->unmapBuffers(ipaBuffers);

	statsBuffers_.clear();
	stats_->releaseBuffers();
}

void ExynosBECoreCameraData::freeParamsBuffers()
{
	std::vector<IPABuffer> ipaBuffers;
	for (const auto *pool : { &paramsBuffers_, &frontParamsBuffers_ }) {
		for (const std::unique_ptr<FrameBuffer> &buffer : *pool) {
			std::span<const FrameBuffer::Plane> planes = buffer->planes();

			ipaBuffers.emplace_back(buffer->cookie(),
						std::vector<FrameBuffer::Plane>{
							planes.begin(), planes.end() });
		}
	}

	ipa_->unmapBuffers(ipaBuffers);

	availableParams_.clear();
	paramsBuffers_.clear();
	params_->releaseBuffers();
	availableFrontParams_.clear();
	frontParamsBuffers_.clear();
	frontParams_->releaseBuffers();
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
	dm.add(kFrontParamsName);

	std::shared_ptr<MediaDevice> media = acquireMediaDevice(enumerator, dm);
	if (!media)
		return false;

	/* The GDC corrects lens distortion where a lens describes it */
	gdc_ = ConverterExynosGDC::create(enumerator);
	if (gdc_) {
		gdc_->inputBufferReady.connect(this, [this](FrameBuffer *buffer) {
			if (warpLens_)
				warpLens_->warpBufferReleased(buffer);
		});
		gdc_->outputBufferReady.connect(this, [this](FrameBuffer *buffer) {
			if (warpLens_)
				warpLens_->warpOutputReady(buffer);
		});
	}

	std::vector<MediaEntity *> sensors =
		media->locateEntities(MEDIA_ENT_F_CAM_SENSOR);
	if (sensors.empty()) {
		LOG(ExynosBECore, Error) << "No sensor in the graph";
		return false;
	}

	/*
	 * A Camera per sensor. They share one receiver and one back end, so
	 * they are alternatives rather than siblings: configure() enables this
	 * camera's sink link and drops the others, and otherCameraRunning() refuses
	 * the second camera so that no configure() ever runs under another
	 * camera's capture.
	 *
	 * A sensor that cannot be set up is skipped rather than failing the
	 * whole device -- one broken module should not cost the others.
	 */
	std::vector<std::unique_ptr<ExynosBECoreCameraData>> cameras;

	for (MediaEntity *sensor : sensors) {
		std::unique_ptr<ExynosBECoreCameraData> data =
			std::make_unique<ExynosBECoreCameraData>(this, media);

		if (data->init(sensor)) {
			LOG(ExynosBECore, Warning)
				<< "Skipping " << sensor->name();
			continue;
		}

		if (data->loadIPA()) {
			LOG(ExynosBECore, Error)
				<< "No matching IPA for " << sensor->name();
			continue;
		}

		data->gdc_ = gdc_.get();
		cameras.push_back(std::move(data));
	}

	groupLenses(cameras);

	for (std::unique_ptr<ExynosBECoreCameraData> &data : cameras) {
		std::set<Stream *> streams{ &data->stream_, &data->rawStream_ };
		const std::string id = data->sensor_->id();
		std::shared_ptr<Camera> camera =
			Camera::create(std::move(data), id, streams);
		registerCamera(std::move(camera));
	}

	return !cameras.empty();
}

/*
 * Make one camera of the sensors the configuration file lists together, in
 * its configuration section, as
 *
 *   pipelines:
 *     exynos-becore:
 *       cameras:
 *         - lenses:
 *             - id: <camera id>
 *               focal_length: <in pixels>
 *               centre: [ <x>, <y> ]
 *               sensitivity: <against the widest>	# optional, 1.0
 *               primary: true			# optional, one lens
 *               distortion: [ <k1>, <k2>, <p1>, <p2>, <k3> ]	# optional
 *             - ...
 *
 * where a lens's centre is the pixel its line of sight -- the direction the
 * lenses share -- falls on: its principal point, moved by however much the
 * lens is tilted against the others. Both are measured on its pixel array as
 * it is read the same way up as the widest lens is unflipped. A lens's
 * sensitivity is how bright it records a scene at one exposure against the
 * widest, which a lens taking over scales the exposure it starts at by. The
 * primary lens's view is ScalerCrop's default, which is what an application
 * calls no zoom; the widest's is, if none is named. A lens's distortion is
 * the OpenCV model's coefficients, in its focal length about its centre, and
 * the GDC corrects frames taken through it where there is one. The widest lens becomes
 * the camera, under its own id, and the others are no longer cameras
 * of their own.
 */
void PipelineHandlerExynosBECore::groupLenses(
	std::vector<std::unique_ptr<ExynosBECoreCameraData>> &cameras)
{
	const GlobalConfiguration &configuration =
		cameraManager()->_d()->configuration();
	const ValueNode &groups =
		configuration.configuration()["pipelines"]["exynos-becore"]["cameras"];

	for (const ValueNode &group : groups.asList()) {
		std::vector<std::unique_ptr<ExynosBECoreCameraData>> lenses;
		const ExynosBECoreCameraData *primary = nullptr;
		std::size_t position = cameras.size();
		bool valid = true;

		for (const ValueNode &entry : group["lenses"].asList()) {
			const auto id = entry["id"].get<std::string>();
			const auto focalLength = entry["focal_length"].get<double>();
			const auto centre = entry["centre"].get<std::vector<double>>();

			auto it = std::find_if(cameras.begin(), cameras.end(),
					       [&](const auto &camera) {
						       return camera->sensor_->id() == id;
					       });

			if (!id || it == cameras.end() || !focalLength ||
			    *focalLength <= 0.0 || !centre || centre->size() != 2) {
				LOG(ExynosBECore, Error)
					<< "Lens " << id.value_or("without an id")
					<< " is not a camera here, or not described"
					   " by a focal_length and centre";
				valid = false;
				break;
			}

			(*it)->focalLength_ = *focalLength;
			(*it)->centre_[0] = (*centre)[0];
			(*it)->centre_[1] = (*centre)[1];
			(*it)->sensitivity_ = entry["sensitivity"].get<double>(1.0);

			const auto distortion = entry["distortion"].get<std::vector<double>>();
			if (distortion && !distortion->empty() && distortion->size() <= 5) {
				std::array<double, 5> k{};
				std::copy(distortion->begin(), distortion->end(), k.begin());
				(*it)->distortion_ = k;
			} else if (entry["distortion"]) {
				LOG(ExynosBECore, Error)
					<< "Lens " << *id << " has a distortion of "
					   "other than one to five coefficients";
			}
			if (entry["primary"].get<bool>(false))
				primary = it->get();
			position = std::min<std::size_t>(position, it - cameras.begin());
			lenses.push_back(std::move(*it));
			cameras.erase(it);
		}

		if (!valid || lenses.size() < 2) {
			for (auto &lens : lenses)
				cameras.insert(cameras.begin() + position++, std::move(lens));
			continue;
		}

		std::sort(lenses.begin(), lenses.end(),
			  [](const auto &a, const auto &b) {
				  return a->focalLength_ < b->focalLength_;
			  });

		std::unique_ptr<ExynosBECoreCameraData> owner = std::move(lenses.front());
		owner->lenses_.push_back(owner.get());

		for (auto it = std::next(lenses.begin()); it != lenses.end(); ++it) {
			if (it->get() == primary)
				owner->primary_ = it->get();
			(*it)->owner_ = owner.get();
			owner->lenses_.push_back(it->get());
			owner->ownedLenses_.push_back(std::move(*it));
		}

		owner->placeLenses();
		owner->updateControls();

		LOG(ExynosBECore, Info)
			<< owner->sensor_->id() << " reads through "
			<< owner->lenses_.size() << " lenses";

		/* Where the first of its lenses was, so cameras keep their order */
		cameras.insert(cameras.begin() + position, std::move(owner));
	}
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerExynosBECore, "exynos-becore")

} /* namespace libcamera */
