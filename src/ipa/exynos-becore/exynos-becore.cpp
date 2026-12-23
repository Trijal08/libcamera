/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core IPA
 *
 * The first thing that computes anything for this hardware, and now also the
 * only thing that carries a value for it. The driver defaults every one of
 * BE-core's eight block types to an identity, a bypass or the block's own
 * nothing -- ADR 0009's rule that no captured tuning ships in the kernel -- so
 * a frame nobody sends parameters for is correct and flat: linear light, no
 * chroma lattice, no sharpening, no noise reduction.
 *
 * This file is the shell. The values are in `algorithms/`, one per thing the
 * IPA decides, driven from the tuning file's own `algorithms` list by
 * `libipa`'s Module -- so which algorithms run, and in what order, is the
 * tuning file's statement rather than this file's.
 *
 * Two things about this graph do not match the framework's assumptions, and
 * both are stated where they bite rather than worked around:
 *
 * **There are two parameters buffers**, the front end's and the back end's,
 * because there are two parameters nodes on one media device. `Module::Params`
 * is a pair; an algorithm reaches for the end its block lives in.
 *
 * **A frame's statistics arrive long after its parameters were composed.**
 * The two are paired -- a statistics buffer's sequence is the frame it was
 * metered from, and the handler resolves which request that became before
 * calling `processStats()` -- but they are different frames at any one moment:
 * `prepare()` is composing a frame that has not been captured, while
 * `process()` is metering one that was captured several frames ago. So each
 * half of a request's metadata is reported from the side that knows it. What
 * this IPA *decided* is collected after `prepare()`, and what the hardware
 * *measured* is emitted from `process()`.
 */

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <stdint.h>
#include <string.h>
#include <string>
#include <vector>

#include <linux/media/samsung/exynos-becore-config.h>
#include <linux/media/samsung/exynos-ispfe-config.h>
#include <linux/v4l2-controls.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <span>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>
#include <libcamera/framebuffer.h>

#include <libcamera/ipa/exynos-becore_ipa_interface.h>
#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/ipa_module_info.h>

#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/yaml_parser.h"

#include <libipa/camera_sensor_helper.h>

#include "algorithms/algorithm.h"
#include "ipa_context.h"
#include "module.h"
#include "params.h"

namespace libcamera {

using namespace std::literals::chrono_literals;

LOG_DEFINE_CATEGORY(IPAExynosBECore)

namespace ipa::exynos_becore {

/*
 * Deep enough that a frame context outlives the round trip from a request to
 * the statistics that follow it. The graph runs a handful of parameters buffers
 * and the sensor applies a control two frames late, so sixteen is generous by
 * an order of magnitude and costs a few kilobytes.
 */
constexpr unsigned int kMaxFrameContexts = 16;

/* As often as the eye is served by exposure, focus and colour moving */
static constexpr utils::Duration kLoopPeriod = 1.0s / 60;

class IPAExynosBECore : public IPAExynosBECoreInterface, public Module
{
public:
	IPAExynosBECore();

	int init(const IPASettings &settings,
		 const IPACameraSensorInfo &sensorInfo,
		 const ControlInfoMap &sensorControls,
		 bool lensPresent,
		 ControlInfoMap *ipaControls) override;
	int start() override;
	void stop() override;

	int configure(const IPAConfigInfo &configInfo,
		      ControlInfoMap *ipaControls) override;

	void mapBuffers(const std::vector<IPABuffer> &buffers, bool readOnly) override;
	void unmapBuffers(const std::vector<IPABuffer> &buffers) override;

	void queueRequest(uint32_t request, const ControlList &controls) override;
	void fillParams(uint32_t request, uint32_t bufferId,
			uint32_t frontEndBufferId) override;
	void processStats(uint32_t request, uint32_t bufferId,
			  const ControlList &sensorControls) override;

protected:
	std::string logPrefix() const override;

private:
	void describeZoom(const IPACameraSensorInfo &info, bool available);
	void prepareCrop(const IPAFrameContext &frameContext, BECoreParams &params);
	void setControls();
	void reportParams(ControlList &metadata,
			  const Control<std::span<const uint32_t>> &control,
			  const uint8_t *data, size_t bytes);
	int describeSensor(const IPACameraSensorInfo &info,
			   const ControlInfoMap &controls);
	void describeLens(const ControlInfoMap &controls);

	std::map<unsigned int, MappedFrameBuffer> buffers_;

	IPAContext context_;

	/* The last frame prepare() ran for, which is what the statistics get. */
	uint32_t frame_ = 0;
	bool haveFrame_ = false;
	/*
	 * How many statistics buffers this session has been given. The first
	 * few are logged with the flags the front end set, because that is the
	 * only place from which a session's metering can be seen at all -- and
	 * on the raw path it has never been read.
	 */
	bool statsSeen_ = false;
	/*
	 * Whether this stream has a back end at all.  A raw stream does not,
	 * and its block writes go into @scratch_ instead -- see fillParams()
	 * for why they are not simply skipped.
	 */
	bool haveBackEnd_ = true;
	std::vector<uint8_t> scratch_;

	/* What was last written to the sensor, so that nothing is rewritten. */
	int32_t sentExposure_ = 0;
	int32_t sentGainCode_ = 0;
	bool haveSent_ = false;
	int32_t sentFrameLength_ = 0;

	/*
	 * The loops run on every loopInterval_th frame: at a high rate the rest
	 * keep the parameters composed for the one before, of which the crop is
	 * the part an application watches move.
	 */
	unsigned int loopInterval_ = 1;
	std::optional<Rectangle> composedCrop_;
	bool loopFrame(uint32_t request) const { return request % loopInterval_ == 0; }

	/* And to the lens, which is unset until a position has been decided. */
	std::optional<int32_t> sentPosition_;
};

IPAExynosBECore::IPAExynosBECore()
	: context_(kMaxFrameContexts)
{
}

std::string IPAExynosBECore::logPrefix() const
{
	return "exynos-becore";
}

/*
 * The tuning file, which is where the values the kernel no longer carries live.
 *
 * Every block BE-core takes defaults to an identity, a bypass or the block's
 * own nothing in the driver, so what this file holds is the whole difference
 * between a frame that is merely correct and one that looks like a photograph.
 *
 * A missing file is not fatal. `configurationFile()` falls back to
 * `uncalibrated.yaml`, which deliberately lists no algorithms at all, and a
 * camera that reaches it develops through the driver's own defaults: linear
 * light, which looks wrong in a way that says "this camera has no calibration"
 * rather than quietly borrowing another one's.
 */
/*
 * What the sensor can do, which both init() and configure() need: the first so
 * that a camera advertises real control ranges before anything configures it,
 * the second because a mode change moves the line duration under them.
 */
int IPAExynosBECore::describeSensor(const IPACameraSensorInfo &info,
				    const ControlInfoMap &controls)
{
	IPASessionConfiguration &config = context_.configuration;

	auto exposure = controls.find(V4L2_CID_EXPOSURE);
	auto gain = controls.find(V4L2_CID_ANALOGUE_GAIN);
	if (exposure == controls.end() || gain == controls.end()) {
		LOG(IPAExynosBECore, Error)
			<< "The sensor has no exposure or gain control";
		return -EINVAL;
	}

	context_.sensorControls = controls;

	config.sensor.minExposure = exposure->second.min().get<int32_t>();
	config.sensor.maxExposure = exposure->second.max().get<int32_t>();
	config.sensor.defExposure = exposure->second.def().get<int32_t>();
	config.sensor.minGainCode = gain->second.min().get<int32_t>();
	config.sensor.maxGainCode = gain->second.max().get<int32_t>();
	config.sensor.defGainCode = gain->second.def().get<int32_t>();

	/*
	 * Exposure reaches this IPA in lines, and both the controls it
	 * advertises and the brightness value that indexes the colour table
	 * want seconds. The sensor's own timing is the conversion, and it is a
	 * property of the mode rather than of the frame: this readout runs at a
	 * fixed line length, so the two extents are equal and either would do.
	 */
	config.sensor.lineDuration = info.pixelRate
				   ? info.minLineLength * 1.0s / info.pixelRate
				   : 0.0s;

	/*
	 * The blanking the sensor starts with goes with the longest exposure it
	 * then allows, and what separates the two holds at any blanking.
	 */
	auto vblank = controls.find(V4L2_CID_VBLANK);
	config.sensor.height = info.outputSize.height;
	config.sensor.minFrameLength = info.minFrameLength;
	config.sensor.maxFrameLength = info.maxFrameLength;
	config.sensor.exposureMargin =
		vblank == controls.end() ? 0 :
		config.sensor.height + vblank->second.def().get<int32_t>() -
		config.sensor.maxExposure;

	if (info.minLineLength != info.maxLineLength)
		LOG(IPAExynosBECore, Warning)
			<< "The line length varies over " << info.minLineLength
			<< ".." << info.maxLineLength
			<< "; the brightness value assumes the shortest";

	return 0;
}

/*
 * The focus actuator's range, from the map this configuration carried.
 *
 * The map is kept as well as read, because a ControlList sent to the actuator
 * has to be built over it -- and **it is kept only until the next
 * configuration**: configure() resets the control serializer, which destroys
 * the ControlIds behind every map received before it. This is called from
 * configure() for that reason and no other.
 *
 * An empty map is a camera with no lens, and so is a lens whose subdev failed
 * to initialise, because libcamera drops the CameraLens rather than keeping a
 * broken one. Both leave autofocus unavailable, which is the state it refuses
 * to run in.
 */
void IPAExynosBECore::describeLens(const ControlInfoMap &controls)
{
	IPASessionConfiguration &config = context_.configuration;

	context_.lensControls = controls;

	auto focus = controls.find(V4L2_CID_FOCUS_ABSOLUTE);
	if (focus == controls.end()) {
		if (config.af.available)
			LOG(IPAExynosBECore, Warning)
				<< "The lens has no focus control";
		config.af.available = false;
		return;
	}

	config.af.available = true;
	config.af.minPosition = focus->second.min().get<int32_t>();
	config.af.maxPosition = focus->second.max().get<int32_t>();
	config.af.defPosition = focus->second.def().get<int32_t>();
}

int IPAExynosBECore::init(const IPASettings &settings,
			  const IPACameraSensorInfo &sensorInfo,
			  const ControlInfoMap &sensorControls,
			  bool lensPresent,
			  ControlInfoMap *ipaControls)
{
	/*
	 * The algorithms register what they take as they are constructed, so
	 * this is filled by createAlgorithms() below and published on every
	 * path out -- including the ones that build no algorithms at all, where
	 * an empty map is the honest answer rather than a stale one.
	 */
	auto publish = [&] { *ipaControls = ControlInfoMap(ControlInfoMap::Map(context_.ctrlMap),
							   controls::controls); };

	context_.camHelper =
		CameraSensorHelperFactoryBase::create(settings.sensorModel);
	if (!context_.camHelper) {
		LOG(IPAExynosBECore, Error)
			<< "No gain law for sensor " << settings.sensorModel;
		return -ENODEV;
	}

	int sensor = describeSensor(sensorInfo, sensorControls);
	if (sensor)
		return sensor;
	describeZoom(sensorInfo, true);

	/*
	 * Before the algorithms are constructed, because whether autofocus
	 * exists at all decides what it registers and an application can list
	 * a camera's controls before it configures anything. The range behind
	 * it is a configuration's; see describeLens().
	 */
	context_.configuration.af = {};
	context_.configuration.af.available = lensPresent;

	if (settings.configurationFile.empty()) {
		LOG(IPAExynosBECore, Warning)
			<< "No tuning file; the picture will render linear";
		publish();
		return 0;
	}

	File file(settings.configurationFile);
	if (!file.open(File::OpenModeFlag::ReadOnly)) {
		int ret = file.error();
		LOG(IPAExynosBECore, Error)
			<< "Failed to open tuning file "
			<< settings.configurationFile << ": " << strerror(-ret);
		return ret;
	}

	std::unique_ptr<ValueNode> data = YamlParser::parse(file);
	if (!data)
		return -EINVAL;

	unsigned int version = (*data)["version"].get<uint32_t>(0);
	if (version != 1) {
		LOG(IPAExynosBECore, Error)
			<< "Tuning file " << settings.configurationFile
			<< " is version " << version << ", not 1";
		return -EINVAL;
	}

	if (!data->contains("algorithms")) {
		LOG(IPAExynosBECore, Warning)
			<< "Tuning file " << settings.configurationFile
			<< " lists no algorithms; nothing will be corrected";
		publish();
		return 0;
	}

	int ret = createAlgorithms(context_, (*data)["algorithms"]);
	publish();

	return ret;
}

int IPAExynosBECore::start()
{
	context_.frameContexts.clear();
	haveFrame_ = false;
	haveSent_ = false;
	statsSeen_ = false;
	sentPosition_.reset();

	return 0;
}

void IPAExynosBECore::stop()
{
	context_.frameContexts.clear();
}

int IPAExynosBECore::configure(const IPAConfigInfo &configInfo,
			       ControlInfoMap *ipaControls)
{
	IPASessionConfiguration &config = context_.configuration;

	context_.frameContexts.clear();
	context_.activeState = {};
	haveFrame_ = false;
	haveBackEnd_ = !configInfo.raw;

	int sensor = describeSensor(configInfo.sensorInfo,
				    configInfo.sensorControls);
	if (sensor)
		return sensor;

	describeLens(configInfo.lensControls);

	describeZoom(configInfo.sensorInfo, configInfo.zoom);

	/*
	 * The back end's geometry, and the ratio one tuning tree is keyed on.
	 * The crop is the driver's own answer rather than this side's guess --
	 * the processed node reports it through the selection API -- so a
	 * change of policy there reaches the tree without anything here
	 * knowing the policy.
	 *
	 * A zero either way means the handler could not read it, and a ratio of
	 * 1 then puts the tree at its bottom node, which is where a full-size
	 * chain sits anyway.
	 */
	config.chain.crop = configInfo.crop;
	config.chain.size = configInfo.chain;
	config.chain.scalerRatio =
		configInfo.crop.width && configInfo.chain.width
			? static_cast<double>(configInfo.crop.width) /
				  configInfo.chain.width
			: 1.0;

	LOG(IPAExynosBECore, Info)
		<< "Exposure " << config.sensor.minExposure << ".."
		<< config.sensor.maxExposure << ", analogue gain "
		<< config.sensor.minGainCode << ".." << config.sensor.maxGainCode
		<< ", line " << config.sensor.lineDuration.get<std::micro>()
		<< " us; chain " << configInfo.chain << " from crop "
		<< configInfo.crop << ", scaler ratio "
		<< config.chain.scalerRatio
		<< (config.af.available ? "; focus " : "; fixed focus")
		<< (config.af.available
			    ? std::to_string(config.af.minPosition) + ".." +
				      std::to_string(config.af.maxPosition)
			    : std::string());

	loopInterval_ = std::max<unsigned int>(
		1, std::lround(kLoopPeriod / (configInfo.minFrameDuration * 1.0us)));
	composedCrop_.reset();

	for (const auto &a : algorithms()) {
		Algorithm *algo = static_cast<Algorithm *>(a.get());

		int ret = algo->configure(context_, configInfo);
		if (ret)
			return ret;
	}

	/*
	 * Republished, because most of these only become real here: an
	 * exposure range is the sensor's, and the sensor is not known until a
	 * configuration names it.
	 */
	*ipaControls = ControlInfoMap(ControlInfoMap::Map(context_.ctrlMap),
				      controls::controls);

	return 0;
}

void IPAExynosBECore::mapBuffers(const std::vector<IPABuffer> &buffers,
				 bool readOnly)
{
	for (const IPABuffer &buffer : buffers) {
		const FrameBuffer fb(buffer.planes);
		buffers_.emplace(
			buffer.id,
			MappedFrameBuffer(&fb, readOnly ? MappedFrameBuffer::MapFlag::Read
							: MappedFrameBuffer::MapFlag::ReadWrite));
	}
}

void IPAExynosBECore::unmapBuffers(const std::vector<IPABuffer> &buffers)
{
	for (const IPABuffer &buffer : buffers)
		buffers_.erase(buffer.id);
}

/*
 * The frame an application just asked for, and what it asked for on it.
 *
 * This is where a frame context begins, so that a control set on a request
 * reaches the algorithms before they compose that request's parameters.
 */
void IPAExynosBECore::queueRequest(uint32_t request, const ControlList &controls)
{
	IPAFrameContext &frameContext = context_.frameContexts.alloc(request);

	/* A crop outside the image the sensor reads out keeps the part inside */
	const auto &scalerCrop = controls.get(controls::ScalerCrop);
	if (scalerCrop && context_.ctrlMap.count(&controls::ScalerCrop)) {
		const Rectangle crop =
			scalerCrop->boundedTo(context_.configuration.zoom.analogCrop);

		if (!crop.isNull())
			context_.activeState.zoom.scalerCrop = crop;
	}
	frameContext.zoom.scalerCrop = context_.activeState.zoom.scalerCrop;

	for (const auto &a : algorithms()) {
		Algorithm *algo = static_cast<Algorithm *>(a.get());

		algo->queueRequest(context_, request, frameContext, controls);
	}
}

/*
 * A parameters buffer, reported as metadata.
 *
 * As **words**, because a serialised control value carries its element count
 * in a `uint16_t`: an array longer than 65,535 elements is truncated crossing
 * the IPC and every later entry in the list then reads at the wrong offset, so
 * the whole frame's metadata is dropped rather than one control. The frame
 * that carries every block is the first of a session -- nothing has been sent
 * for it to be a delta against -- and that is 71,832 bytes here, which as
 * bytes would be past the limit and as words is 17,958 elements.
 *
 * The buffer is a header of two `__u32` followed by blocks the uapi declares
 * `aligned(8)`, so its length is always a multiple of four; the check is here
 * because a layout change that broke that would otherwise report a buffer one
 * to three bytes short.
 */
void IPAExynosBECore::reportParams(ControlList &metadata,
				   const Control<std::span<const uint32_t>> &control,
				   const uint8_t *data, size_t bytes)
{
	constexpr size_t kMaxElements = 65535;

	if (bytes % sizeof(uint32_t)) {
		LOG(IPAExynosBECore, Error)
			<< "A parameters buffer of " << bytes
			<< " bytes is not a whole number of words";
		return;
	}
	if (bytes / sizeof(uint32_t) > kMaxElements) {
		LOG(IPAExynosBECore, Error)
			<< "A parameters buffer of " << bytes
			<< " bytes is past what a control can carry";
		return;
	}

	metadata.set(control,
		     std::span<const uint32_t>(reinterpret_cast<const uint32_t *>(data),
					  bytes / sizeof(uint32_t)));
}

/*
 * Digital zoom, down to an eighth of the image: ScalerCrop is given on the
 * pixel array, inside the part of it the sensor reads out in the mode the
 * camera runs in -- the default one until a configuration names another. A
 * stream the back end does not crop, or does not make, offers none.
 */
void IPAExynosBECore::describeZoom(const IPACameraSensorInfo &info, bool available)
{
	auto &zoom = context_.configuration.zoom;

	zoom.analogCrop = info.analogCrop;
	zoom.outputSize = info.outputSize;
	context_.activeState.zoom.scalerCrop = zoom.analogCrop;
	if (!available || zoom.analogCrop.isNull()) {
		context_.ctrlMap.erase(&controls::ScalerCrop);
		return;
	}

	const Rectangle &full = zoom.analogCrop;
	context_.ctrlMap[&controls::ScalerCrop] =
		ControlInfo(Rectangle(full.x, full.y, full.size() / 8), full, full);
}

/*
 * The back end's crop window for a frame's ScalerCrop: the same rectangle,
 * moved from the pixel array into the image the sensor sends, and kept on
 * whole quads of the colour pattern, which is what the driver takes. Sent
 * with every frame, as a window or as the whole image, so the driver never
 * runs on a zoom a request has since undone.
 */
void IPAExynosBECore::prepareCrop(const IPAFrameContext &frameContext,
				  BECoreParams &params)
{
	const auto &zoom = context_.configuration.zoom;
	const Rectangle &crop = frameContext.zoom.scalerCrop;
	auto block = params.block<BECoreBlocks::Crop>();

	if (crop == zoom.analogCrop) {
		block.setEnabled(false);
		return;
	}

	const Rectangle window =
		crop.translatedBy(-zoom.analogCrop.topLeft())
			.scaledBy(zoom.outputSize, zoom.analogCrop.size())
			.boundedTo(Rectangle(zoom.outputSize));
	const unsigned int left = window.x & ~1;
	const unsigned int top = window.y & ~1;

	block.setEnabled(true);
	block->left = left;
	block->top = top;
	block->width = std::max(2U, (window.x + window.width - left) & ~1U);
	block->height = std::max(2U, (window.y + window.height - top) & ~1U);
}

/* The parameters for one frame, and the metadata describing it. */
void IPAExynosBECore::fillParams(uint32_t request, uint32_t bufferId,
				 uint32_t frontEndBufferId)
{
	bool haveBackEnd = haveBackEnd_;
	auto it = haveBackEnd ? buffers_.find(bufferId) : buffers_.end();
	auto front = buffers_.find(frontEndBufferId);

	if (front == buffers_.end() || (haveBackEnd && it == buffers_.end())) {
		LOG(IPAExynosBECore, Error)
			<< "Parameters buffer " << bufferId << " or "
			<< frontEndBufferId << " is not mapped";
		paramsComputed.emit(request, 0, 0);
		return;
	}

	IPAFrameContext &frameContext = context_.frameContexts.get(request);
	frame_ = request;
	haveFrame_ = true;

	/*
	 * Seeded with what this IPA believes the sensor is doing, so that an
	 * algorithm reading it is never reading a zero. processStats() replaces
	 * both with what the frame was actually taken at, when the handler can
	 * say -- and a loop that stepped from a zero would step to the floor.
	 */
	frameContext.sensor.exposure = context_.activeState.agc.exposure;
	frameContext.sensor.gainCode = context_.activeState.agc.gainCode;

	if (haveBackEnd && !loopFrame(request) &&
	    composedCrop_ == frameContext.zoom.scalerCrop) {
		ControlList metadata(controls::controls);
		metadata.set(controls::ScalerCrop, frameContext.zoom.scalerCrop);
		metadataReady.emit(request, metadata, false);
		paramsComputed.emit(request, 0, 0);
		return;
	}

	/*
	 * A raw stream has no back-end buffer to send, and every algorithm
	 * still runs into a scratch one.
	 *
	 * Skipping those algorithms instead was the obvious thing and it is
	 * wrong, because prepare() is where an algorithm *decides*: Ccm
	 * interpolates the frame's colour matrix there and only then writes
	 * its block, and collectMetadata() reports what it decided. Skip the
	 * algorithm and the frame loses the matrix, which is exactly what a
	 * raw capture needs -- a DNG written from a skipped Ccm carries the
	 * identity, and nothing downstream can tell that it is a placeholder.
	 *
	 * So the block writes go somewhere that is thrown away, and every
	 * algorithm keeps working the way it does on the processed path. What
	 * that costs is the arithmetic of blocks nothing will read, which is
	 * a millisecond of tone-mapping grid.
	 */
	/*
	 * The blocks *and* the buffer header they are written after, because
	 * the writer starts at `offsetof(v4l2_isp_params_buffer, data)` and
	 * the driver's own allocation includes it. Sized without it, the tone
	 * mapper's 96 KiB grid runs off the end and libipa aborts the IPA.
	 */
	if (!haveBackEnd && scratch_.empty())
		scratch_.resize(sizeof(struct v4l2_isp_params_buffer) +
				EXYNOS_BECORE_PARAMS_MAX_SIZE);

	BECoreParams backEnd(haveBackEnd ? it->second.planes()[0]
					 : std::span<uint8_t>(scratch_));
	ISPFEParams frontEnd(front->second.planes()[0]);
	ExynosBECoreParams params{ &backEnd, &frontEnd };

	for (const auto &algo : algorithms())
		algo->prepare(context_, request, frameContext, &params);
	prepareCrop(frameContext, backEnd);

	/*
	 * Collected here rather than in process(), because this is the frame
	 * the values apply to: process() is metering an older one -- see the
	 * note at the top of this file.
	 */
	ControlList metadata(controls::controls);
	if (haveBackEnd)
		metadata.set(controls::ScalerCrop, frameContext.zoom.scalerCrop);
	for (const auto &a : algorithms()) {
		Algorithm *algo = static_cast<Algorithm *>(a.get());

		algo->collectMetadata(context_, frameContext, metadata);
	}

	/*
	 * On a raw stream the blocks above went into a scratch buffer and are
	 * about to be thrown away -- there is no back end to send them to. So
	 * they are reported instead, which is the only way a frame captured raw
	 * can later be developed through the hardware under the parameters it
	 * would have had. On the processed path the same bytes go to the
	 * driver, and reporting them as well would be a second copy of
	 * something that already arrived somewhere.
	 */
	if (!haveBackEnd) {
		reportParams(metadata,
			     controls::exynos_becore::BackEndParameters,
			     scratch_.data(), backEnd.bytesused());

		/*
		 * And the front end's, for a different reason: those blocks do
		 * reach the hardware on this path, but the two of them that
		 * change pixels -- the white balance and the shading grid --
		 * run downstream of the receiver's raw write. So the frame in
		 * the application's hands has had neither applied, and this is
		 * what would have applied them.
		 */
		reportParams(metadata,
			     controls::exynos_becore::FrontEndParameters,
			     front->second.planes()[0].data(),
			     frontEnd.bytesused());
	}

	metadataReady.emit(request, metadata, false);
	composedCrop_ = frameContext.zoom.scalerCrop;

	/* Nothing is sent from the scratch buffer, so it has no length. */
	paramsComputed.emit(request, haveBackEnd ? backEnd.bytesused() : 0,
			    frontEnd.bytesused());
}

void IPAExynosBECore::processStats(uint32_t request, uint32_t bufferId,
				   const ControlList &sensorControls)
{
	auto it = buffers_.find(bufferId);
	if (it == buffers_.end()) {
		LOG(IPAExynosBECore, Error)
			<< "Statistics buffer " << bufferId << " is not mapped";
		return;
	}

	std::span<uint8_t> data = it->second.planes()[0];
	if (data.size() < sizeof(exynos_ispfe_stats_buffer)) {
		LOG(IPAExynosBECore, Error)
			<< "Statistics buffer is " << data.size() << " bytes";
		return;
	}

	/*
	 * A buffer with no measurement flags carries no result, and which of
	 * the two reasons applies is in frame_sequence -- zero means nothing
	 * was capturing when it was queued. Either way there is nothing to
	 * meter, and each algorithm checks its own flag.
	 */
	const exynos_ispfe_stats_buffer *stats =
		reinterpret_cast<const exynos_ispfe_stats_buffer *>(data.data());

	/*
	 * What the front end measured, said once a session: the two paths do
	 * not run the same program, and which grids a program actually fills
	 * is visible nowhere else. The raw path fills all of them but the
	 * thumbnail, which is the one thing about it worth knowing.
	 */
	if (!statsSeen_) {
		LOG(IPAExynosBECore, Info)
			<< "First statistics: version " << stats->version
			<< ", measured " << utils::hex(stats->stats_type)
			<< ", frame " << stats->frame_sequence;
		statsSeen_ = true;
	}

	if (!haveFrame_)
		return;

	IPAFrameContext &frameContext = context_.frameContexts.get(request);

	/*
	 * What the frame these statistics describe was actually taken at, exact
	 * and for that frame: the handler reads its DelayedControls with the
	 * frame number the statistics buffer carries, and resolves which
	 * request that frame became before calling this.
	 */
	if (sensorControls.contains(V4L2_CID_EXPOSURE))
		frameContext.sensor.exposure =
			sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>();
	if (sensorControls.contains(V4L2_CID_ANALOGUE_GAIN))
		frameContext.sensor.gainCode =
			sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>();

	ControlList metadata(controls::controls);
	const auto &sensor = context_.configuration.sensor;

	if (sensorControls.contains(V4L2_CID_VBLANK)) {
		const int32_t lines = sensor.height +
			sensorControls.get(V4L2_CID_VBLANK).get<int32_t>();

		metadata.set(controls::FrameDuration,
			     static_cast<int64_t>(lines * sensor.lineDuration / 1.0us));
	}

	if (!loopFrame(request)) {
		metadata.set(controls::ExposureTime,
			     static_cast<int32_t>(frameContext.sensor.exposure *
						  sensor.lineDuration / 1.0us));
		metadata.set(controls::AnalogueGain,
			     static_cast<float>(context_.camHelper->gain(
				     frameContext.sensor.gainCode)));
		metadataReady.emit(request, metadata, true);
		return;
	}

	for (const auto &a : algorithms()) {
		Algorithm *algo = static_cast<Algorithm *>(a.get());

		algo->process(context_, request, frameContext, stats, metadata);
	}

	/*
	 * Emitted here as well as from fillParams(), and this is the half that
	 * can only be said here: what the sensor was *actually* doing for this
	 * frame is not known until its statistics arrive with that frame's own
	 * controls beside them.  fillParams() keeps the other half, which is
	 * what this IPA decided to apply and is known before the frame exists.
	 *
	 * Both merge into the same request and this one is always second, which
	 * is what the flag says: the handler holds a frame until it has been
	 * sent, so that a request carries the exposure its own frame was taken
	 * at.  A frame whose statistics never arrive keeps the first half, and
	 * the handler releases it when the statistics have passed it.
	 */
	metadataReady.emit(request, metadata, true);

	setControls();
}

/*
 * The sensor and the lens are written only where they actually moved, and the
 * two are independent: either list can be empty in a call that carries the
 * other.
 *
 * Pushing the same pair every frame is not harmless: it is what makes an
 * algorithm that has decided to stop deciding -- the AGC held by its own
 * plausibility check, or switched off for a measurement -- keep driving the
 * sensor anyway, so an exposure set from outside is overwritten on the next
 * statistics buffer and the sweep that was supposed to measure something
 * measures nothing.
 *
 * The lens has a second reason. A focus write is an i2c transaction on a bus
 * this actuator shares with the sensor, so repeating one the actuator is
 * already at buys nothing and costs a transfer per frame.
 */
void IPAExynosBECore::setControls()
{
	const IPAActiveState &state = context_.activeState;

	const auto &config = context_.configuration.sensor;

	/* The frame rate is held while the exposure fits in it, and gives after */
	const int32_t frameLength =
		std::clamp(state.agc.exposure + config.exposureMargin,
			   state.agc.minFrameLength, state.agc.maxFrameLength);

	bool sensor = !haveSent_ || state.agc.exposure != sentExposure_ ||
		      state.agc.gainCode != sentGainCode_ ||
		      frameLength != sentFrameLength_;
	bool lens = state.af.position &&
		    (!sentPosition_ || *state.af.position != *sentPosition_);

	if (!sensor && !lens)
		return;

	ControlList step(context_.sensorControls);
	ControlList focus(context_.lensControls);

	if (sensor) {
		step.set(V4L2_CID_VBLANK, frameLength - config.height);
		step.set(V4L2_CID_EXPOSURE, state.agc.exposure);
		step.set(V4L2_CID_ANALOGUE_GAIN, state.agc.gainCode);
	}

	if (lens)
		focus.set(V4L2_CID_FOCUS_ABSOLUTE, *state.af.position);

	setSensorControls.emit(step, focus);

	if (sensor) {
		sentExposure_ = state.agc.exposure;
		sentGainCode_ = state.agc.gainCode;
		sentFrameLength_ = frameLength;
		haveSent_ = true;
	}

	if (lens)
		sentPosition_ = state.af.position;
}

} /* namespace ipa::exynos_becore */

/*
 * External IPA module interface
 */
extern "C" {
const struct IPAModuleInfo ipaModuleInfo = {
	IPA_MODULE_API_VERSION,
	1,
	"exynos-becore",
};

IPAInterface *ipaCreate()
{
	return new ipa::exynos_becore::IPAExynosBECore();
}
}

} /* namespace libcamera */
