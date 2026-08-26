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
 * Four blocks are sent, and they are not all the same kind of thing:
 *
 * The **colour-correction matrix** is policy. It should be white balance's own
 * output; nothing measures an illuminant well enough for that yet, so it is
 * stated.
 *
 * The **lens shading grid** is the other kind of calibration: per unit and per
 * readout, and the only stage in the graph that corrects shading. It is sent
 * once per streaming session rather than per frame, because it does not move
 * with the scene and it is 6,600 bytes. What ships is the *golden* module's
 * factory calibration, which is measurably not what the vendor stack programs
 * for this unit -- the tuning file says so where it is written down.
 *
 * The **output tone curve** is a calibration -- the same 65 knots on all three
 * of the phone's cameras and in all eighteen captured programs -- and it comes
 * from a libcamera tuning file. The phone's own values are exactly gamma 2.2,
 * so this is the pipeline's output transfer function rather than a grade, and
 * the driver's identity default means linear light leaves the pipeline. Which
 * transfer function to encode with is still the consumer's choice, which is
 * what puts it on this side of the boundary.
 *
 * `EXYNOS_BECORE_CCM` selects the matrix, and that is a bring-up knob rather
 * than an interface:
 *
 *   unset / "identity"  the neutral matrix
 *   "swap"              red and blue exchanged, which is the visible proof
 *                       that the block reached the hardware
 *   nine integers       a Q11 matrix, row-major, comma separated
 *
 * Whatever it is has to satisfy the kernel's one constraint: **each row sums
 * to exactly 2048**. That is what keeps the matrix neutral-preserving, it is
 * what the vendor's own encoder enforces by renormalising, and the driver
 * refuses a block that breaks it -- a matrix that tints grey is far more
 * likely to be an arithmetic mistake than an intention.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

#include <linux/media/samsung/exynos-becore-config.h>
#include <linux/media/samsung/exynos-ispfe-config.h>
#include <linux/v4l2-controls.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/span.h>

#include <libcamera/control_ids.h>
#include <libcamera/framebuffer.h>

#include <libcamera/ipa/exynos-becore_ipa_interface.h>
#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/ipa_module_info.h>

#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/yaml_parser.h"

#include <libipa/camera_sensor_helper.h>

#include "params.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPAExynosBECore)

namespace ipa::exynos_becore {

namespace {

constexpr int16_t kOne = EXYNOS_BECORE_CCM_ONE;

using Matrix = std::array<int16_t, EXYNOS_BECORE_CCM_COEFFICIENTS>;

constexpr Matrix kIdentity = {
	kOne, 0, 0,
	0, kOne, 0,
	0, 0, kOne,
};

constexpr Matrix kSwapRedBlue = {
	0, 0, kOne,
	0, kOne, 0,
	kOne, 0, 0,
};

/* Nine comma-separated Q11 coefficients, row-major, or nothing. */
bool parseMatrix(const std::string &text, Matrix &matrix)
{
	size_t pos = 0;
	unsigned int i;

	for (i = 0; i < matrix.size(); i++) {
		size_t consumed;

		try {
			matrix[i] = static_cast<int16_t>(
				std::stoi(text.substr(pos), &consumed));
		} catch (...) {
			return false;
		}

		pos += consumed;
		if (i + 1 == matrix.size())
			break;
		if (pos >= text.size() || text[pos] != ',')
			return false;
		pos++;
	}

	return i + 1 == matrix.size();
}

/*
 * The kernel's one constraint, checked here so that a wrong matrix is a line
 * in the log rather than a buffer the driver refuses and a frame that does not
 * arrive.
 */
bool rowsSumToOne(const Matrix &matrix)
{
	for (unsigned int row = 0; row < 3; row++) {
		int sum = 0;

		for (unsigned int col = 0; col < 3; col++)
			sum += matrix[row * 3 + col];

		if (sum != kOne)
			return false;
	}

	return true;
}

Matrix selectMatrix()
{
	const char *env = getenv("EXYNOS_BECORE_CCM");

	if (!env || !strcmp(env, "identity"))
		return kIdentity;

	if (!strcmp(env, "swap"))
		return kSwapRedBlue;

	Matrix matrix = {};
	if (!parseMatrix(env, matrix)) {
		LOG(IPAExynosBECore, Error)
			<< "EXYNOS_BECORE_CCM=" << env
			<< " is not \"identity\", \"swap\" or nine integers;"
			   " using the identity";
		return kIdentity;
	}

	if (!rowsSumToOne(matrix)) {
		LOG(IPAExynosBECore, Error)
			<< "EXYNOS_BECORE_CCM=" << env
			<< " has a row that does not sum to " << kOne
			<< ", which the driver refuses; using the identity";
		return kIdentity;
	}

	return matrix;
}

using ToneCurve = std::array<std::array<uint16_t, EXYNOS_BECORE_GAMMA_POINTS>,
			     EXYNOS_BECORE_GAMMA_CHANNELS>;

constexpr const char *kChannelNames[EXYNOS_BECORE_GAMMA_CHANNELS] = {
	"red", "green", "blue",
};

/*
 * The output tone curve, out of the tuning file's `tone_curve` node: three
 * lists of 65 Q14 samples on the block's own non-uniform input grid.
 *
 * The checks here are the driver's, repeated. They have to be, because the
 * kernel enforces them at QBUF and a buffer it refuses is a frame that does
 * not run -- so a mistyped tuning file would show up as a dead camera three
 * layers from the digit that caused it, where this makes it one line in the
 * log and a picture that renders linear.
 */
std::optional<ToneCurve> parseToneCurve(const ValueNode &node)
{
	ToneCurve curve;

	for (unsigned int c = 0; c < EXYNOS_BECORE_GAMMA_CHANNELS; c++) {
		const ValueNode &channel = node[kChannelNames[c]];
		unsigned int i = 0;

		if (channel.size() != EXYNOS_BECORE_GAMMA_POINTS) {
			LOG(IPAExynosBECore, Error)
				<< "tone_curve." << kChannelNames[c] << " has "
				<< channel.size() << " points, not "
				<< EXYNOS_BECORE_GAMMA_POINTS;
			return {};
		}

		for (const auto &point : channel.asList()) {
			auto value = point.get<uint16_t>();
			unsigned int limit = i == EXYNOS_BECORE_GAMMA_POINTS - 1
					   ? EXYNOS_BECORE_GAMMA_ONE
					   : EXYNOS_BECORE_GAMMA_MAX;

			if (!value || *value > limit) {
				LOG(IPAExynosBECore, Error)
					<< "tone_curve." << kChannelNames[c]
					<< "[" << i << "] is not a number at"
					   " most " << limit;
				return {};
			}
			if (i && *value < curve[c][i - 1]) {
				LOG(IPAExynosBECore, Error)
					<< "tone_curve." << kChannelNames[c]
					<< " decreases at point " << i;
				return {};
			}

			curve[c][i++] = *value;
		}
	}

	return curve;
}

constexpr unsigned int kShadingRowValues =
	EXYNOS_ISPFE_LSC_COLUMNS * EXYNOS_ISPFE_WB_GAINS;

using ShadingGrid = std::array<uint16_t,
			       EXYNOS_ISPFE_LSC_ROWS * kShadingRowValues>;

/*
 * The lens shading gain grid, out of the tuning file's `lens_shading` node:
 * 25 rows of 33 points of four unsigned Q12 gains, R, Gr, Gb, B.
 *
 * A gain below unity is a channel being turned *down*, which no shading
 * correction wants and which the driver refuses, so it is caught here for the
 * same reason the tone curve's checks are.
 */
std::optional<ShadingGrid> parseShading(const ValueNode &node)
{
	ShadingGrid grid;
	unsigned int row = 0;

	if (node.size() != EXYNOS_ISPFE_LSC_ROWS) {
		LOG(IPAExynosBECore, Error)
			<< "lens_shading has " << node.size() << " rows, not "
			<< EXYNOS_ISPFE_LSC_ROWS;
		return {};
	}

	for (const auto &line : node.asList()) {
		unsigned int i = 0;

		if (line.size() != kShadingRowValues) {
			LOG(IPAExynosBECore, Error)
				<< "lens_shading row " << row << " has "
				<< line.size() << " values, not "
				<< kShadingRowValues;
			return {};
		}

		for (const auto &cell : line.asList()) {
			auto value = cell.get<uint16_t>();

			if (!value || *value < EXYNOS_ISPFE_LSC_GAIN_ONE) {
				LOG(IPAExynosBECore, Error)
					<< "lens_shading[" << row << "]["
					<< i << "] is not a gain of at least "
					<< EXYNOS_ISPFE_LSC_GAIN_ONE;
				return {};
			}

			grid[row * kShadingRowValues + i++] = *value;
		}

		row++;
	}

	return grid;
}

} /* namespace */

class IPAExynosBECore : public IPAExynosBECoreInterface
{
public:
	int init(const IPASettings &settings) override;
	int start() override;
	void stop() override;

	int configure(const IPAConfigInfo &configInfo) override;

	void mapBuffers(const std::vector<IPABuffer> &buffers, bool readOnly) override;
	void unmapBuffers(const std::vector<IPABuffer> &buffers) override;

	void fillParams(uint32_t request, uint32_t bufferId,
			uint32_t frontEndBufferId) override;
	void processStats(uint32_t request, uint32_t bufferId,
			  const ControlList &sensorControls) override;

private:
	void updateExposure(const exynos_ispfe_stats_ae &ae,
			    const ControlList &sensorControls);
	void updateWhiteBalance(const exynos_ispfe_stats_awb &awb);

	int loadTuning(const std::string &path);

	std::map<unsigned int, MappedFrameBuffer> buffers_;
	Matrix matrix_ = kIdentity;

	/*
	 * The grade, when a tuning file carried one. Empty is not a failure and
	 * not a neutral curve either: it means this IPA sends no gamma block at
	 * all, and the driver's own identity default stands.
	 */
	std::optional<ToneCurve> toneCurve_;

	/*
	 * The shading grid, and whether this streaming session has sent it yet.
	 *
	 * Sent once per session rather than per frame, which is what the block
	 * asks for in as many words: it is a calibration of one unit at one
	 * readout, it does not move with the scene, and at 6,600 bytes it is by
	 * far the largest thing a parameters buffer here carries. The driver
	 * keeps the last grid it was given, so one buffer holds for the stream.
	 */
	std::optional<ShadingGrid> shading_;
	bool shadingSent_ = false;

	/*
	 * The sensor's own control map, kept because a ControlList sent back to
	 * it has to be built over *its* ids: a list built over libcamera's
	 * control ids and filled with V4L2 CIDs asserts on the first read.
	 */
	ControlInfoMap sensorControls_;

	/*
	 * The sensor's gain law, which is what turns a gain into the code the
	 * control takes. Without it an AGC multiplies a *code* by a ratio, and
	 * on this sensor that is not gain at all -- code 1 times 1.25 is code
	 * 1, so the loop cannot leave the bottom of the range.
	 */
	std::unique_ptr<CameraSensorHelper> camHelper_;

	/* What the sensor will accept, read from its own control ranges. */
	int32_t exposureMin_ = 1;
	int32_t exposureMax_ = 1;
	int32_t gainMin_ = 0;
	int32_t gainMax_ = 0;

	int32_t exposure_ = 0;
	int32_t gain_ = 0;
	bool haveExposure_ = false;

	/*
	 * The gains this IPA last sent the front end, in unsigned Q12, seeded
	 * at unity rather than at the driver's own default. Seeding at the
	 * default would need the default, and nothing reports it -- and it
	 * would make the loop's first correction relative to a number the IPA
	 * did not choose. Starting at unity costs a green first second and
	 * makes every gain afterwards this IPA's own.
	 */
	uint32_t wbGains_[EXYNOS_ISPFE_WB_GAINS] = {
		EXYNOS_ISPFE_WB_GAIN_ONE, EXYNOS_ISPFE_WB_GAIN_ONE,
		EXYNOS_ISPFE_WB_GAIN_ONE, EXYNOS_ISPFE_WB_GAIN_ONE,
	};
};

int IPAExynosBECore::init(const IPASettings &settings)
{
	camHelper_ = CameraSensorHelperFactoryBase::create(settings.sensorModel);
	if (!camHelper_) {
		LOG(IPAExynosBECore, Error)
			<< "No gain law for sensor " << settings.sensorModel;
		return -ENODEV;
	}

	int ret = loadTuning(settings.configurationFile);
	if (ret)
		return ret;

	matrix_ = selectMatrix();

	LOG(IPAExynosBECore, Info)
		<< "Colour matrix Q11 [" << matrix_[0] << " " << matrix_[1]
		<< " " << matrix_[2] << "; " << matrix_[3] << " " << matrix_[4]
		<< " " << matrix_[5] << "; " << matrix_[6] << " " << matrix_[7]
		<< " " << matrix_[8] << "]";

	return 0;
}

/*
 * The tuning file, which is where the values the kernel no longer carries live.
 *
 * Every block BE-core takes defaults to an identity, a bypass or the block's
 * own nothing in the driver -- ADR 0009's rule that no captured tuning ships --
 * so what this file holds is the whole difference between a frame that is
 * merely correct and one that looks like a photograph. There is exactly one
 * such value today, the output tone curve, and the file's schema is flat for
 * that reason: when this IPA moves onto libipa's algorithm framework the node
 * becomes an entry under `algorithms`, and pretending it already is one would
 * be a shape with nothing behind it.
 *
 * A missing file is not fatal. `configurationFile()` falls back to
 * `uncalibrated.yaml`, which deliberately carries nothing, and a camera that
 * reaches it develops through the driver's identity: linear light, which looks
 * wrong in a way that says "this camera has no calibration" rather than
 * quietly borrowing another one's.
 */
int IPAExynosBECore::loadTuning(const std::string &path)
{
	if (path.empty()) {
		LOG(IPAExynosBECore, Warning)
			<< "No tuning file; the picture will render linear";
		return 0;
	}

	File file(path);
	if (!file.open(File::OpenModeFlag::ReadOnly)) {
		int ret = file.error();
		LOG(IPAExynosBECore, Error)
			<< "Failed to open tuning file " << path << ": "
			<< strerror(-ret);
		return ret;
	}

	std::unique_ptr<ValueNode> data = YamlParser::parse(file);
	if (!data)
		return -EINVAL;

	unsigned int version = (*data)["version"].get<uint32_t>(0);
	if (version != 1) {
		LOG(IPAExynosBECore, Error)
			<< "Tuning file " << path << " is version " << version
			<< ", not 1";
		return -EINVAL;
	}

	if (!data->contains("tone_curve")) {
		LOG(IPAExynosBECore, Warning)
			<< "Tuning file " << path << " carries no tone curve;"
			   " the picture will render linear";
		return 0;
	}

	toneCurve_ = parseToneCurve((*data)["tone_curve"]);
	if (!toneCurve_)
		return -EINVAL;

	const auto &red = (*toneCurve_)[0];
	LOG(IPAExynosBECore, Info)
		<< "Tone curve Q14 from " << path << ": " << red[0] << " "
		<< red[1] << " " << red[2] << " .. " << red[red.size() - 3]
		<< " " << red[red.size() - 2] << " " << red[red.size() - 1];

	if (!data->contains("lens_shading")) {
		LOG(IPAExynosBECore, Warning)
			<< "Tuning file " << path << " carries no shading grid;"
			   " the corners will be dark";
		return 0;
	}

	shading_ = parseShading((*data)["lens_shading"]);
	if (!shading_)
		return -EINVAL;

	LOG(IPAExynosBECore, Info)
		<< "Shading grid Q12 from " << path << ": centre "
		<< (*shading_)[(EXYNOS_ISPFE_LSC_ROWS / 2) * kShadingRowValues +
			       (EXYNOS_ISPFE_LSC_COLUMNS / 2) *
				       EXYNOS_ISPFE_WB_GAINS]
		<< ", red corner " << (*shading_)[0];

	return 0;
}

int IPAExynosBECore::start()
{
	/*
	 * A new stream gets the grid again. The driver's copy survives a
	 * session, but nothing here should depend on that -- and re-sending one
	 * buffer at the start of a capture costs nothing.
	 */
	shadingSent_ = false;

	return 0;
}

void IPAExynosBECore::stop()
{
}

int IPAExynosBECore::configure(const IPAConfigInfo &configInfo)
{
	const ControlInfoMap &controls = configInfo.sensorControls;

	sensorControls_ = controls;

	auto exposure = controls.find(V4L2_CID_EXPOSURE);
	auto gain = controls.find(V4L2_CID_ANALOGUE_GAIN);
	if (exposure == controls.end() || gain == controls.end()) {
		LOG(IPAExynosBECore, Error)
			<< "The sensor has no exposure or gain control";
		return -EINVAL;
	}

	exposureMin_ = exposure->second.min().get<int32_t>();
	exposureMax_ = exposure->second.max().get<int32_t>();
	gainMin_ = gain->second.min().get<int32_t>();
	gainMax_ = gain->second.max().get<int32_t>();

	exposure_ = exposure->second.def().get<int32_t>();
	gain_ = gain->second.def().get<int32_t>();
	haveExposure_ = false;

	LOG(IPAExynosBECore, Info)
		<< "Exposure " << exposureMin_ << ".." << exposureMax_
		<< ", analogue gain " << gainMin_ << ".." << gainMax_;

	return 0;
}

/*
 * Mean relative luminance over the exposure grid, and a proportional step
 * towards a target. Deliberately the simplest thing that closes the loop:
 * libipa's AgcMeanLuminance is what this should become, and it wants a tuning
 * file with constraint and exposure modes that nothing has measured yet.
 *
 * The grid is metered after lens shading correction and excludes dark and
 * saturated samples from its sums rather than clamping them in, so a region's
 * mean is sum over usable_count and regions that saw nothing usable drop out
 * on their own.
 */
void IPAExynosBECore::updateExposure(const exynos_ispfe_stats_ae &ae,
				     const ControlList &sensorControls)
{
	constexpr double kDamping = 0.35;
	static const bool off = getenv("EXYNOS_BECORE_AGC_OFF");
	static const double kTarget =
		getenv("EXYNOS_BECORE_AGC_TARGET")
			? atof(getenv("EXYNOS_BECORE_AGC_TARGET")) : 0.34;
	/*
	 * **Inferred, not established.** The sensor reads out ten bits, and LMP
	 * meters after its Q12 white balance gains and lens shading, so a
	 * region mean is not a sample value: an exposure sweep on a fixed scene
	 * gives 3272 units at 800 lines, 5561 at 1600 and 8509 at the sensor's
	 * maximum of 3198, which is linear until it starts compressing and puts
	 * full scale somewhere above 8509. Fourteen bits fits, and it makes a
	 * correctly exposed scene land at 0.34, which is where an AGC target
	 * belongs. Both are overridable while that remains a reading rather
	 * than a fact.
	 */
	static const double kMax =
		getenv("EXYNOS_BECORE_AGC_MAX")
			? atof(getenv("EXYNOS_BECORE_AGC_MAX")) : 16383.0;

	/*
	 * Per channel over the whole grid rather than per region: this grid
	 * counts per colour, and a region where a channel saw nothing usable
	 * contributes to neither sum nor count. Accumulating per region and
	 * dividing by a count of *contributions* looks equivalent and is not --
	 * when a dark frame leaves only a handful of regions with any usable
	 * samples at all, the weights no longer add to one and the answer runs
	 * away by orders of magnitude, which is exactly what it did.
	 */
	uint64_t sums[4] = {};
	uint64_t counts[4] = {};

	unsigned int rows = std::min<unsigned int>(ae.header.rows,
						   EXYNOS_ISPFE_STATS_ROWS);
	unsigned int columns = std::min<unsigned int>(ae.header.columns,
						      EXYNOS_ISPFE_STATS_COLUMNS);

	for (unsigned int row = 0; row < rows; row++) {
		for (unsigned int col = 0; col < columns; col++) {
			const exynos_ispfe_stats_ae_region &region =
				ae.regions[row * EXYNOS_ISPFE_STATS_COLUMNS + col];

			for (unsigned int c = 0; c < 4; c++) {
				sums[c] += region.sum[c];
				counts[c] += region.usable_count[c];
			}
		}
	}

	/* Rec.601 over the four Bayer sites, the two greens averaged. */
	static constexpr double kWeights[4] = {
		0.299, 0.587 / 2, 0.587 / 2, 0.114
	};

	double total = 0.0;
	double weight = 0.0;

	for (unsigned int c = 0; c < 4; c++) {
		if (!counts[c])
			continue;

		total += kWeights[c] * static_cast<double>(sums[c]) / counts[c];
		weight += kWeights[c];
	}

	if (weight <= 0.0)
		return;

	double luma = total / weight / kMax;
	LOG(IPAExynosBECore, Debug)
		<< "Grid mean " << (total / weight) << " units";
	if (off)
		return;
	if (luma <= 0.0)
		luma = 1.0 / kMax;

	/*
	 * Where the sensor actually is, rather than where this last asked it to
	 * be: the controls come back from the frame the statistics were metered
	 * from, so a step is taken against what produced them.
	 */
	if (sensorControls.contains(V4L2_CID_EXPOSURE))
		exposure_ = sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>();
	if (sensorControls.contains(V4L2_CID_ANALOGUE_GAIN))
		gain_ = sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>();

	double want = kTarget / luma;
	want = 1.0 + (want - 1.0) * kDamping;

	/*
	 * Exposure first and gain second, which is the ordinary preference:
	 * time costs motion blur and gain costs noise, and a still scene would
	 * rather have the blur. Gain only moves once exposure is against a
	 * limit, and it moves in *gain* rather than in the code that carries
	 * it -- the sensor helper is the conversion.
	 */
	double gain = camHelper_->gain(gain_);
	double exposure = exposure_ * want;

	if (exposure > exposureMax_) {
		gain *= exposure / exposureMax_;
		exposure = exposureMax_;
	} else if (exposure < exposureMin_) {
		gain *= exposure / exposureMin_;
		exposure = exposureMin_;
	}

	exposure_ = std::clamp<int32_t>(std::lround(exposure), exposureMin_,
					exposureMax_);
	gain_ = std::clamp<int32_t>(camHelper_->gainCode(gain), gainMin_,
				    gainMax_);

	ControlList step(sensorControls_);
	step.set(V4L2_CID_EXPOSURE, exposure_);
	step.set(V4L2_CID_ANALOGUE_GAIN, gain_);
	setSensorControls.emit(step);

	LOG(IPAExynosBECore, Debug)
		<< "Luma " << luma << " -> exposure " << exposure_
		<< " gain " << camHelper_->gain(gain_) << "x (code " << gain_
		<< ")";
}

/*
 * Grey world over the white balance grid, which **is metered before the gains
 * rather than through them** -- so what it reports is the illuminant itself
 * and the gains are the estimate, not a correction to it.
 *
 * That was measured rather than assumed, and getting it the wrong way round is
 * not subtle: a closed loop multiplying the last gains by the observed ratio
 * runs away to the clamp within twenty frames while the ratio never moves,
 * because nothing it does can change what the grid sees. The check is that
 * grey world here lands on 8510 and 6703 in Q12 against the vendor's own
 * compiled-in 8473 and 6851 -- within half a percent and two percent, which
 * says both that the grid is read correctly and that the vendor's constants
 * were a grey-world estimate of some scene too.
 *
 * Damped anyway, because the illuminant estimate itself is noisy frame to
 * frame and a picture whose colour twitches is worse than one that lags.
 */
void IPAExynosBECore::updateWhiteBalance(const exynos_ispfe_stats_awb &awb)
{
	constexpr double kDamping = 0.5;
	double sums[4] = {};

	for (unsigned int row = 0; row < awb.header.rows; row++) {
		for (unsigned int col = 0; col < awb.header.columns; col++) {
			const exynos_ispfe_stats_awb_region &region =
				awb.regions[row * EXYNOS_ISPFE_STATS_COLUMNS + col];

			if (!region.usable_count)
				continue;

			for (unsigned int c = 0; c < 4; c++)
				sums[c] += static_cast<double>(region.sum[c]) /
					   region.usable_count;
		}
	}

	double green = (sums[1] + sums[2]) / 2;
	if (green <= 0.0 || sums[0] <= 0.0 || sums[3] <= 0.0)
		return;

	auto toward = [](uint32_t gain, double wanted) {
		double next = gain + (wanted * EXYNOS_ISPFE_WB_GAIN_ONE - gain) *
				     kDamping;

		return static_cast<uint32_t>(std::clamp<double>(
			std::lround(next), 1.0, EXYNOS_ISPFE_WB_GAIN_MAX));
	};

	wbGains_[EXYNOS_ISPFE_WB_RED] =
		toward(wbGains_[EXYNOS_ISPFE_WB_RED], green / sums[0]);
	wbGains_[EXYNOS_ISPFE_WB_BLUE] =
		toward(wbGains_[EXYNOS_ISPFE_WB_BLUE], green / sums[3]);

	LOG(IPAExynosBECore, Debug)
		<< "White balance red "
		<< wbGains_[EXYNOS_ISPFE_WB_RED] / double(EXYNOS_ISPFE_WB_GAIN_ONE)
		<< "x blue "
		<< wbGains_[EXYNOS_ISPFE_WB_BLUE] / double(EXYNOS_ISPFE_WB_GAIN_ONE)
		<< "x (illuminant " << green / sums[0] << ", " << green / sums[3]
		<< ")";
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

	Span<uint8_t> data = it->second.planes()[0];
	if (data.size() < sizeof(exynos_ispfe_stats_buffer)) {
		LOG(IPAExynosBECore, Error)
			<< "Statistics buffer is " << data.size() << " bytes";
		return;
	}

	const exynos_ispfe_stats_buffer *stats =
		reinterpret_cast<const exynos_ispfe_stats_buffer *>(data.data());

	/*
	 * A buffer with no measurement flags carries no result, and which of
	 * the two reasons applies is in frame_sequence -- zero means nothing
	 * was capturing when it was queued. Either way there is nothing to
	 * meter, and stepping the exposure on it would be stepping on noise.
	 */
	if (stats->stats_type & EXYNOS_ISPFE_STATS_AE)
		updateExposure(stats->ae, sensorControls);

	if (stats->stats_type & EXYNOS_ISPFE_STATS_AWB)
		updateWhiteBalance(stats->awb);

	(void)request;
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

void IPAExynosBECore::fillParams(uint32_t request, uint32_t bufferId,
				 uint32_t frontEndBufferId)
{
	auto it = buffers_.find(bufferId);
	auto front = buffers_.find(frontEndBufferId);

	if (it == buffers_.end() || front == buffers_.end()) {
		LOG(IPAExynosBECore, Error)
			<< "Parameters buffer " << bufferId << " or "
			<< frontEndBufferId << " is not mapped";
		paramsComputed.emit(request, 0, 0);
		return;
	}

	BECoreParams params(it->second.planes()[0]);

	auto ccm = params.block<BECoreBlocks::Ccm>();
	ccm.setEnabled(true);

	for (unsigned int i = 0; i < matrix_.size(); i++)
		ccm->matrix[i] = matrix_[i];
	for (unsigned int i = 0; i < EXYNOS_BECORE_CCM_OFFSETS; i++)
		ccm->offsets[i] = 0;

	/*
	 * The tone curve. It does not move frame to frame -- it is a
	 * calibration, not a policy -- but it is sent with every buffer because a
	 * parameters buffer describes the frame it belongs to, and the driver
	 * keeps whatever it was last given only until something else disables
	 * the block. Sending 99 words a frame costs nothing measurable against
	 * a 4000x3000 capture.
	 */
	if (toneCurve_) {
		auto gamma = params.block<BECoreBlocks::Gamma>();
		gamma.setEnabled(true);

		for (unsigned int c = 0; c < EXYNOS_BECORE_GAMMA_CHANNELS; c++)
			for (unsigned int i = 0; i < EXYNOS_BECORE_GAMMA_POINTS; i++)
				gamma->curve[c][i] = (*toneCurve_)[c][i];
	}

	ISPFEParams frontParams(front->second.planes()[0]);

	auto wb = frontParams.block<ISPFEBlocks::WhiteBalance>();
	wb.setEnabled(true);

	for (unsigned int i = 0; i < EXYNOS_ISPFE_WB_GAINS; i++)
		wb->gains[i] = wbGains_[i];

	if (shading_ && !shadingSent_) {
		auto lsc = frontParams.block<ISPFEBlocks::LensShading>();
		lsc.setEnabled(true);

		memcpy(&lsc->gains[0][0][0], shading_->data(),
		       shading_->size() * sizeof((*shading_)[0]));
		shadingSent_ = true;
	}

	paramsComputed.emit(request, params.bytesused(),
			    frontParams.bytesused());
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
	"exynos-becore",
};

IPAInterface *ipaCreate()
{
	return new ipa::exynos_becore::IPAExynosBECore();
}
}

} /* namespace libcamera */
