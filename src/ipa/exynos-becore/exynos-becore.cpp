/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Steffen Deusch
 *
 * Google zumapro BE-core IPA
 *
 * The first thing that computes anything for this hardware. Until now every
 * value the back end programmed came from the kernel: six of its eight block
 * types replay the vendor's own captured tuning as a driver default, and the
 * other two are an identity. So the picture has been the vendor's, fixed, and
 * nothing has responded to a scene.
 *
 * This sends **one** block per frame -- the colour-correction matrix -- and
 * that is deliberate. Every block type is validated by exactly one static
 * check in this project (send the vendor's captured values, get the vendor's
 * program back), so the first buffer userspace composes exercises the whole
 * path for the first time: the block header, the driver's exact-size check,
 * its encoder, and the per-frame update under load. One value to get wrong is
 * a better place to find that out than two hundred.
 *
 * There is no statistics feedback yet, so the matrix is stated rather than
 * estimated. `EXYNOS_BECORE_CCM` selects which one, and that is a bring-up
 * knob rather than an interface:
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
#include <map>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

#include <linux/media/samsung/exynos-becore-config.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/span.h>

#include <libcamera/control_ids.h>
#include <libcamera/framebuffer.h>

#include <libcamera/ipa/exynos-becore_ipa_interface.h>
#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/ipa_module_info.h>

#include "libcamera/internal/mapped_framebuffer.h"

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

	void fillParams(uint32_t request, uint32_t bufferId) override;

private:
	std::map<unsigned int, MappedFrameBuffer> buffers_;
	Matrix matrix_ = kIdentity;
};

int IPAExynosBECore::init([[maybe_unused]] const IPASettings &settings)
{
	matrix_ = selectMatrix();

	LOG(IPAExynosBECore, Info)
		<< "Colour matrix Q11 [" << matrix_[0] << " " << matrix_[1]
		<< " " << matrix_[2] << "; " << matrix_[3] << " " << matrix_[4]
		<< " " << matrix_[5] << "; " << matrix_[6] << " " << matrix_[7]
		<< " " << matrix_[8] << "]";

	return 0;
}

int IPAExynosBECore::start()
{
	return 0;
}

void IPAExynosBECore::stop()
{
}

int IPAExynosBECore::configure([[maybe_unused]] const IPAConfigInfo &configInfo)
{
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

void IPAExynosBECore::fillParams(uint32_t request, uint32_t bufferId)
{
	auto it = buffers_.find(bufferId);
	if (it == buffers_.end()) {
		LOG(IPAExynosBECore, Error)
			<< "Parameters buffer " << bufferId << " is not mapped";
		paramsComputed.emit(request, 0);
		return;
	}

	Span<uint8_t> data = it->second.planes()[0];
	BECoreParams params(data);

	auto ccm = params.block<BECoreBlocks::Ccm>();
	ccm.setEnabled(true);

	for (unsigned int i = 0; i < matrix_.size(); i++)
		ccm->matrix[i] = matrix_[i];
	for (unsigned int i = 0; i < EXYNOS_BECORE_CCM_OFFSETS; i++)
		ccm->offsets[i] = 0;

	paramsComputed.emit(request, params.bytesused());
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
