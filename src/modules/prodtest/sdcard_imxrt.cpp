/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#include "sdcard.hpp"

#include <errno.h>
#include <arm_internal.h>
#include <imxrt_clockconfig.h>
#include <hardware/imxrt_ccm.h>
#include <hardware/imxrt_usdhc.h>

namespace prodtest
{
/**
 * Sample USDHC1, used by /dev/mmcsd0 on both current boards, without altering it.
 *
 * @param[out] state Active width and nominal SDR clock frequency in Hz.
 * @return Zero on success, or a negative errno for an unavailable root clock.
 *
 * Called only with exclusive SD ownership after mount/initialization. Decode
 * SYSCTL's prescaler (zero bypasses it, otherwise twice its encoded value) and
 * divisor (encoded value plus one). The clock API reads the active root mux and
 * divider but uses nominal source frequencies; this is not a frequency meter.
 */
int sdcard_bus_state(SdcardBusState &state)
{
	state = {};
	const uint32_t protocol = getreg32(IMXRT_USDHC1_PROCTL);
	const uint32_t system = getreg32(IMXRT_USDHC1_SYSCTL);

	switch (protocol & USDHC_PROCTL_DTW_MASK) {
	case USDHC_PROCTL_DTW_1BIT: state.width = 1; break;
	case USDHC_PROCTL_DTW_4BIT: state.width = 4; break;
	case USDHC_PROCTL_DTW_8BIT: state.width = 8; break;
	default: break;
	}

	uint32_t root_hz = 0;
	const int rc = imxrt_get_rootclock(CCM_CR_USDHC1, &root_hz);

	if (rc < 0) { return rc; }
	if (root_hz == 0) { return -EIO; }

	const unsigned prescaler = (system & USDHC_SYSCTL_SDCLKFS_MASK) >> USDHC_SYSCTL_SDCLKFS_SHIFT;
	const unsigned divisor = ((system & USDHC_SYSCTL_DVS_MASK) >> USDHC_SYSCTL_DVS_SHIFT) + 1;
	state.clock_hz = root_hz / (prescaler ? prescaler * 2 : 1) / divisor;
	return 0;
}
}
