#pragma once
#include <stdint.h>
// Subset of NuttX include/net/if.h, including its CAN ioctl union members.
#define IFNAMSIZ 16
#define IFF_UP 1
#define CAN_ERRSTATE_ACTIVE 0
struct can_ioctl_data_s {
	uint32_t arbi_bitrate;
	uint16_t arbi_samplep;
	uint32_t data_bitrate;
	uint16_t data_samplep;
};
struct can_ioctl_errors_s {
	uint8_t state, txerr, rxerr;
	uint32_t errors, rx_overruns;
};
struct ifreq {
	char ifr_name[IFNAMSIZ];
	int16_t ifr_ifindex;
	union {
		uint32_t ifru_flags;
		can_ioctl_data_s ifru_can_data;
		can_ioctl_errors_s ifru_can_errors;
	} ifr_ifru;
};
#define ifr_flags ifr_ifru.ifru_flags
