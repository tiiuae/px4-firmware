#pragma once
#define PX4_GUID_BYTE_LENGTH 18
#define PX4_GUID_FORMAT_SIZE ((2 * PX4_GUID_BYTE_LENGTH) + 1)
extern "C" int board_get_px4_guid_formated(char *buffer, int size);
