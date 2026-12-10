// Native ABI fault fixture for the actual ctypes/process adapter. Never talks
// to USB. CloseDevice deliberately exits abnormally to catch unsafe native close.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

using BYTE = uint8_t;
using WORD = uint16_t;
using DWORD = uint32_t;
static BYTE data[2][64];
static BYTE length[2];
static bool queued[2];
static bool sent;

static bool fault(const char *name)
{
	const char *value = getenv("ICP_FIXTURE_FAULT");
	return value && strcmp(value, name) == 0;
}
static void trace(const char *text, int port)
{
	const char *path = getenv("ICP_FIXTURE_TRACE");
	if (path) {
		FILE *file = fopen(path, "a");
		if (file) { fprintf(file, "%s %d\n", text, port); fclose(file); }
	}
}

extern "C" {
int CANFD_ScanDevice() { return 0; }
BYTE CANFD_ListDevice(WORD *pid, DWORD *bid) { pid[0] = 0x020c; bid[0] = 0x62cfa9cb; return 1; }
int CANFD_OpenDevice(WORD *device, WORD pid, DWORD bid)
{
	if (pid != 0x020c || bid != 0x62cfa9cb) { return 0x10003; }
	*device = 5; return 0;
}
int CANFD_CloseDevice(WORD) { trace("UNSAFE_CLOSE", 0); _exit(91); }
int CANFD_SetCANOPMode(WORD, BYTE port, WORD enable, WORD, WORD)
{
	trace(enable ? "enable" : "disable", port);
	return sent && !enable && fault("cleanup") ? 0x10006 : 0;
}
int CANFD_SetCANHWSendMode(WORD, BYTE, BYTE) { return 0; }
int CANFD_SetCANADBaudRate(WORD, BYTE port, DWORD arbi, DWORD, WORD, WORD)
{
	if (fault("configure") && port == 2) { return 0x10100; }
	return arbi == 1000000 ? 0 : 0x10104;
}
int CANFD_SetCANGlobalFilter(WORD, BYTE, BYTE, BYTE) { return 0; }
int CANFD_SetCANSTDIDFilter(WORD, BYTE, WORD, WORD *, WORD *) { return 0; }
int CANFD_SetCANEXTIDFilter(WORD, BYTE, WORD, DWORD *, DWORD *) { return 0; }
int CANFD_ClearCANRxBuf(WORD, BYTE port) { queued[port - 1] = false; return 0; }
int CANFD_ClearCANTxBuf(WORD, BYTE) { return 0; }
int CANFD_SetCANTxMsg(WORD, BYTE port, BYTE, DWORD, BYTE, BYTE, BYTE size, BYTE *payload)
{
	if (port < 1 || port > 2 || size > 8) { return 0x10101; }
	memcpy(data[port - 1], payload, size); length[port - 1] = size;
	queued[port - 1] = true; sent = true; return 0;
}
int CANFD_GetCANRxMsg(WORD, BYTE port, BYTE *kind, BYTE *mode, DWORD *id,
		     BYTE *rtr, BYTE *fdf, BYTE *dlc, BYTE *payload, DWORD *sec, DWORD *us)
{
	if (fault("crash")) { _exit(92); }
	if (fault("slow")) { trace("receive", port); usleep(200000); }
	if (!queued[port - 1]) { return 0x10102; }
	queued[port - 1] = false;
	*kind = 0; *mode = 0; *rtr = 0; *fdf = 0; *sec = 1; *us = 0;
	*id = port == 1 ? 0x601 : 0x603;
	*dlc = length[port - 1]; memcpy(payload, data[port - 1], *dlc);
	if (fault("event")) {
		const BYTE event[8] {0x5b, 0x07, 0, 0, 0x60, 0, 0x0c, 0};
		*kind = 1; *mode = 1; *id = 0x0eeeeeee; *dlc = 8; memcpy(payload, event, 8);
	}
	return 0;
}
}
