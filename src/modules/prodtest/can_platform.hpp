/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#pragma once
#include <stdint.h>

namespace prodtest
{
struct CanFrame {
	uint32_t id;
	uint8_t length;
	uint8_t data[8];
};

/** Launch an independent CAN task; return task ID or negative errno. */
int can_spawn(int (*entry)(int, char **));
/** Probe task existence, conservatively treating uncertain results as alive. */
bool can_task_running(int task);
/** Close only the new task's inherited stdio before opening CAN descriptors. */
int can_detach_stdio();
/**
 * Open echo sockets on both EVK ports. First use activates the board's fixed
 * configuration once; later sessions reuse the interfaces without driver resets.
 * @param bitrate Nominal Classical CAN bitrate in bit/s.
 * @return Zero or negative errno. On failure can_close() is still required;
 *         it releases partially acquired sockets but leaves hardware running.
 *         Failed hardware activation requires reboot before another attempt.
 */
int can_open(unsigned bitrate);
/**
 * Nonblocking receive from logical slot 0 (CAN1) or 1 (CAN3).
 * @return 1 with a frame, 0 if no data, or negative errno. ID includes flags.
 */
int can_receive(unsigned slot, CanFrame &frame);
/**
 * Attempt one nonblocking frame send; socket acceptance is not bus delivery.
 * @return 0 accepted, -EAGAIN/-EINTR retry, or another negative errno.
 */
int can_send(unsigned slot, const CanFrame &frame);
/**
 * Close both echo sockets, including partial startup, without taking interfaces
 * down. Controllers remain configured and can ACK traffic until reboot.
 * Worker-only, attempts every cleanup and returns the first negative errno.
 * A failure retains ownership so it cannot be silently reused.
 */
int can_close();
}
