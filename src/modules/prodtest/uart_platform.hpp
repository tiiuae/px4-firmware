/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#pragma once

namespace prodtest
{
/** Spawn an independent echo task; return its task ID, or a negative error. */
int uart_spawn(int (*entry)(int, char **));
/** Check task existence conservatively; an uncertain result counts as running. */
bool uart_task_running(int task);
/**
 * Release the worker's inherited stdin/out/err before opening the test UART.
 * Must run in the independent task, never in the caller's descriptor group.
 * The worker uses no stdio and must not retain MAVLink shell pipe endpoints.
 * @return Zero on success, otherwise a negative errno value.
 */
int uart_detach_stdio();
}
