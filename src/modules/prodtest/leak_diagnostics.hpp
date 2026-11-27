/****************************************************************************
 * Copyright (c) 2026 Technology Innovation Institute. All rights reserved.
 ****************************************************************************/
#pragma once

namespace prodtest
{
struct HeapSnapshot {
	int used_bytes;
	int free_bytes;
	int largest_free_bytes;
	int peak_used_bytes;
};

// Current user-heap values and allocator high-water mark since boot.
HeapSnapshot sample_heap();

// Development-only suffix for the manual ver result. No newline or verdict.
void print_leak_diagnostics(const HeapSnapshot &entry, const HeapSnapshot &exit);

// Current task's stack high-water usage so far; no newline or verdict.
void print_stack_diagnostics(const char *separator = ", ");
}
