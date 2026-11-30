############################################################################
#
#   Copyright (c) 2026 Technology Innovation Institute. All rights reserved.
#
############################################################################

px4_add_module(
	MODULE modules__prodtest
	MAIN prodtest
	NO_DAEMON
	# Allow margin for protocol serialization, stdio and optional diagnostics.
	STACK_MAIN 3072
	SRCS
		prodtest_main.cpp
	DEPENDS
		arch_version
		# imxrt_gpiosetevent() used by the SPI IMU drivers for data-ready interrupts
		arch_io_pins
	)

# In a full image px4_task_spawn_cmd() / px4_get_taskname() (px4_layer) get
# pulled in by the daemon modules. Without them, the references from
# px4_platform and px4_work_queue appear after the last px4_layer occurrence on
# the link line and stay unresolved, so force the symbol in.
target_link_options(modules__prodtest INTERFACE -Wl,--undefined=px4_task_spawn_cmd)

# Keep development monitoring separate from GUID retrieval and compile it out
# entirely when disabled in the board configuration.
if(CONFIG_PRODTEST_LEAK_DIAGNOSTICS)
	target_sources(modules__prodtest PRIVATE leak_diagnostics.cpp)
	target_compile_definitions(modules__prodtest PRIVATE PRODTEST_LEAK_DIAGNOSTICS)
endif()
