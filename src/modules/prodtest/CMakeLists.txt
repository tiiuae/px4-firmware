############################################################################
#
#   Copyright (c) 2026 Technology Innovation Institute. All rights reserved.
#
############################################################################

# One product boundary for the whole application; supported tests are always included.
if(NOT "${PX4_BOARD}" STREQUAL "ssrc_salukini" AND NOT "${PX4_BOARD}" STREQUAL "ssrc_imxrt1180-evk")
	message(FATAL_ERROR "prodtest supports only ssrc_salukini and ssrc_imxrt1180-evk (got '${PX4_BOARD}')")
endif()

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

if(CONFIG_DRIVERS_PWM_OUT OR CONFIG_SYSTEMCMDS_ACTUATOR_TEST OR CONFIG_DRIVERS_DSHOT)
	message(FATAL_ERROR "prodtest PWM requires pwm_out, actuator_test and DShot disabled")
endif()
set(pwm_default_header "${CMAKE_CURRENT_BINARY_DIR}/pwm_defaults.hpp")
add_custom_command(OUTPUT "${pwm_default_header}"
	COMMAND ${PYTHON_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/generate_pwm_defaults.py"
		"${PX4_SOURCE_DIR}/src/drivers/pwm_out/module.yaml" "${pwm_default_header}"
	DEPENDS generate_pwm_defaults.py "${PX4_SOURCE_DIR}/src/drivers/pwm_out/module.yaml"
	VERBATIM)
target_sources(modules__prodtest PRIVATE pwm.cpp pwm_imxrt.cpp "${pwm_default_header}")
target_sources(modules__prodtest PRIVATE uart.cpp uart_ports.cpp uart_nuttx.cpp)
target_compile_definitions(modules__prodtest PRIVATE PRODTEST_EEPROM)
target_sources(modules__prodtest PRIVATE eeprom.cpp eeprom_mtd.cpp)
target_sources(modules__prodtest PRIVATE sdcard.cpp sdcard_imxrt.cpp)
target_sources(modules__prodtest PRIVATE rtc.cpp rtc_imxrt.cpp)
target_sources(modules__prodtest PRIVATE phy.cpp phy_nuttx.cpp phy_rtl8211f.cpp phy_dp83867.cpp
	"${PX4_BOARD_DIR}/src/prodtest_phy.cpp")
target_include_directories(modules__prodtest PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(modules__prodtest PRIVATE "${PX4_BOARD_DIR}/src")
if("${PX4_BOARD}" STREQUAL "ssrc_imxrt1180-evk")
	target_compile_definitions(modules__prodtest PRIVATE PRODTEST_UART_EVK)
	target_compile_definitions(modules__prodtest PRIVATE PRODTEST_CAN_EVK)
	target_sources(modules__prodtest PRIVATE can.cpp can_nuttx.cpp)
endif()
target_include_directories(modules__prodtest PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")

# Keep development monitoring separate from GUID retrieval and compile it out
# entirely when disabled in the board configuration.
if(CONFIG_PRODTEST_LEAK_DIAGNOSTICS)
	target_sources(modules__prodtest PRIVATE leak_diagnostics.cpp)
	target_compile_definitions(modules__prodtest PRIVATE PRODTEST_LEAK_DIAGNOSTICS)
endif()
