cmake_minimum_required(VERSION 3.16)
project(prodtest_stage1_tests C CXX)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
enable_testing()
find_package(Threads REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set_source_files_properties(../sdcard.cpp PROPERTIES COMPILE_OPTIONS "-nostdinc++")
add_executable(sdcard_test sdcard_test.cpp ../sdcard.cpp)
target_include_directories(sdcard_test PRIVATE stubs)
# Linux exposes the same PROC_SUPER_MAGIC constant in linux/magic.h;
# NuttX's actual sys/statfs.h defines it directly for the firmware.
target_compile_options(sdcard_test PRIVATE -Wall -Wextra -Werror -UNDEBUG -include linux/magic.h)
target_link_libraries(sdcard_test PRIVATE Threads::Threads)
foreach(call stat statfs mount umount open write read fsync close fstat unlink)
	target_link_options(sdcard_test PRIVATE "-Wl,--wrap=${call}")
endforeach()
add_test(NAME sdcard_test COMMAND sdcard_test)
set_tests_properties(sdcard_test PROPERTIES TIMEOUT 20)

add_executable(eeprom_test eeprom_test.cpp ../eeprom.cpp)
set_source_files_properties(../eeprom.cpp ../eeprom_mtd.cpp PROPERTIES COMPILE_OPTIONS "-nostdinc++")
target_include_directories(eeprom_test PRIVATE stubs)
target_compile_options(eeprom_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_link_libraries(eeprom_test PRIVATE Threads::Threads)
add_test(NAME eeprom_service COMMAND eeprom_test)

set(pwm_default_header "${CMAKE_CURRENT_BINARY_DIR}/pwm_defaults.hpp")
add_custom_command(OUTPUT "${pwm_default_header}"
	COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/../generate_pwm_defaults.py"
		"${CMAKE_CURRENT_SOURCE_DIR}/../../../drivers/pwm_out/module.yaml" "${pwm_default_header}"
	DEPENDS ../generate_pwm_defaults.py ../../../drivers/pwm_out/module.yaml
	VERBATIM)
add_custom_target(prodtest_pwm_defaults DEPENDS "${pwm_default_header}")

# Each production board config is the source of its shell inheritance policy.
get_filename_component(PX4_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)

# Copy actual headers without adding NuttX's host-incompatible libc headers.
set(nuttx_include "${PX4_SOURCE_DIR}/platforms/nuttx/NuttX/nuttx/include")
foreach(header nuttx/mtd/mtd.h nuttx/fs/ioctl.h nuttx/serial/tioctl.h)
	configure_file("${nuttx_include}/${header}" "${CMAKE_CURRENT_BINARY_DIR}/eeprom_headers/${header}" COPYONLY)
endforeach()
foreach(board imxrt1180-evk salukini)
	if(board STREQUAL "salukini")
		set(eeprom_sizes native 64)
		set(eeprom_native_kbit 64)
		set(eeprom_bus 2)
	else()
		set(eeprom_sizes native 32 64)
		set(eeprom_native_kbit 32)
		set(eeprom_bus 3)
	endif()
	# Normal manifest sources must compile without the module's header directory.
	set(normal_manifest eeprom_manifest_${board}_normal)
	add_executable(${normal_manifest} eeprom_manifest_test.cpp
		"${PX4_SOURCE_DIR}/boards/ssrc/${board}/src/mtd.cpp")
	target_include_directories(${normal_manifest} PRIVATE eeprom_stubs
		"${PX4_SOURCE_DIR}/platforms/common/include" "${PX4_SOURCE_DIR}/boards/ssrc/${board}/src")
	target_compile_options(${normal_manifest} PRIVATE -Wall -Wextra -Werror -UNDEBUG
		-include "${CMAKE_CURRENT_SOURCE_DIR}/eeprom_stubs/nuttx/config.h")
	target_compile_definitions(${normal_manifest} PRIVATE TEST_EEPROM_NATIVE_KBIT=${eeprom_native_kbit})
	add_test(NAME ${normal_manifest} COMMAND ${normal_manifest})
	foreach(production ON OFF)
		add_test(NAME eeprom_configuration_${board}_${production}
			COMMAND ${CMAKE_COMMAND} -S ${CMAKE_CURRENT_SOURCE_DIR}/eeprom_configuration
			-B ${CMAKE_CURRENT_BINARY_DIR}/eeprom_configuration_${board}_${production}
			-DBOARD=${board} -DPRODTEST=${production})
	endforeach()
	foreach(size IN LISTS eeprom_sizes)
		foreach(profile prodtest default)
			set(target eeprom_board_${board}_${size}_${profile})
			add_executable(${target} eeprom_board_test.cpp
				"${PX4_SOURCE_DIR}/boards/ssrc/${board}/src/mtd.cpp" ../eeprom_mtd.cpp)
			target_include_directories(${target} PRIVATE eeprom_stubs
				"${CMAKE_CURRENT_BINARY_DIR}/eeprom_headers" "${PX4_SOURCE_DIR}/platforms/common/include"
				"${PX4_SOURCE_DIR}/boards/ssrc/${board}/src" "${CMAKE_CURRENT_SOURCE_DIR}/..")
			target_compile_options(${target} PRIVATE -Wall -Wextra -Werror -UNDEBUG
				-include "${CMAKE_CURRENT_SOURCE_DIR}/eeprom_stubs/nuttx/config.h")
			target_compile_definitions(${target} PRIVATE TEST_EEPROM_NATIVE_KBIT=${eeprom_native_kbit}
				TEST_EEPROM_BUS=${eeprom_bus})
			if(size STREQUAL "native")
				target_compile_definitions(${target} PRIVATE TEST_EEPROM_NATIVE=1)
			else()
				target_compile_definitions(${target} PRIVATE CONFIG_AT24XX_SIZE=${size})
			endif()
			if(profile STREQUAL "prodtest")
				target_compile_definitions(${target} PRIVATE CONFIG_MODULES_PRODTEST=1)
			endif()
			add_test(NAME ${target} COMMAND ${target})
		endforeach()
	endforeach()
endforeach()

foreach(board salukini imxrt1180-evk)
	set(prodtest_defconfig "${PX4_SOURCE_DIR}/boards/ssrc/${board}/nuttx-config/prodtest/defconfig")
	set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${prodtest_defconfig}")
	file(STRINGS "${prodtest_defconfig}" stdio_cloning REGEX "^CONFIG_FDCLONE_STDIO=y$")
	file(STRINGS "${prodtest_defconfig}" retained_children REGEX "^CONFIG_SCHED_(HAVE_PARENT|CHILD_STATUS)=y$")
	if(NOT stdio_cloning OR retained_children)
		message(FATAL_ERROR "${board} prodtest requires stdio-only fd cloning without child retention")
	endif()
	file(STRINGS "${prodtest_defconfig}" custom_board REGEX "^CONFIG_ARCH_BOARD_CUSTOM_DIR=")
	if(NOT custom_board STREQUAL "CONFIG_ARCH_BOARD_CUSTOM_DIR=\"../../../../boards/ssrc/${board}/nuttx-config\"")
		message(FATAL_ERROR "${board} prodtest must use its own NuttX board directory")
	endif()
	file(READ "${PX4_SOURCE_DIR}/boards/ssrc/${board}/prodtest.px4board" production_board)
	foreach(required CONFIG_MODULES_PRODTEST=y CONFIG_DRIVERS_PWM_OUT=n CONFIG_DRIVERS_DSHOT=n
		CONFIG_SYSTEMCMDS_ACTUATOR_TEST=n CONFIG_MODULES_COMMANDER=n)
		string(FIND "${production_board}" "${required}\n" setting)
		if(setting LESS 0)
			message(FATAL_ERROR "${board} prodtest requires ${required}")
		endif()
	endforeach()
endforeach()

add_executable(status_test status_test.cpp)
target_include_directories(status_test PRIVATE stubs)
target_compile_options(status_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME status COMMAND status_test)
add_executable(shell_lifecycle_test shell_lifecycle_test.cpp)
target_include_directories(shell_lifecycle_test PRIVATE stubs)
target_compile_definitions(shell_lifecycle_test PRIVATE __PX4_NUTTX PRODTEST_TEST_FDCLONE_STDIO)
target_compile_options(shell_lifecycle_test PRIVATE -Wall -Wextra -Werror -Wno-unused-parameter -UNDEBUG)
add_test(NAME shell_lifecycle COMMAND shell_lifecycle_test)

# Exercise the real CLI and diagnostic collector with monitoring enabled;
# status_test above still verifies the exact disabled-build output.
add_executable(status_diagnostics_test status_test.cpp ../leak_diagnostics.cpp)
target_include_directories(status_diagnostics_test PRIVATE diagnostic_stubs stubs)
target_compile_definitions(status_diagnostics_test PRIVATE PRODTEST_LEAK_DIAGNOSTICS CONFIG_STACK_COLORATION=1)
# PX4_INFO_RAW can route through px4_log_raw(), whose vsnprintf buffer is
# sizeof(log_message_s::text). Check each write against the real message size.
set(log_message_definition "${PX4_SOURCE_DIR}/msg/LogMessage.msg")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${log_message_definition}")
file(READ "${log_message_definition}" log_message)
string(REGEX MATCH "char\\[([0-9]+)\\] text" log_text "${log_message}")
if(NOT log_text)
	message(FATAL_ERROR "Cannot determine PX4 raw logging buffer size")
endif()
target_compile_definitions(status_diagnostics_test PRIVATE PRODTEST_TEST_RAW_LOG_BUFFER_SIZE=${CMAKE_MATCH_1})
target_compile_options(status_diagnostics_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME status_diagnostics COMMAND status_diagnostics_test)

# Monitoring still builds and reports unavailable if stack coloration is absent.
add_executable(status_diagnostics_no_coloration_test status_test.cpp ../leak_diagnostics.cpp)
target_include_directories(status_diagnostics_no_coloration_test PRIVATE diagnostic_stubs stubs)
target_compile_definitions(status_diagnostics_no_coloration_test PRIVATE
	PRODTEST_LEAK_DIAGNOSTICS PRODTEST_TEST_RAW_LOG_BUFFER_SIZE=${CMAKE_MATCH_1})
target_compile_options(status_diagnostics_no_coloration_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME status_diagnostics_no_coloration COMMAND status_diagnostics_no_coloration_test)

foreach(diagnostics ON OFF)
	add_test(NAME configuration_diagnostics_${diagnostics}
		COMMAND ${CMAKE_COMMAND}
		-S ${CMAKE_CURRENT_SOURCE_DIR}/configuration
		-B ${CMAKE_CURRENT_BINARY_DIR}/configuration_${diagnostics}
		-DDIAGNOSTICS=${diagnostics})
endforeach()

# Run protocol fixtures with diagnostics both enabled and disabled.
add_test(NAME protocol COMMAND status_test protocol)
add_test(NAME protocol_diagnostics COMMAND status_diagnostics_test protocol)
add_test(NAME protocol_diagnostics_no_coloration COMMAND status_diagnostics_no_coloration_test protocol)

foreach(cli_target status_test status_diagnostics_test status_diagnostics_no_coloration_test)
	# Use PX4's real atomic API, not the host's richer C++ <atomic> library.
	target_include_directories(${cli_target} PRIVATE "${PX4_SOURCE_DIR}/platforms/common/include")
	target_link_libraries(${cli_target} PRIVATE Threads::Threads)
	target_sources(${cli_target} PRIVATE ../pwm.cpp)
	add_dependencies(${cli_target} prodtest_pwm_defaults)
	target_include_directories(${cli_target} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
endforeach()

add_test(NAME protocol_diag_disabled COMMAND status_test diag)
add_test(NAME protocol_diag_enabled COMMAND status_diagnostics_test diag)
add_test(NAME protocol_diag_no_coloration COMMAND status_diagnostics_no_coloration_test diag)

add_test(NAME rtc_cli COMMAND status_test rtc)
add_test(NAME rtc_cli_diagnostics COMMAND status_diagnostics_test rtc)
add_test(NAME rtc_cli_no_coloration COMMAND status_diagnostics_no_coloration_test rtc)

foreach(cli_target status_test status_diagnostics_test status_diagnostics_no_coloration_test)
	add_test(NAME uart_dispatch_${cli_target} COMMAND ${cli_target} uart)
	add_test(NAME reversetext_${cli_target} COMMAND ${cli_target} reversetext)
endforeach()

add_executable(can_dispatch_test status_test.cpp ../pwm.cpp)
add_dependencies(can_dispatch_test prodtest_pwm_defaults)
target_include_directories(can_dispatch_test PRIVATE stubs "${CMAKE_CURRENT_BINARY_DIR}"
	"${PX4_SOURCE_DIR}/platforms/common/include")
target_compile_definitions(can_dispatch_test PRIVATE PRODTEST_CAN_EVK)
target_compile_options(can_dispatch_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_link_libraries(can_dispatch_test PRIVATE Threads::Threads)
add_test(NAME can_dispatch COMMAND can_dispatch_test can)

add_executable(eeprom_dispatch_test status_test.cpp ../pwm.cpp)
add_dependencies(eeprom_dispatch_test prodtest_pwm_defaults)
target_include_directories(eeprom_dispatch_test PRIVATE stubs "${CMAKE_CURRENT_BINARY_DIR}"
	"${PX4_SOURCE_DIR}/platforms/common/include")
target_compile_definitions(eeprom_dispatch_test PRIVATE PRODTEST_EEPROM)
target_compile_options(eeprom_dispatch_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_link_libraries(eeprom_dispatch_test PRIVATE Threads::Threads)
add_test(NAME eeprom_dispatch COMMAND eeprom_dispatch_test eeprom)

foreach(diagnostics ON OFF)
	set(sdcard_cli sdcard_dispatch_${diagnostics})
	add_executable(${sdcard_cli} status_test.cpp ../pwm.cpp)
	add_dependencies(${sdcard_cli} prodtest_pwm_defaults)
	target_include_directories(${sdcard_cli} PRIVATE stubs "${CMAKE_CURRENT_BINARY_DIR}"
		"${PX4_SOURCE_DIR}/platforms/common/include")
	if(diagnostics)
		target_sources(${sdcard_cli} PRIVATE ../leak_diagnostics.cpp)
		target_include_directories(${sdcard_cli} PRIVATE diagnostic_stubs)
		target_compile_definitions(${sdcard_cli} PRIVATE PRODTEST_LEAK_DIAGNOSTICS CONFIG_STACK_COLORATION=1)
	endif()
	target_compile_options(${sdcard_cli} PRIVATE -Wall -Wextra -Werror -UNDEBUG)
	target_link_libraries(${sdcard_cli} PRIVATE Threads::Threads)
	add_test(NAME ${sdcard_cli} COMMAND ${sdcard_cli} sdcard)
endforeach()

add_test(NAME debug_uart_host COMMAND ${Python3_EXECUTABLE} -m unittest production_test.test_debug_uart)
set_tests_properties(debug_uart_host PROPERTIES WORKING_DIRECTORY "${PX4_SOURCE_DIR}" TIMEOUT 20)

add_executable(uart_test uart_test.cpp ../uart.cpp)
set_source_files_properties(../uart.cpp ../uart_ports.cpp ../uart_nuttx.cpp
	PROPERTIES COMPILE_OPTIONS "-nostdinc++")
target_include_directories(uart_test PRIVATE stubs)
target_link_libraries(uart_test PRIVATE Threads::Threads)
target_compile_options(uart_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
foreach(call open close tcgetattr tcsetattr tcflush write)
	target_link_options(uart_test PRIVATE "-Wl,--wrap=${call}")
endforeach()
add_test(NAME uart_service COMMAND uart_test)
add_test(NAME uart_restore_failure COMMAND uart_test cleanup)
add_test(NAME uart_close_failure COMMAND uart_test close)
add_test(NAME uart_flush_failure COMMAND uart_test flush)
set_tests_properties(uart_service uart_restore_failure uart_close_failure uart_flush_failure PROPERTIES TIMEOUT 20)

add_test(NAME uart_host COMMAND ${Python3_EXECUTABLE} -m unittest production_test.test_uart_echo)
set_tests_properties(uart_host PROPERTIES WORKING_DIRECTORY "${PX4_SOURCE_DIR}" TIMEOUT 20)

add_executable(can_test can_test.cpp ../can.cpp)
set_source_files_properties(../can.cpp ../can_nuttx.cpp PROPERTIES COMPILE_OPTIONS "-nostdinc++")
target_include_directories(can_test PRIVATE stubs)
target_link_libraries(can_test PRIVATE Threads::Threads)
target_compile_options(can_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME can_service COMMAND can_test)
add_test(NAME can_cleanup_failure COMMAND can_test cleanup)
set_tests_properties(can_service can_cleanup_failure PROPERTIES TIMEOUT 15)
add_test(NAME can_host COMMAND ${Python3_EXECUTABLE} -m unittest production_test.test_can_echo)
set_tests_properties(can_host PROPERTIES WORKING_DIRECTORY "${PX4_SOURCE_DIR}" TIMEOUT 20)

# Native API fixture catches ABI/process/cleanup failures without USB hardware.
add_library(icp_sdk_fixture SHARED icp_sdk_fixture.cpp)
target_compile_options(icp_sdk_fixture PRIVATE -Wall -Wextra -Werror -Wno-unused-parameter)
add_test(NAME can_native_host COMMAND ${CMAKE_COMMAND} -E env
	"ICP_SDK_FIXTURE=$<TARGET_FILE:icp_sdk_fixture>"
	${Python3_EXECUTABLE} -m unittest production_test.test_can_native)
set_tests_properties(can_native_host PROPERTIES WORKING_DIRECTORY "${PX4_SOURCE_DIR}" TIMEOUT 60)

add_executable(can_nuttx_test can_nuttx_test.cpp ../can_nuttx.cpp)
target_include_directories(can_nuttx_test PRIVATE can_stubs stubs
	"${PX4_SOURCE_DIR}/boards/ssrc/imxrt1180-evk/src")
target_compile_options(can_nuttx_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
foreach(call kill socket close fcntl ioctl setsockopt bind recv send)
	target_link_options(can_nuttx_test PRIVATE "-Wl,--wrap=${call}")
endforeach()
add_test(NAME can_nuttx_adapter COMMAND can_nuttx_test)
foreach(failure busy partial activation hardware timing close)
	add_test(NAME can_nuttx_${failure} COMMAND can_nuttx_test ${failure})
endforeach()

add_executable(uart_nuttx_test uart_nuttx_test.cpp ../uart_nuttx.cpp)
target_include_directories(uart_nuttx_test PRIVATE stubs)
target_compile_options(uart_nuttx_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_link_options(uart_nuttx_test PRIVATE -Wl,--wrap=kill -Wl,--wrap=close)
add_test(NAME uart_nuttx_adapter COMMAND uart_nuttx_test)
foreach(board evk salukini)
	add_executable(uart_ports_${board}_test uart_ports_test.cpp ../uart_ports.cpp)
	target_include_directories(uart_ports_${board}_test PRIVATE stubs)
	target_compile_options(uart_ports_${board}_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
	if(board STREQUAL "evk")
		target_compile_definitions(uart_ports_${board}_test PRIVATE PRODTEST_UART_EVK)
	endif()
	add_test(NAME uart_ports_${board} COMMAND uart_ports_${board}_test)
endforeach()

add_test(NAME pwm_cli COMMAND status_test pwm)
add_test(NAME pwm_cli_diagnostics COMMAND status_diagnostics_test pwm)
add_test(NAME pwm_protocol COMMAND status_test pwm-protocol)
add_test(NAME pwm_protocol_diagnostics COMMAND status_diagnostics_test pwm-protocol)
add_test(NAME pwm_protocol_no_coloration COMMAND status_diagnostics_no_coloration_test pwm-protocol)

# Compile the actual adapter with the real RT1180 register/pinset headers.
# Only MMIO, clock, IRQ and low-level allocation/compare calls are fixtures.
configure_file("${PX4_SOURCE_DIR}/platforms/nuttx/NuttX/nuttx/arch/arm/include/imxrt/chip.h"
	"${CMAKE_CURRENT_BINARY_DIR}/pwm_arch/arch/imxrt/chip.h" COPYONLY)
set_source_files_properties(../sdcard_imxrt.cpp PROPERTIES COMPILE_OPTIONS "-nostdinc++")
add_executable(sdcard_imxrt_test sdcard_imxrt_test.cpp ../sdcard_imxrt.cpp)
target_include_directories(sdcard_imxrt_test PRIVATE pwm_stubs stubs
	"${CMAKE_CURRENT_BINARY_DIR}/pwm_arch"
	"${PX4_SOURCE_DIR}/platforms/nuttx/NuttX/nuttx/arch/arm/src/imxrt")
target_compile_options(sdcard_imxrt_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME sdcard_imxrt COMMAND sdcard_imxrt_test)
# Match the firmware's standard C++ header restriction for the actual adapter.
# Test fixtures themselves use host standard-library containers.
set_source_files_properties(../pwm_imxrt.cpp PROPERTIES COMPILE_OPTIONS "-nostdinc++")
foreach(channels 4 12)
	add_executable(pwm_hardware_${channels}_test pwm_hardware_test.cpp ../pwm_imxrt.cpp)
	add_dependencies(pwm_hardware_${channels}_test prodtest_pwm_defaults)
	target_include_directories(pwm_hardware_${channels}_test PRIVATE pwm_stubs stubs
		"${CMAKE_CURRENT_BINARY_DIR}"
		"${CMAKE_CURRENT_BINARY_DIR}/pwm_arch"
		"${PX4_SOURCE_DIR}/platforms/nuttx/NuttX/nuttx/arch/arm/src/imxrt"
	)
	target_compile_options(pwm_hardware_${channels}_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
	target_compile_definitions(pwm_hardware_${channels}_test PRIVATE TEST_PWM_CHANNELS=${channels})
	foreach(first pulse zero off)
		add_test(NAME pwm_hardware_${channels}_first_${first} COMMAND pwm_hardware_${channels}_test ${first})
	endforeach()
endforeach()
add_test(NAME pwm_defaults COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/pwm_defaults_test.py")

# Exercise EVK startup and GPIO descriptor compatibility against real RT118x
# register/pin definitions. MMIO and original driver registration are fixtures.
configure_file("${PX4_SOURCE_DIR}/boards/ssrc/imxrt1180-evk/nuttx-config/include/board.h"
	"${CMAKE_CURRENT_BINARY_DIR}/can_arch/arch/board/board.h" COPYONLY)
add_executable(can_board_test can_board_test.cpp
	"${PX4_SOURCE_DIR}/boards/ssrc/imxrt1180-evk/src/can.c")
target_include_directories(can_board_test PRIVATE board_can_stubs
	"${CMAKE_CURRENT_BINARY_DIR}/can_arch" "${CMAKE_CURRENT_BINARY_DIR}/pwm_arch"
	"${PX4_SOURCE_DIR}/boards/ssrc/imxrt1180-evk/src"
	"${PX4_SOURCE_DIR}/platforms/nuttx/NuttX/nuttx/arch/arm/src/imxrt")
target_compile_options(can_board_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_link_options(can_board_test PRIVATE "-Wl,--wrap=imxrt_config_gpio")
foreach(scenario normal gate disable reset freeze registration)
	add_test(NAME can_board_${scenario} COMMAND can_board_test ${scenario})
endforeach()

foreach(board salukini imxrt1180-evk)
	add_test(NAME configuration_board_${board}
		COMMAND ${CMAKE_COMMAND} -S ${CMAKE_CURRENT_SOURCE_DIR}/configuration
		-B ${CMAKE_CURRENT_BINARY_DIR}/configuration_board_${board}
		-DDIAGNOSTICS=OFF -DPX4_BOARD=ssrc_${board})
endforeach()

foreach(board ssrc_saluki-v3 other_salukini)
	add_test(NAME configuration_reject_${board}
		COMMAND ${CMAKE_COMMAND}
		-DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/configuration
		-DBINARY_DIR=${CMAKE_CURRENT_BINARY_DIR}/configuration_reject_${board}
		-DBOARD=${board} "-DEXPECTED=prodtest supports only"
		-P ${CMAKE_CURRENT_SOURCE_DIR}/configuration/expect_failure.cmake)
endforeach()
add_test(NAME configuration_pwm_conflict
	COMMAND ${CMAKE_COMMAND}
	-DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/configuration
	-DBINARY_DIR=${CMAKE_CURRENT_BINARY_DIR}/configuration_pwm_conflict
	-DBOARD=ssrc_salukini -DPWM_OUT=ON "-DEXPECTED=prodtest PWM requires"
	-P ${CMAKE_CURRENT_SOURCE_DIR}/configuration/expect_failure.cmake)

# The minimal image has no mixer. Compile the actual HIL telemetry stream with
# its motor constants sourced from the real uORB message, not generated mixer enums.
file(READ "${PX4_SOURCE_DIR}/msg/versioned/ActuatorMotors.msg" motor_message)
set(motor_constants "#pragma once\n#include <stdint.h>\nstruct actuator_motors_s {\n")
foreach(constant ACTUATOR_FUNCTION_MOTOR1 NUM_CONTROLS)
	string(REGEX MATCH "uint8[ \t]+${constant}[ \t]*=[ \t]*([0-9]+)" definition "${motor_message}")
	if(NOT definition)
		message(FATAL_ERROR "Missing ${constant} in ActuatorMotors.msg")
	endif()
	string(APPEND motor_constants "static constexpr uint8_t ${constant} = ${CMAKE_MATCH_1};\n")
endforeach()
string(APPEND motor_constants "};\n")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/hil_motor_constants.hpp" "${motor_constants}")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${PX4_SOURCE_DIR}/msg/versioned/ActuatorMotors.msg")
add_executable(mavlink_hil_test mavlink_hil_test.cpp)
target_include_directories(mavlink_hil_test PRIVATE mavlink_hil_stubs "${CMAKE_CURRENT_BINARY_DIR}")
target_compile_options(mavlink_hil_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME mavlink_hil_without_mixer COMMAND mavlink_hil_test)

foreach(cli_target status_test status_diagnostics_test status_diagnostics_no_coloration_test
	can_dispatch_test eeprom_dispatch_test sdcard_dispatch_ON sdcard_dispatch_OFF)
	target_sources(${cli_target} PRIVATE ../rtc.cpp)
endforeach()

set_source_files_properties(../rtc.cpp ../rtc_imxrt.cpp PROPERTIES COMPILE_OPTIONS "-nostdinc++")
add_executable(rtc_hardware_test rtc_hardware_test.cpp ../rtc.cpp ../rtc_imxrt.cpp)
target_include_directories(rtc_hardware_test PRIVATE pwm_stubs stubs)
target_compile_options(rtc_hardware_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME rtc_hardware COMMAND rtc_hardware_test)
set_tests_properties(rtc_hardware rtc_cli rtc_cli_diagnostics rtc_cli_no_coloration PROPERTIES TIMEOUT 10)

foreach(board imxrt1180-evk salukini)
	set(phy_test phy_${board})
	add_executable(${phy_test} phy_test.cpp ../phy.cpp ../phy_rtl8211f.cpp ../phy_dp83867.cpp
		"${PX4_SOURCE_DIR}/boards/ssrc/${board}/src/prodtest_phy.cpp")
	target_include_directories(${phy_test} PRIVATE stubs ..)
	target_compile_options(${phy_test} PRIVATE -Wall -Wextra -Werror -UNDEBUG)
	if(board STREQUAL "salukini")
		target_compile_definitions(${phy_test} PRIVATE TEST_SALUKINI)
	endif()
	add_test(NAME ${phy_test} COMMAND ${phy_test})
endforeach()

set(phy_fixture "${CMAKE_CURRENT_BINARY_DIR}/phy_fixture")
execute_process(COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/prepare_phy_fixture.py"
	"${PX4_SOURCE_DIR}" "${phy_fixture}" RESULT_VARIABLE phy_fixture_result)
if(NOT phy_fixture_result EQUAL 0)
	message(FATAL_ERROR "Production PHY patch fixture preparation failed")
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
	"${PX4_SOURCE_DIR}/Tools/prodtest/patches/netc-prodtest.patch"
	"${PX4_SOURCE_DIR}/Tools/prodtest/patches/netc-prodtest.json")
add_test(NAME phy_build_staging
	COMMAND ${Python3_EXECUTABLE} -m unittest Tools.prodtest.test_build_phy)
set_tests_properties(phy_build_staging PROPERTIES WORKING_DIRECTORY "${PX4_SOURCE_DIR}")
add_executable(phy_driver_test phy_driver_test.c)
target_include_directories(phy_driver_test PRIVATE phy_stubs "${phy_fixture}" "${phy_fixture}/include")
target_compile_options(phy_driver_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME phy_driver COMMAND phy_driver_test)
add_executable(phy_init_test phy_init_test.c "${phy_fixture}/drivers/net/phy/rtl8211f.c")
target_include_directories(phy_init_test PRIVATE phy_stubs pwm_stubs)
target_include_directories(phy_init_test SYSTEM PRIVATE "${phy_fixture}/include")
target_compile_definitions(phy_init_test PRIVATE FAR= OK=0 CONFIG_IMXRT_NETC_PRODTEST=1)
target_compile_options(phy_init_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME phy_reset_initialization COMMAND phy_init_test)
add_executable(phy_adapter_test phy_adapter_test.cpp ../phy_nuttx.cpp)
target_include_directories(phy_adapter_test PRIVATE pwm_stubs stubs "${phy_fixture}/include")
target_compile_definitions(phy_adapter_test PRIVATE CONFIG_IMXRT_NETC_PRODTEST=1)
target_compile_options(phy_adapter_test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME phy_adapter COMMAND phy_adapter_test)
foreach(cli status_test status_diagnostics_test status_diagnostics_no_coloration_test)
	add_test(NAME phy_cli_${cli} COMMAND ${cli} phy)
endforeach()
set_tests_properties(phy_imxrt1180-evk phy_salukini phy_driver PROPERTIES TIMEOUT 10)
