cmake_minimum_required(VERSION 3.16)
project(prodtest_stage1_tests CXX)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
enable_testing()
find_package(Threads REQUIRED)

# Each production board config is the source of its shell inheritance policy.
get_filename_component(PX4_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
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
endforeach()

add_test(NAME protocol_diag_disabled COMMAND status_test diag)
add_test(NAME protocol_diag_enabled COMMAND status_diagnostics_test diag)
add_test(NAME protocol_diag_no_coloration COMMAND status_diagnostics_no_coloration_test diag)
