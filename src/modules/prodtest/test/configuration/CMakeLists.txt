cmake_minimum_required(VERSION 3.16)
project(prodtest_configuration_check LANGUAGES CXX)

get_filename_component(PX4_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../../.." ABSOLUTE)
set(PRODTEST_DIR "${PX4_SOURCE_DIR}/src/modules/prodtest")

# Use the option actually declared by the module, so reintroducing the
# reserved MODULES_ prefix reproduces the production configuration failure.
file(READ "${PRODTEST_DIR}/Kconfig" prodtest_kconfig)
string(REGEX MATCH "config ([A-Z0-9_]*LEAK_DIAGNOSTICS)" diagnostic_option "${prodtest_kconfig}")
if(NOT diagnostic_option)
	message(FATAL_ERROR "Missing leak diagnostic option")
endif()
set(diagnostic_symbol "CONFIG_${CMAKE_MATCH_1}")
set(BOARD_CONFIG "${CMAKE_CURRENT_BINARY_DIR}/boardconfig")
file(WRITE "${BOARD_CONFIG}" "CONFIG_MODULES_PRODTEST=y\n")
if(DIAGNOSTICS)
	file(APPEND "${BOARD_CONFIG}" "${diagnostic_symbol}=y\n")
else()
	file(APPEND "${BOARD_CONFIG}" "# ${diagnostic_symbol} is not set\n")
endif()

# Run the repository's real board-option import/module discovery loop.
# Kconfig generation and the ARM toolchain are unnecessary for this fixture.
file(READ "${PX4_SOURCE_DIR}/cmake/kconfig.cmake" px4_kconfig)
string(FIND "${px4_kconfig}" "# parse board config options for cmake" importer_begin)
string(FIND "${px4_kconfig}" "\n\tif (CONFIG_BOARD_PROTECTED)" importer_end)
if(importer_begin LESS 0 OR importer_end LESS importer_begin)
	message(FATAL_ERROR "Cannot locate PX4 board configuration importer")
endif()
math(EXPR importer_length "${importer_end} - ${importer_begin}")
string(SUBSTRING "${px4_kconfig}" ${importer_begin} ${importer_length} importer)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/import.cmake" "${importer}")
include("${CMAKE_CURRENT_BINARY_DIR}/import.cmake")
if(NOT "${config_module_list}" STREQUAL "modules/prodtest")
	message(FATAL_ERROR "Unexpected module discovery: ${config_module_list}")
endif()

# Execute the real module CMakeLists with only platform-specific module
# creation replaced. Inspect the resulting target; no firmware is compiled.
function(px4_add_module)
	cmake_parse_arguments(M "NO_DAEMON" "MODULE;MAIN;STACK_MAIN" "SRCS;DEPENDS" ${ARGN})
	add_library(${M_MODULE} OBJECT EXCLUDE_FROM_ALL ${M_SRCS})
	set_property(TARGET ${M_MODULE} PROPERTY TEST_MODULE_DEPENDS "${M_DEPENDS}")
	set_property(TARGET ${M_MODULE} PROPERTY TEST_STACK_MAIN "${M_STACK_MAIN}")
endfunction()
add_subdirectory("${PRODTEST_DIR}" module)
get_target_property(module_sources modules__prodtest SOURCES)
get_target_property(module_definitions modules__prodtest COMPILE_DEFINITIONS)
list(FIND module_sources "leak_diagnostics.cpp" diagnostic_source)
list(FIND module_definitions "PRODTEST_LEAK_DIAGNOSTICS" diagnostic_definition)
if(DIAGNOSTICS)
	if(diagnostic_source LESS 0 OR diagnostic_definition LESS 0)
		message(FATAL_ERROR "Enabled diagnostics missing source or definition")
	endif()
else()
	if(NOT diagnostic_source LESS 0 OR NOT diagnostic_definition LESS 0)
		message(FATAL_ERROR "Disabled diagnostics still included")
	endif()
endif()

# The direct GUID API comes from arch_version; subprocess sources are obsolete.
get_target_property(module_dependencies modules__prodtest TEST_MODULE_DEPENDS)
list(FIND module_dependencies "arch_version" identity_library)
list(FIND module_sources "executor.cpp" subprocess_source)
if(identity_library LESS 0 OR NOT subprocess_source LESS 0)
	message(FATAL_ERROR "prodtest must depend on arch_version without an executor")
endif()

# Preserve room for the protocol/stdio/diagnostic path in both build variants.
get_target_property(module_stack modules__prodtest TEST_STACK_MAIN)
if(NOT module_stack STREQUAL "3072")
	message(FATAL_ERROR "prodtest requires a 3072-byte main stack")
endif()
