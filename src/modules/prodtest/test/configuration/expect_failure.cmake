# Exercise the real entry point and require the intended rejection, rather
# than treating any configure failure as a passing negative test.
execute_process(
	COMMAND "${CMAKE_COMMAND}" -S "${SOURCE_DIR}" -B "${BINARY_DIR}"
		"-DPX4_BOARD=${BOARD}" -DDIAGNOSTICS=OFF "-DCONFIG_DRIVERS_PWM_OUT=${PWM_OUT}"
	RESULT_VARIABLE status
	OUTPUT_VARIABLE output
	ERROR_VARIABLE errors
)
if(status EQUAL 0)
	message(FATAL_ERROR "Configuration unexpectedly accepted: ${BOARD}")
endif()
string(FIND "${output}\n${errors}" "${EXPECTED}" rejection)
if(rejection LESS 0)
	message(FATAL_ERROR "Configuration failed for an unexpected reason:\n${output}\n${errors}")
endif()
