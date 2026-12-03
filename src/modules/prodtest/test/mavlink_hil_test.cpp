// Compile and exercise the real HIL stream without mixer headers or flight modules.
#include <assert.h>
#include <string.h>
#include <memory>
#include "hil_fixture.hpp"
#include "../../mavlink/streams/HIL_ACTUATOR_CONTROLS.hpp"

const orb_metadata meta_actuator_outputs{}, meta_actuator_outputs_sim{}, meta_actuator_test{},
      meta_vehicle_status{}, meta_vehicle_thrust_setpoint{}, meta_vehicle_torque_setpoint{}, meta_vehicle_control_mode{};
actuator_outputs_s sample_outputs{};
bool outputs_available;
static int32_t functions[16];
static mavlink_hil_actuator_controls_t sent;
static unsigned sends;

param_t param_find(const char *name)
{
	int index;
	return sscanf(name, "PWM_MAIN_FUNC%d", &index) == 1 && index >= 1 && index <= 16 ? index - 1 : PARAM_INVALID;
}
int param_get(param_t handle, void *value)
{
	if (handle == PARAM_INVALID) { return -1; }
	*static_cast<int32_t *>(value) = functions[handle];
	return 0;
}
void mavlink_msg_hil_actuator_controls_send_struct(unsigned channel, const mavlink_hil_actuator_controls_t *message)
{
	assert(channel == 0);
	sent = *message;
	++sends;
}
int main()
{
	// Non-motor, first/last motor, just past last motor, servo, disabled.
	const int first = actuator_motors_s::ACTUATOR_FUNCTION_MOTOR1;
	const int end = first + actuator_motors_s::NUM_CONTROLS;
	functions[0] = first - 1;
	functions[1] = first;
	functions[2] = end - 1;
	functions[3] = end;
	functions[4] = 201;
	Mavlink mavlink;
	std::unique_ptr<MavlinkStream> stream(MavlinkStreamHILActuatorControls::new_instance(&mavlink));
	assert(strcmp(stream->get_name(), "HIL_ACTUATOR_CONTROLS") == 0);
	assert(stream->get_size() == 0 && !stream->send() && sends == 0);
	outputs_available = true;
	sample_outputs.timestamp = 123456;
	for (unsigned i = 0; i < 16; ++i) { sample_outputs.output[i] = float(i) / 16; }
	assert(stream->send() && sends == 1);
	assert(sent.flags == ((1ULL << 1) | (1ULL << 2)));
	assert(sent.time_usec == sample_outputs.timestamp);
	assert(sent.mode == MAV_MODE_FLAG_CUSTOM_MODE_ENABLED);
	for (unsigned i = 0; i < 16; ++i) { assert(sent.controls[i] == sample_outputs.output[i]); }
	puts("MAVLink HIL stream builds without mixer and preserves motor-range flags/output data");
}
