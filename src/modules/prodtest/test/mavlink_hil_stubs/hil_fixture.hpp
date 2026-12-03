#pragma once
#include <stdint.h>
#include <stdio.h>

using param_t = int;
constexpr param_t PARAM_INVALID = -1;
param_t param_find(const char *);
int param_get(param_t, void *);

// Only fields read by HIL_ACTUATOR_CONTROLS; definitions match the .msg sources.
struct actuator_outputs_s {
	static constexpr uint8_t NUM_ACTUATOR_OUTPUTS = 16;
	uint64_t timestamp;
	float output[NUM_ACTUATOR_OUTPUTS];
};
struct actuator_test_s { uint8_t action; };
struct vehicle_control_mode_s {
	bool flag_control_auto_enabled, flag_control_manual_enabled, flag_control_attitude_enabled;
};
struct vehicle_status_s {
	static constexpr uint8_t ARMING_STATE_ARMED = 2, HIL_STATE_ON = 1, NAVIGATION_STATE_AUTO_MISSION = 3;
	uint8_t arming_state, hil_state, nav_state;
};
struct vehicle_thrust_setpoint_s { float xyz[3]; };
struct vehicle_torque_setpoint_s { float xyz[3]; };

struct orb_metadata {};
extern const orb_metadata meta_actuator_outputs, meta_actuator_outputs_sim, meta_actuator_test,
       meta_vehicle_status, meta_vehicle_thrust_setpoint, meta_vehicle_torque_setpoint, meta_vehicle_control_mode;
#define ORB_ID(name) (&meta_##name)
extern actuator_outputs_s sample_outputs;
extern bool outputs_available;
namespace uORB
{
class Subscription
{
public:
	explicit Subscription(const orb_metadata * = nullptr) {}
	bool advertised() const { return outputs_available; }
	bool updated() const { return false; }
	template<typename T> bool copy(T *) { return false; }
	bool update(actuator_outputs_s *data)
	{
		if (!outputs_available) { return false; }
		*data = sample_outputs;
		return true;
	}
};
}

constexpr unsigned MAVLINK_MSG_ID_HIL_ACTUATOR_CONTROLS = 93;
constexpr unsigned MAVLINK_MSG_ID_HIL_ACTUATOR_CONTROLS_LEN = 81;
constexpr unsigned MAVLINK_NUM_NON_PAYLOAD_BYTES = 12;
constexpr uint8_t MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1, MAV_MODE_FLAG_TEST_ENABLED = 2,
		  MAV_MODE_FLAG_AUTO_ENABLED = 4, MAV_MODE_FLAG_GUIDED_ENABLED = 8,
		  MAV_MODE_FLAG_STABILIZE_ENABLED = 16, MAV_MODE_FLAG_HIL_ENABLED = 32,
		  MAV_MODE_FLAG_MANUAL_INPUT_ENABLED = 64, MAV_MODE_FLAG_SAFETY_ARMED = 128;
struct mavlink_hil_actuator_controls_t {
	uint64_t time_usec;
	uint64_t flags;
	float controls[16];
	uint8_t mode;
};
void mavlink_msg_hil_actuator_controls_send_struct(unsigned, const mavlink_hil_actuator_controls_t *);
class Mavlink
{
public:
	unsigned get_channel() const { return 0; }
};
class MavlinkStream
{
public:
	explicit MavlinkStream(Mavlink *mavlink) : _mavlink(mavlink) {}
	virtual ~MavlinkStream() = default;
	virtual const char *get_name() const = 0;
	virtual uint16_t get_id() = 0;
	virtual unsigned get_size() = 0;
	virtual bool send() = 0;
protected:
	Mavlink *_mavlink;
};
