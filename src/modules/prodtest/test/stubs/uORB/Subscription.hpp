#pragma once
#include <stdint.h>
constexpr int ORB_MULTI_MAX_INSTANCES = 4;
struct orb_metadata { const char *o_name; int index; };
struct SensorSample { uint32_t device_id; uint64_t timestamp; };
extern bool published[4][4];
#define ORB_ID(name) (&meta_##name)
namespace uORB
{
class Subscription
{
public:
	Subscription(const orb_metadata *meta, uint8_t instance) : _meta(meta), _instance(instance) {}
	template<typename T> bool copy(T *data)
	{
		data->device_id = 0x12340000 + _instance;
		data->timestamp = 1000000;
		return published[_meta->index][_instance];
	}
private:
	const orb_metadata *_meta;
	uint8_t _instance;
};
}
