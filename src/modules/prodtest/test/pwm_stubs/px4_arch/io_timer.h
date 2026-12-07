#pragma once
#include <stdint.h>
#include <hardware/imxrt_flexpwm.h>
// Only the fields consumed by this adapter; layout is not used across a binary boundary.
constexpr unsigned MAX_TIMER_IO_CHANNELS = 16;
constexpr unsigned MAX_IO_TIMERS = TEST_PWM_CHANNELS / 2;
constexpr unsigned PWMB_VAL = IMXRT_FLEXPWM_SM0VAL5_OFFSET;
constexpr unsigned PWMA_VAL = IMXRT_FLEXPWM_SM0VAL3_OFFSET;
enum io_timer_channel_mode_t { IOTimerChanMode_NotUsed = 0, IOTimerChanMode_PWMOut = 1, IOTimerChanMode_Other = 10 };
struct io_timers_t { uint32_t base; };
struct timer_io_channels_t {
	uint64_t gpio_out;
	uint64_t gpio_portpin;
	uint8_t timer_index;
	uint8_t val_offset;
	uint8_t sub_module;
};
extern const io_timers_t io_timers[];
extern const timer_io_channels_t timer_io_channels[MAX_TIMER_IO_CHANNELS];
int io_timer_validate_channel_index(unsigned channel);
int io_timer_get_channel_mode(unsigned channel);
int io_timer_allocate_timer(unsigned timer, io_timer_channel_mode_t mode);
int io_timer_allocate_channel(unsigned channel, io_timer_channel_mode_t mode);
int io_timer_unallocate_timer(unsigned timer);

int io_timer_unallocate_channel(unsigned channel);
