#ifndef HRTIM
#define HRTIM

#include <stdbool.h>
#include <stdint.h>

typedef enum INV_PWM_CH {
	INV_PWM_CH1 = 1, INV_PWM_CH2 = 2, INV_PWM_CH3 = 4
} INV_PWM_CH;

// Enable preconfigured counters. Dont forget to call also a inv_pwm_enable_channel_all
void inv_pwm_start_counters(void);
void inv_set_gate_driver_enabled(bool active);

bool inv_pwm_enable_channel(INV_PWM_CH channel);
bool inv_pwm_disable_channel(INV_PWM_CH channel);
bool inv_pwm_enable_channel_all(void);
bool inv_pwm_disable_channel_all(void);

bool inv_pwm_set_duty_percent(INV_PWM_CH channel, float duty_percent);
// Returns -1.0f for an invalid channel or zero period.
float bsp_pwm_get_duty_percent(INV_PWM_CH channel);
void inv_set_duty_fast(uint16_t duty_ch1, uint16_t duty_ch2, uint16_t duty_ch3);

bool inv_set_deadtime(float dt_ns);
float inv_get_deadtime(void);

bool inv_set_freq(float f_khz);
float inv_get_freq_khz(void);

#endif /* HRTIM */
