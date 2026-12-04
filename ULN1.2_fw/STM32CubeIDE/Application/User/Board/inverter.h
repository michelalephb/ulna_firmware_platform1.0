#ifndef INVERTER
#define INVERTER

#include <stdbool.h>
#include <stdint.h>

typedef enum INV_PWM_CH {
	INV_PWM_CH1 = 1, INV_PWM_CH2 = 2, INV_PWM_CH3 = 4
} INV_PWM_CH;

// WARN!! Invalid timer startup sequence can burn gate driver. Remember to precharge bootstrap capacitors

// Configure PWM deadtime and frequency before (to override default CubeMX settings)
void inv_start_pwms_and_bootstrap(); // Also charge driver bootstrap cap 

// Enable preconfigured counters. 
// Dont forget to call also a inv_pwm_enable_channel_all and enable gate driver
void inv_pwm_start_counters(void);
void inv_set_gate_driver_enabled(bool active);

bool inv_pwm_enable_channel(INV_PWM_CH channel);
bool inv_pwm_disable_channel(INV_PWM_CH channel);
bool inv_pwm_enable_channel_all(void);
bool inv_pwm_disable_channel_all(void);

bool inv_pwm_set_duty_percent(INV_PWM_CH channel, float duty_percent);
// Returns -1.0f for an invalid channel or zero period.
float inv_pwm_get_duty_percent(INV_PWM_CH channel);
// Duty range [0 -- 0xffff];
void inv_set_duty_fast(uint16_t duty_ch1, uint16_t duty_ch2, uint16_t duty_ch3);
// Duty range [0 -- inv_get_period_reg_channel()];
void inv_set_pwm_raw_fast(uint16_t pwm_reg_ch1, uint16_t pwm_reg_ch2, uint16_t pwm_reg_ch3);
uint32_t inv_get_period_reg_channel(void); 
uint32_t inv_get_period_reg_master(void); 

bool inv_set_deadtime(float dt_ns);
float inv_get_deadtime(void);

bool inv_set_freq(float f_khz);
float inv_get_freq_khz(void);

#endif /* INVERTER */
