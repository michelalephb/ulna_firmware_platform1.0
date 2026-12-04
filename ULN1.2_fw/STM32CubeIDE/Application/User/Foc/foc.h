#ifndef FOC_H
#define FOC_H

#include <stdbool.h>
#include <stdint.h>
#include "mc_type.h"

typedef enum {
	FOC_OPEN_LOOP_CURRENT, FOC_OPEN_LOOP_VOLTAGE, FOC_TORQUE_MODE, FOC_SPEED_MODE
} FocControlMode;

typedef enum {
	FOC_SENSOR_MOTOR_ENCODER_LUT, FOC_SENSOR_VIRTUAL_OPEN_LOOP
} FocSensorSelection;

void foc_init(void);
bool foc_start(void);
bool foc_stop(void);
void foc_set_control_mode(FocControlMode mode);
void foc_set_open_loop_current(float phase_current_ampere);
// Set Vqd_d to zero and Vqd_q to vqd_q_raw
void foc_set_open_loop_voltage_raw(int16_t vqd_q_raw);
void foc_set_open_loop_electrical_angle(int16_t electrical_angle_ddp);
void foc_set_open_loop_speed_rpm(float mechanical_speed_rpm);
void foc_set_open_loop_relative_distance_revolutions(float revolutions);
void foc_set_open_loop_absolute_distance_revolutions(float revolutions);
void foc_set_torque_ampere(float torque_ampere, uint16_t ramp_duration_ms);
void foc_set_speed_rpm(float mechanical_speed_rpm, uint16_t ramp_duration_ms);
void foc_set_qd_current_ampere(float q_ampere, float d_ampere);
void foc_set_pid_max_phase_voltage(int16_t pid_limit_raw);
void foc_set_pid_gains(float q_kp, float q_ki, float d_kp, float d_ki);
void foc_set_sensor(FocSensorSelection sensor);

float foc_fixed_to_ampere(int16_t fixed_current);
int16_t foc_ampere_to_fixed(float current_ampere);
int16_t foc_get_encoder_lut_angle(void);
qd_f_t foc_get_current_ampere(void);
qd_f_t foc_get_current_reference_ampere(void);

#endif
