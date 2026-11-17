#include "main.h"
#include "App/app_main.h"
#include "Board/inverter.h"
#include "Board/board.h"
#include "Board/sensors.h"
#include "Board/encoders.h"

extern HRTIM_HandleTypeDef hhrtim1;

volatile bool debug_pwm_drv_en_pin_enabled = true;
volatile bool debug_pwm_ch1_enabled = true;
volatile bool debug_pwm_ch2_enabled = true;
volatile bool debug_pwm_ch3_enabled = true;

volatile float debug_pwm_ch1_duty_percent = 80.0f;
volatile float debug_pwm_ch2_duty_percent = 80.0f;
volatile float debug_pwm_ch3_duty_percent = 80.0f;

volatile float debug_pwm_frequency_khz = 100.0f;
volatile float debug_pwm_deadtime_ns = 50.0f;

volatile float readback_debug_pwm_deadtime_ns = -1.0f;
volatile float readback_debug_pwm_freq = -1.0f;
volatile float readback_debug_pwm_duty1 = -1.0f;
volatile float readback_debug_pwm_duty2 = -1.0f;
volatile float readback_debug_pwm_duty3 = -1.0f;

static bool previous_pwm_drv_en_pin_enabled = true;
static bool previous_pwm_ch1_enabled = true;
static bool previous_pwm_ch2_enabled = true;
static bool previous_pwm_ch3_enabled = true;

static float previous_pwm_ch1_duty_percent = -1.0f;
static float previous_pwm_ch2_duty_percent = -1.0f;
static float previous_pwm_ch3_duty_percent = -1.0f;
static float previous_pwm_frequency_khz = -1.0f;
static float previous_pwm_deadtime_ns = -1.0f;

SensorReadings sensor_readings = { 0 };
SensorReadings _sensor_readings = { 0 };
CanHeader can_header = { .addr = 0x110, .dlc = 4, .extended = 1, .remote = 0 };
uint32_t can_tx_cnt;

void app_main(void) {
	// The master reset event overwrites these values; they are for sync testing.
	__HAL_HRTIM_SetCounter(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A, 0x2000);
	__HAL_HRTIM_SetCounter(&hhrtim1, HRTIM_TIMERINDEX_TIMER_B, 0x3000);
	__HAL_HRTIM_SetCounter(&hhrtim1, HRTIM_TIMERINDEX_TIMER_C, 0x4000);
	board_init();
	inv_set_gate_driver_enabled(true);
	HAL_Delay(500);
	inv_pwm_start_counters(); // test: output inactive
	inv_pwm_enable_channel_all();
	inv_pwm_disable_channel(INV_PWM_CH1);
	inv_pwm_disable_channel(INV_PWM_CH2);
	inv_pwm_disable_channel(INV_PWM_CH3);
	inv_pwm_enable_channel_all();

	board_set_status_led(true);
	board_can_init();
	encoders_start(187); // Max from datasheet due to high signal noise. BW:16hz

	while (1) {
		if (debug_pwm_drv_en_pin_enabled != previous_pwm_drv_en_pin_enabled) {
			inv_set_gate_driver_enabled(debug_pwm_drv_en_pin_enabled);
			previous_pwm_drv_en_pin_enabled = debug_pwm_drv_en_pin_enabled;
		}
		if (debug_pwm_ch1_enabled != previous_pwm_ch1_enabled) {
			if (!(debug_pwm_ch1_enabled ? inv_pwm_enable_channel(INV_PWM_CH1) : inv_pwm_disable_channel(INV_PWM_CH1))) {
				Error_Handler();
			}
			previous_pwm_ch1_enabled = debug_pwm_ch1_enabled;
		}
		if (debug_pwm_ch2_enabled != previous_pwm_ch2_enabled) {
			if (!(debug_pwm_ch2_enabled ? inv_pwm_enable_channel(INV_PWM_CH2) : inv_pwm_disable_channel(INV_PWM_CH2))) {
				Error_Handler();
			}
			previous_pwm_ch2_enabled = debug_pwm_ch2_enabled;
		}
		if (debug_pwm_ch3_enabled != previous_pwm_ch3_enabled) {
			if (!(debug_pwm_ch3_enabled ? inv_pwm_enable_channel(INV_PWM_CH3) : inv_pwm_disable_channel(INV_PWM_CH3))) {
				Error_Handler();
			}
			previous_pwm_ch3_enabled = debug_pwm_ch3_enabled;
		}
		if (debug_pwm_ch1_duty_percent != previous_pwm_ch1_duty_percent) {
			if (!inv_pwm_set_duty_percent(INV_PWM_CH1, debug_pwm_ch1_duty_percent)) {
				Error_Handler();
			}
			readback_debug_pwm_duty1 = bsp_pwm_get_duty_percent(INV_PWM_CH1);
			previous_pwm_ch1_duty_percent = debug_pwm_ch1_duty_percent;
		}
		if (debug_pwm_ch2_duty_percent != previous_pwm_ch2_duty_percent) {
			if (!inv_pwm_set_duty_percent(INV_PWM_CH2, debug_pwm_ch2_duty_percent)) {
				Error_Handler();
			}
			readback_debug_pwm_duty2 = bsp_pwm_get_duty_percent(INV_PWM_CH2);
			previous_pwm_ch2_duty_percent = debug_pwm_ch2_duty_percent;
		}
		if (debug_pwm_ch3_duty_percent != previous_pwm_ch3_duty_percent) {
			if (!inv_pwm_set_duty_percent(INV_PWM_CH3, debug_pwm_ch3_duty_percent)) {
				Error_Handler();
			}
			readback_debug_pwm_duty3 = bsp_pwm_get_duty_percent(INV_PWM_CH3);
			previous_pwm_ch3_duty_percent = debug_pwm_ch3_duty_percent;
		}
		if (debug_pwm_frequency_khz != previous_pwm_frequency_khz) {
			if (!inv_set_freq(debug_pwm_frequency_khz)) {
				Error_Handler();
			}
			readback_debug_pwm_freq = inv_get_freq_khz();
			previous_pwm_frequency_khz = debug_pwm_frequency_khz;
		}
		if (debug_pwm_deadtime_ns != previous_pwm_deadtime_ns) {
			if (!inv_set_deadtime(debug_pwm_deadtime_ns)) {
				Error_Handler();
			}
			readback_debug_pwm_deadtime_ns = inv_get_deadtime();
			previous_pwm_deadtime_ns = debug_pwm_deadtime_ns;
		}
		// todo debug low pas filter
		_sensor_readings = board_sensors_read();
		float *source = &_sensor_readings.bus_voltage_v;
		float *end = &_sensor_readings.phase_w_temperature_c;
		float *dst = &sensor_readings.bus_voltage_v;
		for (; source <= end; source++, dst++) {
			*dst += (*source - *dst) / 16;
		}
		// CAN TX test
		volatile size_t tx_ok = 0;
		volatile uint8_t test[8];
		static size_t can_prescaler = 0;
		uint32_t payload;
		can_header.dlc = sizeof(payload);
		if (can_prescaler++ > 10) {
			can_prescaler = 0;
			tx_ok = 0;
			for (size_t i = 0; i < 8; i++) {
				payload = i << 24 | can_tx_cnt; // frame on wire order test
				test[i] = board_can_get_tx_queue_free_level();
				if (board_can_send(can_header, (uint8_t*) &payload)) {
					tx_ok++; // 3
					test[i] += 0x80;
				}
			}
			can_tx_cnt++;
		}
		HAL_Delay(50);
	}
}
