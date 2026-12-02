#include "tasks.h"

// #include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "main.h"
#include "App/app_main.h"
#include "App/telemetry.h"
#include "Board/board.h"
#include "Board/encoders.h"
#include "Board/inverter.h"
#include "Board/encoder_lut.h"
#include "Foc/foc.h"
#include "mc_api.h"
#include "mc_config.h"

#include <string.h>
#include <stdio.h>

#define APP_TELEMETRY_TASK_STACK_BYTES (768U)
#define APP_BRINGUP_TASK_STACK_BYTES (512U)
#define APP_TASK_PERIOD_MS (50U)
#define STACK_WATERMARK_PERIOD_MS (1000U)
#define BRINGUP_TEST_CURRENT_AMPERE (0.1f)
#define BRINGUP_MAX_CURRENT_AMPERE (0.25f)
#define BRINGUP_OPEN_LOOP_SPEED_RPM (10.0f)
#define BRINGUP_OPEN_LOOP_TEST_DISTANCE_REVOLUTIONS (0.01f)
#define BRINGUP_OPEN_LOOP_TEST_VOLTAGE_VOLTS (.1f)
#define BRINGUP_PWM_TEST_DUTY_PERCENT (10.0f)
// phase to phase resistance 0.450R
volatile uint32_t telemetry_task_stack_free_words;
volatile uint32_t telemetry_task_stack_free_bytes;
volatile uint32_t bringup_task_stack_free_words;
volatile uint32_t bringup_task_stack_free_bytes;

static void update_current_task_stack_watermark(volatile uint32_t *free_words, volatile uint32_t *free_bytes) {
	UBaseType_t minimum_free_words = uxTaskGetStackHighWaterMark(NULL);
	*free_words = (uint32_t) minimum_free_words;
	*free_bytes = (uint32_t) minimum_free_words * (uint32_t) sizeof(StackType_t);
}

void start_telemetry_task(void const *argument) {
	(void) argument;

	for (;;) {
//        app_main_example_step();
		telemetry_update(&adc_raw_measurements);
		update_current_task_stack_watermark(&telemetry_task_stack_free_words, telemetry_task_stack_free_bytes);
	}
	osDelay(APP_TASK_PERIOD_MS);
}

qd_f_t foc_cur;
qd_f_t for_ref;
float curr_max = 1;
float curr_d = 0.5;
float curr_q = 0.0;
static void test_pwm_phase();
static void test_pwm_phase2();

float amp_q = 0;
float amp_d = 0;

void start_bringup_task(void const *argument) {
	(void) argument;
	osDelay(1000U);
	foc_set_open_loop_current(1.0);
	for (;;) {
		MC_SetCurrentReferenceMotor1_F( {amp_q, amp_d});
		osDelay(10U);
	}
}

float duty_u = 0;
float duty_v = 0;
float duty_w = 0;

static void test_pwm_phase() {
	inv_pwm_set_duty_percent(INV_PWM_CH1, duty_u);
	inv_pwm_set_duty_percent(INV_PWM_CH2, duty_v);
	inv_pwm_set_duty_percent(INV_PWM_CH3, duty_w);
}

static void test_pwm_phase2() {
	uint32_t period = inv_get_period_reg_channel();
	inv_set_duty_fast(period * duty_u / 100.0f, period * duty_v / 100.0f, period * duty_w / 100.0f);
}
