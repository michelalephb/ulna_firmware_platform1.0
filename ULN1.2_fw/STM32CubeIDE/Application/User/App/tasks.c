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
#include "Foc/angle.h"
#include "mc_api.h"
#include "mc_config.h"

#include <string.h>
#include <stdio.h>

#define APP_TASK_PERIOD_MS (50U)
volatile uint32_t telemetry_task_stack_free_words;
volatile uint32_t telemetry_task_stack_free_bytes;
volatile uint32_t bringup_task_stack_free_words;
volatile uint32_t bringup_task_stack_free_bytes;
// phase to phase resistance 0.450R

static uint16_t MC_PORT_WriteTIMRegisters_mock(PWMC_Handle_t *pHdl) {
	return MC_NO_ERROR;
}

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
		update_current_task_stack_watermark(&telemetry_task_stack_free_words, &telemetry_task_stack_free_bytes);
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

extern PWMC_ICS_Handle_t PWM_Handle_M1;
extern VirtualSpeedSensor_Handle_t VirtualSpeedSensorM1;
extern volatile qd_t Iqd, Vqd;
extern ab_t Iab;
extern volatile alphabeta_t Ialphabeta, Valphabeta;
extern int16_t hElAngle;
extern uint16_t hCodeError;
extern SpeednPosFdbk_Handle_t *speedHandle;
extern MC_ControlMode_t mode;

extern int16_t voltage_mode;
extern FOCVars_t FOCVars[NBR_OF_MOTORS];

void test_foc_angles() {
	// PWM_Handle_M1._Super.pFctSetADCSampPointSectX = MC_PORT_WriteTIMRegisters_mock;

	printf("voltage-mode angle sweep; voltage_mode=%d\r\n", (int) voltage_mode);
	printf("period=%u hT_Sqrt3=%u\n", (unsigned int) PWM_Handle_M1._Super.PWMperiod, (unsigned int) PWM_Handle_M1._Super.hT_Sqrt3);
	printf("angle_cmd,vq,vd,alpha,beta,iq_raw,id_raw,iq_mA,id_mA,shaft_enc,pwma,pwmb,pwmc\r\n");

	foc_angle_set_save(0.0f);
	osDelay(1000U);
	int16_t start_shaft_angle = raw_angle;
	extern void user_run_foc_m1(void);
	for (size_t i = 0; i < 20; i++) {
		user_run_foc_m1();
		PWMC_SetPhaseVoltage(pwmcHandle[M1 ], Valphabeta);
		int16_t iq_raw = Iqd.q;
		int16_t id_raw = Iqd.d;
		int32_t iq_mA = (int32_t) (foc_fixed_to_ampere(iq_raw) * 1000.0f);
		int32_t id_mA = (int32_t) (foc_fixed_to_ampere(id_raw) * 1000.0f);
		printf("%d,%d,%d,%d,%d,%d,%d,%ld,%ld,%d,%u,%u,%u\r\n", (int) foc_angle.angle, (int) Vqd.q, (int) Vqd.d,
				(int) Valphabeta.alpha, (int) Valphabeta.beta, (int) iq_raw, (int) id_raw, (long) iq_mA, (long) id_mA,
				(int) (raw_angle - start_shaft_angle), (unsigned int) PWM_Handle_M1._Super.CntPhA,
				(unsigned int) PWM_Handle_M1._Super.CntPhB, (unsigned int) PWM_Handle_M1._Super.CntPhC);
		foc_angle_inc_save(4096.0f);
	}
}

float amp_q = 0;
float amp_d = 0;

void start_bringup_task(void const *argument) {
	(void) argument;
	osDelay(1000U);
	encoder_lut_init();
	encoder_lut_compute_single(raw_angle);
	foc_set_open_loop_current(1.0);
	// foc_set_open_loop_voltage_raw(INT16_MAX/10);
	// foc_set_pid_max_phase_voltage(2000);

	// foc_set_open_loop_speed_rpm(0);
	osDelay(1000U);
	voltage_mode = 0;
	osDelay(10);
	board_enable_foc_isr(0);
	// PWMC_SetPhaseVoltage(pwmcHandle[M1], Valphabeta);
	printf("zero voltage duty. a: %u,b: %u,c: %u\r\n",
	       (unsigned int)PWM_Handle_M1._Super.CntPhA,
	       (unsigned int)PWM_Handle_M1._Super.CntPhB,
	       (unsigned int)PWM_Handle_M1._Super.CntPhC);

//    PWM_Handle_M1._Super.pFctSetADCSampPointSectX = &MC_PORT_WriteTIMRegisters_mock;

	for (;;) {
		foc_set_qd_current_ampere(amp_q, amp_d);
		voltage_mode = INT16_MAX - 1;
		test_foc_angles();
		osDelay(1000U);
	}
}

float duty_u = 0;
float duty_v = 0;
float duty_w = 0;

static void test_pwm_phase() {
	// Mapping is 1:1 tim a,b,c -> phase u,v,w
	inv_pwm_set_duty_percent(INV_PWM_CH1, duty_u);
	inv_pwm_set_duty_percent(INV_PWM_CH2, duty_v);
	inv_pwm_set_duty_percent(INV_PWM_CH3, duty_w);
}

static void test_pwm_phase2() {
	uint32_t period = INT16_MAX;
	inv_set_duty_fast(period * duty_u / 100.0f, period * duty_v / 100.0f, period * duty_w / 100.0f);
}

static void test_pwm_phase3() {
	uint32_t period = inv_get_period_reg_channel();
	inv_set_pwm_raw_fast(period * duty_u / 100.0f, period * duty_v / 100.0f, period * duty_w / 100.0f);
}
