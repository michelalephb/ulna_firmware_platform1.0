#include "tasks.h"

// #include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "main.h"
#include "App/app_main.h"
#include "App/telemetry.h"
#include "App/common.h"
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

volatile uint32_t telemetry_task_stack_free_bytes;
volatile uint32_t bringup_task_stack_free_bytes;
volatile uint32_t foc_medium_task_stack_free_bytes;

//#define MOTOR_POLES 21 // cubemars
#define MOTOR_POLES 14 // robstride 01

qd_f_t foc_cur;
qd_f_t for_ref;
int32_t target_pos = 0;

float curr_max = 1;
float curr_d = 0.5;
float curr_q = 0.0;
float pwm_freq_khz = 0;

int16_t old_angle_raw;
int32_t el_distance = 0;
int32_t mech_distance = 0;
int16_t lut_step = 8;
int16_t mech_diff;

float amp_q = 0.0f;
float amp_d = 1.0f;
int16_t angle_set;
int16_t angle_diff;
int16_t angle_lut;
uint16_t max_diff_abs = 0;
int16_t offset1;
int16_t offset2;

bool fill = true;
size_t measure_cv = 0;
size_t measure_cc = 1;
bool is_lut_flash_filled;
bool write_to_flash = false;
bool write_to_ram = false;

int32_t align_meach_steps = POLE_PAIR_NUM * 4;
int32_t align_meas_diff = UINT16_MAX / POLE_PAIR_NUM / 4;
int32_t align_meas_distance = -1;
int32_t align_meas_last = 0;
int32_t align_meas_distance_max = UINT16_MAX;
int16_t align_enc_last = 0;

float duty_u = 0;
float duty_v = 0;
float duty_w = 0;

void home(float current);

void test_pwm_phase();
void test_pwm_phase2();
void test_pwm_phase3();

extern PWMC_ICS_Handle_t PWM_Handle_M1;
extern VirtualSpeedSensor_Handle_t VirtualSpeedSensorM1;
extern volatile qd_t Iqd, Vqd;
extern ab_t Iab;
extern volatile alphabeta_t Ialphabeta, Valphabeta;
extern int16_t hElAngle;
extern uint16_t hCodeError;
extern SpeednPosFdbk_Handle_t *speedHandle;
extern MC_ControlMode_t mode;
extern qd_t Vqd_ol;
extern FOCVars_t FOCVars[NBR_OF_MOTORS];

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
	__BKPT(0);
	for (;;) {
	}
}

void vApplicationMallocFailedHook(void) {
	__BKPT(0);
	for (;;) {
	}
}

static uint16_t MC_PORT_WriteTIMRegisters_mock(PWMC_Handle_t *pHdl) {
	return MC_NO_ERROR;
}

void update_current_task_stack_watermark(volatile uint32_t *free_bytes) {
	UBaseType_t minimum_free_words = uxTaskGetStackHighWaterMark(NULL);
	*free_bytes = (uint32_t) minimum_free_words * (uint32_t) sizeof(StackType_t);
}

void start_telemetry_task(void const *argument) {
	(void) argument;

	for (;;) {
//        app_main_example_step();
		telemetry_update(&adc_raw_measurements);
		update_current_task_stack_watermark(&telemetry_task_stack_free_bytes);
		osDelay(5);
	}
}

void test_foc_angles() {
//	 PWM_Handle_M1._Super.pFctSetADCSampPointSectX = MC_PORT_WriteTIMRegisters_mock;

	printf("voltage-mode angle sweep; OL voltage q=%d d=\r\n", (int) Vqd_ol.q, (int) Vqd_ol.d);
	printf("period=%u hT_Sqrt3=%u\n", (unsigned int) PWM_Handle_M1._Super.PWMperiod, (unsigned int) PWM_Handle_M1._Super.hT_Sqrt3);
	printf("angle_cmd,vq,vd,alpha,beta,iq_raw,id_raw,iq_mA,id_mA,shaft_enc,pwma,pwmb,pwmc\r\n");

	foc_angle_set_save(0.0f);
	update_current_task_stack_watermark(&bringup_task_stack_free_bytes);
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
		printf("%d,%d,%d,%d,%d,%d,%d,%ld,%ld,%d,%u,%u,%u\r\n", (int) foc_angle.angle, (int) Vqd.q, (int) Vqd.d, (int) Valphabeta.alpha,
				(int) Valphabeta.beta, (int) iq_raw, (int) id_raw, (long) iq_mA, (long) id_mA, (int) (raw_angle - start_shaft_angle),
				(unsigned int) PWM_Handle_M1._Super.CntPhA, (unsigned int) PWM_Handle_M1._Super.CntPhB,
				(unsigned int) PWM_Handle_M1._Super.CntPhC);
		foc_angle_inc_save(4096.0f);
	}
}

float lut_fill_by_encoder_cv(float amp_d) {
	foc_angle.speed = 0;
	bool angle_mode = foc_angle.forced;
	foc_angle.forced = true;
	foc_set_control_mode(FOC_OPEN_LOOP_CURRENT);
	home(amp_d);
	update_current_task_stack_watermark(&bringup_task_stack_free_bytes);
	osDelay(500);
	home(amp_d);
	osDelay(500);
	volatile float v_calc = FOCVars[0].Vqd.d * telemetry.scaled.bus_voltage_v / INT16_MAX;
	volatile float v_d = 0.1;
	foc_set_control_mode(FOC_OPEN_LOOP_VOLTAGE);
	foc_set_open_loop_voltage(0.0f, v_d);
	osDelay(50);
	volatile float max_curr;
	do {
		foc_set_open_loop_voltage(0.0f, v_d);
		osDelay(25);
		telemetry_update(&adc_raw_measurements);
		float u = ABS(telemetry.scaled.phase_u_current_a);
		float v = ABS(telemetry.scaled.phase_v_current_a);
		float w = ABS(telemetry.scaled.phase_w_current_a);
		max_curr = MAX(u, MAX(v,w));
		v_d += 0.05f;
	} while (max_curr < amp_d);

	old_angle_raw = raw_angle;
	el_distance = 0;
	mech_distance = 0;
	while (mech_distance < 0x100ff) {
		mech_diff = raw_angle - old_angle_raw;
		old_angle_raw = raw_angle;
		mech_distance += mech_diff;
		if (mech_distance < 0xffff) {
			lut_write((int16_t) foc_angle.angle, raw_angle);
		}
		foc_angle.angle += lut_step;
		el_distance += lut_step;
		osDelay(1);
	}
	foc_angle.forced = angle_mode;
	volatile float el_rotations = el_distance / 65535.0f;
	foc_set_control_mode(FOC_OPEN_LOOP_CURRENT);
	foc_set_qd_current_ampere(0, 0);
	return el_rotations;
}

float lut_fill_by_encoder_cc(float amp_d) {
	foc_angle.speed = 0;
	bool angle_mode = foc_angle.forced;
	foc_angle.forced = true;
	foc_set_control_mode(FOC_OPEN_LOOP_CURRENT);
	home(amp_d);
	update_current_task_stack_watermark(&bringup_task_stack_free_bytes);
	osDelay(500);
	home(amp_d);
	osDelay(500);
	old_angle_raw = raw_angle;
	el_distance = 0;
	mech_distance = 0;
	while (mech_distance < 0x100ff) {
		mech_diff = raw_angle - old_angle_raw;
		old_angle_raw = raw_angle;
		mech_distance += mech_diff;
		if (mech_distance < 0xffff) {
			lut_write((int16_t) foc_angle.angle, raw_angle);
		}
		foc_angle.angle += lut_step;
		el_distance += lut_step;
		osDelay(1);
	}
	foc_angle.forced = angle_mode;
	volatile float el_rotations = el_distance / 65535.0f;
	foc_set_qd_current_ampere(0, 0);
	return el_rotations;
}

void home(float current) {
	printf("Homing\n");
	foc_set_qd_current_ampere(0, current);
	float sgn;
	float speed1;
	float speed2;
	size_t tries = 200;
	while (tries) {
		if (raw_angle == 0) {
			tries--;
		}
		sgn = raw_angle >= 0 ? 1.0f : -1.0f;
		speed1 = ABS(raw_angle);
		speed2 = CONSTRAIN(speed1 / 1000.0f, 0.0001f, 5.0f);
		foc_angle.speed = -speed2 * sgn;
		osDelay(1);
	}
	foc_angle.speed = 0;
	printf("Home reached\n");
}

void lut_fill_math(float ampere) {
	foc_angle.speed = 0;
	bool angle_mode = foc_angle.forced;
	foc_angle.forced = true;
	foc_set_qd_current_ampere(0, ampere);
	osDelay(500);
	encoder_lut_compute_single(0, MOTOR_POLES);
	offset1 = foc_angle.angle - encoder_lut_get_angle(raw_angle);
	encoder_lut_compute_single(offset1, MOTOR_POLES);
	offset2 = foc_angle.angle - encoder_lut_get_angle(raw_angle);
	foc_set_qd_current_ampere(0, 0);
	foc_angle.forced = angle_mode;
}

int new_mode = 0;
uint16_t lut_check = -1;
bool reset_lut = false; // todo
void start_bringup_task(void const *argument) {
//	board_enable_foc_isr(false);
	update_current_task_stack_watermark(&bringup_task_stack_free_bytes);
	printf("Task bringup started\n");
	foc_start();
	printf("Foc started\n");
	update_current_task_stack_watermark(&bringup_task_stack_free_bytes);
	(void) argument;
	while (Mci[M1 ].State != RUN) {
		update_current_task_stack_watermark(&bringup_task_stack_free_bytes);
		osDelay(1U);
	}
//	foc_set_open_loop_current(1.0);
	encoder_lut_init();
//	PWM_Handle_M1._Super.pFctSetADCSampPointSectX = MC_PORT_WriteTIMRegisters_mock;
	// PWMC_SetPhaseVoltage(pwmcHandle[M1], Valphabeta);
//	printf("zero voltage duty. a: %u,b: %u,c: %u\r\n",
//	       (unsigned int)PWM_Handle_M1._Super.CntPhA,
//	       (unsigned int)PWM_Handle_M1._Super.CntPhB,
//	       (unsigned int)PWM_Handle_M1._Super.CntPhC);

//    PWM_Handle_M1._Super.pFctSetADCSampPointSectX = &MC_PORT_WriteTIMRegisters_mock;

//	for (;;) {
//		test_pwm_phase3();
//		osDelay(1U);
//	}
	foc_angle.forced = true; // set to false to run FOC, true to run encoder test.
	target_pos = 0xffff; // spin 2 circles and stop
	fill = 0; // math based LUT
	measure_cv = 0; // spin motor and fill LUT from encoder
	measure_cc = 0;
	write_to_ram = 1;
	write_to_flash = 0;
	printf("Retrieving LUT\n");
	encoder_lut_copy_flash_to_ram();
	int lut_flash_check = lut_count_empty_slots();
	printf("LUT copied from flash has %d empty slots", lut_flash_check);
	if (lut_flash_check == 0) {
		printf("LUT valid, starting current loop with encoder LUT");
		foc_angle.forced = false;
		new_mode = 1;
		Vqd_ol.d = 0;
		Vqd_ol.q = 5000;
		amp_q = 0.5f;
		amp_d = 0.0f;
	} else {
		printf("Please fill LUT");
		foc_angle.forced = true;
		new_mode = 2;
		Vqd_ol.d = 0;
		Vqd_ol.q = 0;
		amp_q = 0.0f;
		amp_d = 0.0f;
		measure_cc = 1;
//		write_to_flash = 1; // Verify before write
	}
	printf("test loop reached\n");
	for (;;) {
		if (pwm_freq_khz > 0.0f) {
			inv_set_freq(pwm_freq_khz);
			pwm_freq_khz = -1;
		}
		if (fill) {
			fill = false;
			home(3.0f);
			osDelay(1000);
			lut_fill_math(3.0f);
			max_diff_abs = 0;
			foc_angle.speed = 1;
			printf("LUT computed\n");
		}
		// if (measure_cv) {
		// 	printf("LUT cv gathering\n");
		// 	lut_fill_by_encoder_cv(3.0f);
		// 	measure_cv = lut_count_empty_slots();
		// 	max_diff_abs = 0;
		// 	printf("LUT cv gathered, missing slots: %d\n", (int) measure_cv);
		// 	foc_angle.speed = 1;
		// 	align_meas_distance = -1;
		// }
		if (measure_cc) {
			encoders_start(ENC_FILTER_LUT); // 187 is max from datasheet due to high signal noise. BW:16hz
			printf("LUT cc gathering\n");
			while (measure_cc) { // Retry if lut has any gaps
				lut_fill_by_encoder_cc(3.0f);
				measure_cc = lut_count_empty_slots();
				printf("LUT cc gathered, missing slots: %d\n", (int) measure_cc);
			}
			encoders_start(ENC_FILTER_RUN);
			measure_cc = 0;
			max_diff_abs = 0;
			foc_angle.speed = 1;
			align_meas_distance = -1;
			printf("LUT cc gathered\n");
			amp_d = 3;
		}
		if (write_to_flash) {
			write_to_flash = false;
			uint32_t start = HAL_GetTick();
			board_enable_foc_isr(false);
			encoder_lut_copy_ram_to_flash();
			board_enable_foc_isr(true);
			unsigned int delta = HAL_GetTick() - start;
			is_lut_flash_filled = encoder_lut_is_flash_filled();
			printf("LUT saved in %u\n", delta);
		}
		if (write_to_ram) {
			write_to_ram = false;
			encoder_lut_copy_flash_to_ram();
			is_lut_flash_filled = encoder_lut_is_flash_filled();
			printf("LUT restored\n");
		}
		if (foc_angle.forced) {
			angle_set = (int16_t) foc_angle.angle;
			angle_lut = encoder_lut_get_angle(raw_angle);
			angle_diff = angle_set - angle_lut;
			if (align_meas_distance < 0) {
				printf("\n\tNew error test\n");
				align_meas_distance = 0;
				align_meas_diff = UINT16_MAX / align_meach_steps;
				align_meas_distance = 0;
				align_meas_last = 0;
				align_enc_last = raw_angle;
			}
			int16_t diff = raw_angle - align_enc_last;
			align_enc_last = raw_angle;
			align_meas_distance += ABS(diff);
			if (align_meas_distance > align_meas_last && align_meas_distance <= align_meas_distance_max) {
				align_meas_last += align_meas_diff;
				printf("ERR:%i\t set:%d\t lut:%d\t enc: %d\n", angle_diff, angle_set, angle_lut, raw_angle);
			}
		}

		if (ABS(VirtualSpeedSensorM1._Super.wMecAngle) > target_pos && target_pos) {
			target_pos = 0;
			amp_d = 0;
			amp_q = 0;
			foc_angle.speed = 0;

//			Uncomment to switch to FOC after initial spin in open loop mode
			foc_angle.forced = false;
			amp_q = 0.5f;
			amp_d = 0.0f;

		}
		update_current_task_stack_watermark(&bringup_task_stack_free_bytes);
		if (Mci[0].LastModalitySetByUser == MCM_OPEN_LOOP_CURRENT_MODE) {
			foc_set_qd_current_ampere(amp_q, amp_d);
		} else {
			// Todo Maybe current limit loop here or in for isr
		}
		lut_check = lut_count_empty_slots();
		if (reset_lut) {
			reset_lut = 0;
			encoder_lut_init();
			measure_cc = -1;
		}
		if (new_mode == 1) {
			foc_set_control_mode(FOC_OPEN_LOOP_CURRENT);
		} else if (new_mode == 2) {
			foc_set_control_mode(FOC_OPEN_LOOP_VOLTAGE);
		}

		new_mode = 0;
		osDelay(1U);
	}
}

void test_pwm_phase() {
// Mapping is 1:1 tim a,b,c -> phase u,v,w
	inv_pwm_set_duty_percent(INV_PWM_CH1, duty_u);
	inv_pwm_set_duty_percent(INV_PWM_CH2, duty_v);
	inv_pwm_set_duty_percent(INV_PWM_CH3, duty_w);
}

void test_pwm_phase2() {
	uint32_t period = INT16_MAX;
	inv_set_duty_fast(period * duty_u / 100.0f, period * duty_v / 100.0f, period * duty_w / 100.0f);
}

void test_pwm_phase3() {
	uint32_t period = inv_get_period_reg_channel();
	inv_set_pwm_raw_fast(period * duty_u / 100.0f, period * duty_v / 100.0f, period * duty_w / 100.0f);
}
