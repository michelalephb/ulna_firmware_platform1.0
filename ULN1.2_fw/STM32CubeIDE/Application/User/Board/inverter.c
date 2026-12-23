// #include "stm32g4xx_hal_hrtim.h"
#include "main.h"
#include "App/common.h"
#include "Board/inverter.h"
#include "Board/board.h"

//#define MASTER_PERIOD_MAX (0xFFF0)
#define MASTER_PERIOD_MAX (18000) // Limit for SVPWM fixed math. 18,918 is the arithmetic ceiling 
#define DT_REG_MAX (511)
#define DUTY_U16_MAX (0xFFFFU)

extern HRTIM_HandleTypeDef hhrtim1;

static volatile float configured_deadtime_ns;
static volatile float configured_pwm_frequency_khz;
static volatile float desired_adc_isr_frequency_khz = 25.0f; // PWM freq / prescaler
static volatile float current_adc_isr_frequency_khz; // Target to compute prescaler

void inv_pwm_start_counters(void) {
	uint32_t timer_mask = HRTIM_TIMERID_MASTER |
	HRTIM_TIMERID_TIMER_A |
	HRTIM_TIMERID_TIMER_B |
	HRTIM_TIMERID_TIMER_C;

	if (HAL_HRTIM_WaveformCountStart(&hhrtim1, timer_mask) != HAL_OK) {
		Error_Handler();
	}
}

static uint32_t hrtim_get_timer_index(INV_PWM_CH channel) {
	switch (channel) {
	case INV_PWM_CH1:
		return HRTIM_TIMERINDEX_TIMER_A;
	case INV_PWM_CH2:
		return HRTIM_TIMERINDEX_TIMER_B;
	case INV_PWM_CH3:
		return HRTIM_TIMERINDEX_TIMER_C;
	default:
		return UINT32_MAX;
	}
}

#define HRTIM_OUTPUT_TA1_2 (HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2)
#define HRTIM_OUTPUT_TB1_2 (HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2)
#define HRTIM_OUTPUT_TC1_2 (HRTIM_OUTPUT_TC1 | HRTIM_OUTPUT_TC2)
#define HRTIM_OUTPUT_TABC (HRTIM_OUTPUT_TA1_2 | HRTIM_OUTPUT_TB1_2 | HRTIM_OUTPUT_TC1_2)

static uint32_t hrtim_get_output_mask(INV_PWM_CH channel) {
	switch (channel) {
	case INV_PWM_CH1:
		return HRTIM_OUTPUT_TA1_2;
	case INV_PWM_CH2:
		return HRTIM_OUTPUT_TB1_2;
	case INV_PWM_CH3:
		return HRTIM_OUTPUT_TC1_2;
	default:
		return UINT32_MAX;
	}
}

static inline void hrtim_set_duty_raw(uint32_t timer_index, uint16_t duty) {
	uint32_t period = __HAL_HRTIM_GetPeriod(&hhrtim1, timer_index);
	// Optimized division by DUTY_U16_MAX. Introduces by 1 error but timers can't reach MAX value anyway due to dead-time
	uint32_t compare = (period * (uint32_t) duty) >> 16;
	__HAL_HRTIM_SetCompare(&hhrtim1, timer_index, HRTIM_COMPAREUNIT_1, compare);
}

static void adjust_isr_prescaler(float pwm_freq_khz) {
	float desired_frequency_khz = desired_adc_isr_frequency_khz;
	for (size_t adc_prescaler = 0; adc_prescaler < 0xffff; adc_prescaler++) {
		// Ability to emit an ADC trigger only once per x pulses of the source event (x= post scaler + 1)
		float isr_frequency = pwm_freq_khz / (1 + adc_prescaler);
		// Find closer prescaler even if ISR frequency is higher than desired
		float isr_frequency_next = pwm_freq_khz / (1 + adc_prescaler + 1);
		float frequency_error = isr_frequency - desired_frequency_khz;
		float frequency_error_next = isr_frequency_next - desired_frequency_khz;
		if (ABS(frequency_error) < ABS(frequency_error_next)) {
			current_adc_isr_frequency_khz = isr_frequency;
			if (HAL_HRTIM_ADCPostScalerConfig(&hhrtim1, HRTIM_ADCTRIGGER_1, adc_prescaler) != HAL_OK) {
				Error_Handler();
			}
			break;
		}
	}
}

bool inv_pwm_set_duty_percent(INV_PWM_CH channel, float duty_percent) {
	uint32_t timer_index = hrtim_get_timer_index(channel);
	if (timer_index == UINT32_MAX || !(duty_percent >= 0.0f && duty_percent <= 100.0f)) {
		return false;
	}
	uint32_t period = __HAL_HRTIM_GetPeriod(&hhrtim1, timer_index);
	uint32_t compare = (uint32_t) (period * (duty_percent / 100.0f));
	__HAL_HRTIM_SetCompare(&hhrtim1, timer_index, HRTIM_COMPAREUNIT_1, compare);
	return true;
}

float inv_pwm_get_duty_percent(INV_PWM_CH channel) {
	uint32_t timer_index = hrtim_get_timer_index(channel);
	if (timer_index == UINT32_MAX) {
		return -1.0f;
	}
	uint32_t period = __HAL_HRTIM_GetPeriod(&hhrtim1, timer_index);
	if (period == 0U) {
		return -1.0f;
	}
	uint32_t compare = __HAL_HRTIM_GetCompare(&hhrtim1, timer_index, HRTIM_COMPAREUNIT_1);
	return (100.0f * (float) compare) / (float) period;
}

void inv_set_duty_fast(uint16_t duty_ch1, uint16_t duty_ch2, uint16_t duty_ch3) {
	hrtim_set_duty_raw(HRTIM_TIMERINDEX_TIMER_A, duty_ch1);
	hrtim_set_duty_raw(HRTIM_TIMERINDEX_TIMER_B, duty_ch2);
	hrtim_set_duty_raw(HRTIM_TIMERINDEX_TIMER_C, duty_ch3);
}

__attribute__ ((optimize("-Ofast")))
void inv_set_pwm_raw_fast(uint16_t pwm_reg_ch1, uint16_t pwm_reg_ch2, uint16_t pwm_reg_ch3) {
	__HAL_HRTIM_SetCompare(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A, HRTIM_COMPAREUNIT_1, pwm_reg_ch1);
	__HAL_HRTIM_SetCompare(&hhrtim1, HRTIM_TIMERINDEX_TIMER_B, HRTIM_COMPAREUNIT_1, pwm_reg_ch2);
	__HAL_HRTIM_SetCompare(&hhrtim1, HRTIM_TIMERINDEX_TIMER_C, HRTIM_COMPAREUNIT_1, pwm_reg_ch3);
}

uint32_t inv_get_period_reg_channel(void) {
	return __HAL_HRTIM_GetPeriod(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A);
}

uint32_t inv_get_period_reg_master(void) {
	return __HAL_HRTIM_GetPeriod(&hhrtim1, HRTIM_TIMERINDEX_MASTER);
}

bool inv_pwm_enable_channel(INV_PWM_CH channel) {
	uint32_t output_mask = hrtim_get_output_mask(channel);
	if (output_mask == UINT32_MAX) {
		return false;
	}
	return HAL_HRTIM_WaveformOutputStart(&hhrtim1, output_mask) == HAL_OK;
}

bool inv_pwm_disable_channel(INV_PWM_CH channel) {
	uint32_t output_mask = hrtim_get_output_mask(channel);
	if (output_mask == UINT32_MAX) {
		return false;
	}
	return HAL_HRTIM_WaveformOutputStop(&hhrtim1, output_mask) == HAL_OK;
}

bool inv_pwm_enable_channel_all(void) {
	return HAL_HRTIM_WaveformOutputStart(&hhrtim1, HRTIM_OUTPUT_TABC) == HAL_OK;
}

bool inv_pwm_disable_channel_all(void) {
	return HAL_HRTIM_WaveformOutputStop(&hhrtim1, HRTIM_OUTPUT_TABC) == HAL_OK;
}

bool inv_set_deadtime(float dt_ns) {
	if (!(dt_ns > 0.0f)) {  // Handle also NaN
		return false;
	}
// clk  prescaler  dt max (ns)  min step (ns)
// 160  8          399.22       0.7812       
// 160  4          798.44       1.5625       
// 160  2          1596.88      3.1250       
// 160  1          3193.75      6.2500       
// 160  0.5        6387.50      12.5000      
// 160  0.25       12775.00     25.0000      
// 160  0.125      25550.00     50.0000      
// 160  0.0625     51100.00     100.0000  
	size_t prescaler_reg = HRTIM_TIMDEADTIME_PRESCALERRATIO_MUL8;
	float prescaler = 8;
	if (dt_ns < 399.0f) {
		// Primary mode suits current power stage. Other cases added as fallback for debug
		// Alternative: iterate over generated table
		prescaler_reg = HRTIM_TIMDEADTIME_PRESCALERRATIO_MUL8;
		prescaler = 8.0f;
	} else if (dt_ns < 1596.0f) {
		prescaler_reg = HRTIM_TIMDEADTIME_PRESCALERRATIO_MUL2;
		prescaler = 2.0f;
	} else if (dt_ns < 6387.0f) {
		prescaler_reg = HRTIM_TIMDEADTIME_PRESCALERRATIO_DIV2;
		prescaler = 0.5f;
	} else {
		prescaler_reg = HRTIM_TIMDEADTIME_PRESCALERRATIO_DIV16;
		prescaler = 0.0625f;
	}
	size_t dt_reg = MAIN_CLK_MHZ / 1000.0f * prescaler * dt_ns;
	dt_reg = MIN(dt_reg, DT_REG_MAX);
	HRTIM_DeadTimeCfgTypeDef pDeadTimeCfg = { 0 };
	pDeadTimeCfg.Prescaler = prescaler_reg;
	pDeadTimeCfg.RisingValue = dt_reg;
	pDeadTimeCfg.RisingSign = HRTIM_TIMDEADTIME_RISINGSIGN_POSITIVE;
	pDeadTimeCfg.RisingLock = HRTIM_TIMDEADTIME_RISINGLOCK_WRITE;
	pDeadTimeCfg.RisingSignLock = HRTIM_TIMDEADTIME_RISINGSIGNLOCK_WRITE;
	pDeadTimeCfg.FallingValue = dt_reg;
	pDeadTimeCfg.FallingSign = HRTIM_TIMDEADTIME_FALLINGSIGN_POSITIVE;
	pDeadTimeCfg.FallingLock = HRTIM_TIMDEADTIME_FALLINGLOCK_WRITE;
	pDeadTimeCfg.FallingSignLock = HRTIM_TIMDEADTIME_FALLINGSIGNLOCK_WRITE;
	if (HAL_HRTIM_DeadTimeConfig(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A, &pDeadTimeCfg) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_HRTIM_DeadTimeConfig(&hhrtim1, HRTIM_TIMERINDEX_TIMER_B, &pDeadTimeCfg) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_HRTIM_DeadTimeConfig(&hhrtim1, HRTIM_TIMERINDEX_TIMER_C, &pDeadTimeCfg) != HAL_OK) {
		Error_Handler();
	}
	configured_deadtime_ns = (float) dt_reg / (MAIN_CLK_MHZ / 1000.0f * prescaler);
	return true;
}

bool inv_set_freq(float f_khz) {
	if (!(f_khz > 0.0f)) { // Handle also NaN
		return false;
	}

	HRTIM_TimeBaseCfgTypeDef pTimeBaseCfg = { 0 };

	// Find best prescaler
	float prescaler_val = 32.0;
	float period = 0xfffffff;
	size_t prescaler_reg = HRTIM_PRESCALERRATIO_MUL32;
	for (; prescaler_reg <= HRTIM_PRESCALERRATIO_DIV4; prescaler_reg++) {
		float sys_ckl_mhz = MAIN_CLK_MHZ * prescaler_val;
		float desired_f_mhz = f_khz / 1000.0f;
		period = sys_ckl_mhz / desired_f_mhz;
		if (period < MASTER_PERIOD_MAX) {
			break;
		}
		prescaler_val /= 2;
	}
	size_t master_period_reg = ROUND_UP(period);
	if (master_period_reg < 200 || master_period_reg > MASTER_PERIOD_MAX) {
		return false;
	}
	pTimeBaseCfg.Period = master_period_reg;
	pTimeBaseCfg.PrescalerRatio = prescaler_reg;
	pTimeBaseCfg.Mode = HRTIM_MODE_CONTINUOUS;
	pTimeBaseCfg.RepetitionCounter = 0x0;

	configured_pwm_frequency_khz = MAIN_CLK_MHZ * prescaler_val * 1000.0f / (float) master_period_reg;
	// Adjust the ISR prescaler before changing PWM frequency to prevent excessive
	// interrupt rates from starving later code (for example, when increasing 30 kHz to 500 kHz).
	adjust_isr_prescaler(configured_pwm_frequency_khz);

	/*
	 RM 28.3.6 Up-down counting mode
	 The period in HRTIM_PERxR must be preloaded (or static) in up-down mode. It can be
	 updated only on period event or on counter reset.
	 RM 28.3.12 PWM mode with “greater than” comparison
	 CMP unit 1 and 3 in "greater than" mode skips active preload settings to provide fast duty cycle update
	 Note: Preloaded reg update event is disable by default. Must be explicitly configured for every timer.
	 */
	/*
	 Should the PWM outputs be inverted?
	 The current implementation leaves all PWMxH outputs active when the master
	 timer stops. This is acceptable, but the ADC ISR should be triggered by a
	 phase timer's period event to detect missing cycles and kick the watchdog.
	 */
	if (HAL_HRTIM_TimeBaseConfig(&hhrtim1, HRTIM_TIMERINDEX_MASTER, &pTimeBaseCfg) != HAL_OK) {
		Error_Handler();
	}
	pTimeBaseCfg.Period /= 2;
	pTimeBaseCfg.Mode = HRTIM_MODE_SINGLESHOT_RETRIGGERABLE;
	// Maintain duty cycle
	uint32_t old_period = __HAL_HRTIM_GetPeriod(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A);
	uint32_t old_cmp_a = __HAL_HRTIM_GetCompare(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A,HRTIM_COMPAREUNIT_1);
	uint32_t old_cmp_b = __HAL_HRTIM_GetCompare(&hhrtim1, HRTIM_TIMERINDEX_TIMER_B,HRTIM_COMPAREUNIT_1);
	uint32_t old_cmp_c = __HAL_HRTIM_GetCompare(&hhrtim1, HRTIM_TIMERINDEX_TIMER_C,HRTIM_COMPAREUNIT_1);
	float ratio = 1.0f;
	if (old_period > 1.0f) {
		ratio = (float) pTimeBaseCfg.Period / old_period;
	}
	__HAL_HRTIM_SetCompare(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A, HRTIM_COMPAREUNIT_1,(size_t)(ROUND_UP(old_cmp_a*ratio)));
	__HAL_HRTIM_SetCompare(&hhrtim1, HRTIM_TIMERINDEX_TIMER_B, HRTIM_COMPAREUNIT_1,(size_t)(ROUND_UP(old_cmp_b*ratio)));
	__HAL_HRTIM_SetCompare(&hhrtim1, HRTIM_TIMERINDEX_TIMER_C, HRTIM_COMPAREUNIT_1,(size_t)(ROUND_UP(old_cmp_c*ratio)));
	// Update Pwm timers
	if (HAL_HRTIM_TimeBaseConfig(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A, &pTimeBaseCfg) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_HRTIM_TimeBaseConfig(&hhrtim1, HRTIM_TIMERINDEX_TIMER_B, &pTimeBaseCfg) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_HRTIM_TimeBaseConfig(&hhrtim1, HRTIM_TIMERINDEX_TIMER_C, &pTimeBaseCfg) != HAL_OK) {
		Error_Handler();
	}

	return true;
}

float inv_get_freq_khz(void) {
	// Little shortcut to avoid dealing with prescaler
	return configured_pwm_frequency_khz;
}

float inv_get_deadtime(void) {
	return configured_deadtime_ns;
}

void inv_set_gate_driver_enabled(bool active) {
	HAL_GPIO_WritePin(MCU_STB_GPIO_Port, MCU_STB_Pin, active ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void inv_start_pwms_and_bootstrap() {
	inv_set_duty_fast(0, 0, 0);
	inv_set_gate_driver_enabled(true);
	HAL_Delay(50);
	inv_pwm_start_counters();
	inv_set_duty_fast(0, 0, 0);	// Precharge bootstrap cap in high side GAN driver
	inv_pwm_enable_channel_all(); // todo disable foc
	HAL_Delay(50);
}
