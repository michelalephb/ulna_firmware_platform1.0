#include "main.h" 
#include "cmsis_os.h"
#include "mc_type.h"
#include "parameters_conversion.h"
#include "mc_parameters.h"
#include "mc_config.h"
#include "pqd_motor_power_measurement.h"
#include "Board/board.h"
#include "Board/inverter.h"
#include "App/common.h"

extern PWMC_ICS_Handle_t PWM_Handle_M1;
uint32_t PhaseUOffset;
uint32_t PhaseVOffset;
uint16_t PhaseSamples;

__attribute__ ((optimize("-Ofast")))
static void MC_PORT_GetPhaseCurrents(PWMC_Handle_t *pHdl, ab_t *Iab) {
	// PID receives the offset-corrected ADC delta as an int16 fixed-point value.
	PWMC_ICS_Handle_t *pHandle = (PWMC_ICS_Handle_t*) pHdl;
	// Handle negative slope
	int32_t phase_a = (int32_t) pHandle->PhaseAOffset - (int32_t) adc_raw_measurements.u_ia;
	int32_t phase_b = (int32_t) pHandle->PhaseBOffset - (int32_t) adc_raw_measurements.v_ia;

	Iab->a = CONSTRAIN(phase_a, INT16_MIN, INT16_MAX);
	Iab->b = CONSTRAIN(phase_b, INT16_MIN, INT16_MAX);
	pHandle->_Super.Ia = Iab->a;
	pHandle->_Super.Ib = Iab->b;
	pHandle->_Super.Ic = -Iab->a - Iab->b;
}

static void MC_PORT_GetPhaseCurrents_offset(PWMC_Handle_t *pHdl, ab_t *Iab) {
	PhaseUOffset += adc_raw_measurements.u_ia;
	PhaseVOffset += adc_raw_measurements.v_ia;
	pHdl->PWMState = false; // Make sure that PWM is not generated
	PhaseSamples++;
	/* during offset calibration no current is flowing in the phases */
	Iab->a = 0;
	Iab->b = 0;
}

static void MC_PORT_CurrentReadingPolarization(PWMC_Handle_t *pHdl) {
	PWMC_ICS_Handle_t *pHandle = (PWMC_ICS_Handle_t*) pHdl;
	pHandle->_Super.offsetCalibStatus = false;
	PWMC_GetPhaseCurr_Cb_t old_cb = pHdl->pFctGetPhaseCurrents;
	pHdl->PWMState = false;
	pHdl->TurnOnLowSidesAction = false;
	float duty_test = inv_pwm_get_duty_percent(INV_PWM_CH1) + inv_pwm_get_duty_percent(INV_PWM_CH2);
	if (duty_test > 0.0f) { // Duty should be 0 by now. Just to make sure
		inv_set_duty_fast(0, 0, 0);
		osDelay(500);
	}
	PhaseUOffset = 0;
	PhaseVOffset = 0;
	PhaseSamples = 0;
	pHdl->pFctGetPhaseCurrents = &MC_PORT_GetPhaseCurrents_offset;
	osDelay(500);
	if (PhaseSamples) {
		pHandle->PhaseAOffset = PhaseUOffset / PhaseSamples;
		pHandle->PhaseBOffset = PhaseVOffset / PhaseSamples;
		pHdl->pFctGetPhaseCurrents = old_cb;
	} else {
		// Do not restore PWM handler, FOC ISR not executes
		pHdl->offsetCalibStatus = false;
	}
	pHdl->OffCalibrWaitTimeCounter = 1;
	pHandle->_Super.SWerror = 0;
}

static void MC_PORT_SwitchOffPWM(PWMC_Handle_t *pHdl) {
	pHdl->PWMState = false;
	pHdl->TurnOnLowSidesAction = false;
	if (pHdl->BrakeActionLock == true) {
		inv_set_duty_fast(0, 0, 0);
	} else {
		inv_set_duty_fast(0, 0, 0);
//		HAL_Delay(1); // Wait for next PWM period to apply deadtime
		inv_pwm_disable_channel_all();
	}
}

static void MC_PORT_SwitchOnPWM(PWMC_Handle_t *pHdl) {
	PWMC_ICS_Handle_t *pHandle = (PWMC_ICS_Handle_t*) pHdl;
	pHandle->_Super.TurnOnLowSidesAction = false;
	pHandle->_Super.PWMState = false;
	inv_set_duty_fast(0u, 0u, 0u);
	inv_pwm_enable_channel_all();
	osDelay(50); // Just block, don't bother state machine
	pHandle->_Super.PWMState = true;
}

static void MC_PORT_TurnOnLowSides(PWMC_Handle_t *pHdl, uint32_t ticks) {
	(void) ticks;
	pHdl->PWMState = false;
	pHdl->TurnOnLowSidesAction = true;
	inv_set_duty_fast(0u, 0u, 0u);
	inv_pwm_enable_channel_all();
	osDelay(50); // Just block, don't bother state machine
}

__attribute__ ((optimize("-Ofast")))
static uint16_t MC_PORT_WriteTIMRegisters(PWMC_Handle_t *pHdl) {
	// Pick one of valid combinations for setting motor direction
	// inv_set_pwm_raw_fast(pHdl->CntPhB, pHdl->CntPhA, pHdl->CntPhC);
	inv_set_pwm_raw_fast(pHdl->CntPhA, pHdl->CntPhB, pHdl->CntPhC);
	return MC_NO_ERROR;
}


static uint16_t MC_PORT_DisableTIMRegisterIsr(PWMC_Handle_t *pHdl) {
	inv_set_duty_fast(0,0,0);
	board_enable_foc_isr(0);
	return MC_NO_ERROR;
}

static void MC_PORT_SetOffsetCalib(PWMC_Handle_t *pHdl, PolarizationOffsets_t *offsets) {
	PWMC_ICS_Handle_t *pHandle = (PWMC_ICS_Handle_t*) pHdl;
	pHandle->PhaseAOffset = offsets->phaseAOffset;
	pHandle->PhaseBOffset = offsets->phaseBOffset;
	pHdl->offsetCalibStatus = true;
}

static void MC_PORT_GetOffsetCalib(PWMC_Handle_t *pHdl, PolarizationOffsets_t *offsets) {
	PWMC_ICS_Handle_t *pHandle = (PWMC_ICS_Handle_t*) pHdl;
	offsets->phaseAOffset = pHandle->PhaseAOffset;
	offsets->phaseBOffset = pHandle->PhaseBOffset;
}

static void MC_PORT_RLDetectionModeEnable(PWMC_Handle_t *pHdl) {
	(void) pHdl;
	/* Missing hardware-specific RL detection mapping for HRTIM. */
}

static void MC_PORT_RLDetectionModeDisable(PWMC_Handle_t *pHdl) {
	(void) pHdl;
	/* Missing hardware-specific RL detection mapping for HRTIM. */
}

static uint16_t MC_PORT_RLDetectionModeSetDuty(PWMC_Handle_t *pHdl, uint16_t hDuty) {
	(void) pHdl;
	inv_set_duty_fast(hDuty, hDuty, hDuty);
	return hDuty;
}

static void MC_PORT_RLTurnOnLowSidesAndStart(PWMC_Handle_t *pHdl) {
	(void) pHdl;
	/* Missing hardware-specific RL low-side sequence for HRTIM. */
}

void mc_port_init(void) {
	// Up-down counter mode cause periods difference
	uint32_t tim_period_half = inv_get_period_reg_channel() * 0.95f; // Charge bootstrap cap
	uint32_t tim_period_full = inv_get_period_reg_master() * 0.95f; // Charge bootstrap cap

	PWM_Handle_M1._Super.pFctGetPhaseCurrents = &MC_PORT_GetPhaseCurrents;
	PWM_Handle_M1._Super.pFctSwitchOffPwm = &MC_PORT_SwitchOffPWM;
	PWM_Handle_M1._Super.pFctSwitchOnPwm = &MC_PORT_SwitchOnPWM;
	PWM_Handle_M1._Super.pFctCurrReadingCalib = &MC_PORT_CurrentReadingPolarization;
	PWM_Handle_M1._Super.pFctTurnOnLowSides = &MC_PORT_TurnOnLowSides;
	// Wait for foc_start. HAL_ADC_START_DMA enables ISR and waits for systick
	// PWM_Handle_M1._Super.pFctSetADCSampPointSectX = &MC_PORT_WriteTIMRegisters;
	PWM_Handle_M1._Super.pFctSetADCSampPointSectX = &MC_PORT_DisableTIMRegisterIsr;
	PWM_Handle_M1._Super.pFctSetOffsetCalib = &MC_PORT_SetOffsetCalib;
	PWM_Handle_M1._Super.pFctGetOffsetCalib = &MC_PORT_GetOffsetCalib;
	PWM_Handle_M1._Super.pFctRLDetectionModeEnable = &MC_PORT_RLDetectionModeEnable;
	PWM_Handle_M1._Super.pFctRLDetectionModeDisable = &MC_PORT_RLDetectionModeDisable;
	PWM_Handle_M1._Super.pFctRLDetectionModeSetDuty = &MC_PORT_RLDetectionModeSetDuty;
	PWM_Handle_M1._Super.pFctRLTurnOnLowSidesAndStart = &MC_PORT_RLTurnOnLowSidesAndStart;
	PWM_Handle_M1._Super.hT_Sqrt3 = (tim_period_full * SQRT3FACTOR) / 16384u;
	PWM_Handle_M1._Super.PWMperiod = tim_period_full; // Used in FOC phase voltage calculation

	// PWM_PERIOD cannot excess 18,918. This is the arithmetic ceiling for SVPWM fixed math
	PWM_Handle_M1.Half_PWMPeriod = tim_period_half; // TIM1 LL code dependency
	PWM_Handle_M1.PhaseAOffset = 2040;
	PWM_Handle_M1.PhaseBOffset = 2040;
	PWM_Handle_M1.PolarizationCounter = 0u;
}

void mc_port_enable_isr(void){
	PWM_Handle_M1._Super.pFctSetADCSampPointSectX = &MC_PORT_WriteTIMRegisters;
	board_enable_foc_isr(1);
}
// Weak functions override 

// ics_g4xx_pwm_curr_fdbk.c
void ICS_Init(PWMC_ICS_Handle_t *pHandle) {
	(void) pHandle;
	//inv_start_pwms_and_bootstrap(); cannot do here, HRTIM, ADC3, SPI1, FDCAN1 not started yet
}

void ICS_SwitchOffPWM(PWMC_Handle_t *pHdl) {
	MC_PORT_SwitchOffPWM(pHdl);
}

void ICS_TurnOnLowSides(PWMC_Handle_t *pHdl, uint32_t ticks) {
	MC_PORT_TurnOnLowSides(pHdl, ticks);
}

bool PWMC_CurrentReadingCalibr(PWMC_Handle_t *pHandle, CRCAction_t action) {
	if (CRC_EXEC == action) {
		MC_PORT_CurrentReadingPolarization(pHandle);
		return true;
	}
	return false;
}

__attribute__ ((optimize("-Ofast")))
void ICS_GetPhaseCurrents(PWMC_Handle_t *pHdl, ab_t *Iab) {
	MC_PORT_GetPhaseCurrents(pHdl, Iab);
}

void* ICS_TIMx_UP_IRQHandler(PWMC_ICS_Handle_t *pHandle) {
	return (&(pHandle->_Super.Motor));
}
// pwm_common.c
void startTimers(void) {

}
