#include "cmsis_os.h"
#include "mc_api.h"
#include "mc_config.h"
#include "motorcontrol.h"
#include "parameters_conversion.h"
#include "open_loop.h"

#include "Board/encoder_lut.h"
#include "Board/inverter.h"
#include "Foc/foc.h"
#include "Foc/angle.h"
#include "App/telemetry.h"
#include "App/common.h"

qd_t Vqd_ol;

int16_t foc_ampere_to_fixed(float current_ampere) {
	return (int16_t) (current_ampere * (float) CURRENT_CONV_FACTOR );
}

float foc_fixed_to_ampere(int16_t fixed_current) {
	return (float) fixed_current * (float) CURRENT_CONV_FACTOR_INV;
}

void foc_init(void) {
	foc_angle_init();
}

bool foc_start(void) {
	inv_start_pwms_and_bootstrap();
	extern void mc_port_enable_isr(void);
	mc_port_enable_isr();
	foc_set_qd_current_ampere(0, 0);
	bool ret = MC_StartMotor1();
	foc_set_qd_current_ampere(0, 0);
//	foc_set_speed_rpm(0, 0);
	return ret;
}

bool foc_stop(void) {
	return MC_StopMotor1();
}

void foc_set_control_mode(FocControlMode mode) {
	Mci[0].Iqdref.q = 0;
	Mci[0].Iqdref.d = 0;
	Mci[0].pFOCVars->Iqdref.q = 0;
	Mci[0].pFOCVars->Iqdref.d = 0;
	PIDIdHandle_M1.wIntegralTerm = 0;
	PIDIqHandle_M1.wIntegralTerm = 0;
	switch (mode) {
	case FOC_OPEN_LOOP_CURRENT:
		MCI_SetOpenLoopCurrentMode(pMCI[M1 ]);
		break;
	case FOC_OPEN_LOOP_VOLTAGE:
		MCI_SetOpenLoopVoltageMode(pMCI[M1 ]);
		break;
	case FOC_TORQUE_MODE:
		STC_SetControlMode(pMCI[M1 ]->pSTC, MCM_TORQUE_MODE);
		break;
	case FOC_SPEED_MODE:
		MCI_SetSpeedMode(pMCI[M1 ]);
		break;
	default:
		break;
	}
}

void foc_set_open_loop_voltage(float q, float d) {
	float vbus = telemetry.scaled.bus_voltage_v;
	float max_period = inv_get_period_reg_channel();
	// (float x, float in_min, float in_max, float out_min, float out_max
	float scale = map_float(vbus, 0, vbus, 0, max_period);
	Vqd_ol.q = q * scale;
	Vqd_ol.d = d * scale;
	OL_UpdateVoltage(&OpenLoop_ParamsM1, Vqd_ol.q); // only sets q
}

void foc_set_open_loop_electrical_angle(int16_t electrical_angle_ddp) {
	VSS_SetElAngle(pMCI[M1 ]->pVSS, electrical_angle_ddp);
}

void foc_set_open_loop_speed_rpm(float mechanical_speed_rpm) {
	int16_t speed_unit = (int16_t) ((mechanical_speed_rpm * (float) SPEED_UNIT) / (float) U_RPM);
	// VSS_SetMecAcceleration(pMCI[M1]->pVSS,speed_unit, 0U);
	MCI_ExecSpeedRamp(pMCI[M1 ], speed_unit, 0);
}

void foc_set_open_loop_relative_distance_revolutions(float revolutions) {
	int16_t current_angle = pMCI[M1 ]->pVSS->hElAngleAccu;
	int16_t target_angle = (int16_t) (current_angle + revolutions * 65536.0f * POLE_PAIR_NUM);
	foc_set_open_loop_electrical_angle(target_angle);
}

void foc_set_open_loop_absolute_distance_revolutions(float revolutions) {
	int16_t target_angle = (int16_t) (revolutions * 65536.0f * POLE_PAIR_NUM);
	foc_set_open_loop_electrical_angle(target_angle);
}

void foc_set_torque_ampere(float torque_ampere, uint16_t ramp_duration_ms) {
	MC_ProgramTorqueRampMotor1_F(torque_ampere, ramp_duration_ms);
}

void foc_set_speed_rpm(float mechanical_speed_rpm, uint16_t ramp_duration_ms) {
	MC_ProgramSpeedRampMotor1_F(mechanical_speed_rpm, ramp_duration_ms);
}

void foc_set_qd_current_ampere(float q_ampere, float d_ampere) {
	qd_f_t current_reference = { q_ampere, d_ampere };
	// It also sets LastModalitySetByUser to MCM_TORQUE_MODE if not in MCM_OPEN_LOOP_CURRENT_MODE
	MC_SetCurrentReferenceMotor1_F(current_reference);
}

void foc_set_pid_max_phase_voltage(int16_t pid_limit_raw) {
	if (pid_limit_raw < 0) {
		return;
	}
	PID_SetUpperOutputLimit(&PIDIqHandle_M1, pid_limit_raw);
	PID_SetLowerOutputLimit(&PIDIqHandle_M1, -pid_limit_raw);
	PID_SetUpperOutputLimit(&PIDIdHandle_M1, pid_limit_raw);
	PID_SetLowerOutputLimit(&PIDIdHandle_M1, -pid_limit_raw);
}

void foc_set_pid_gains(float q_kp, float q_ki, float d_kp, float d_ki) {
	PID_SetKP(&PIDIqHandle_M1, (int16_t) (q_kp * PIDIqHandle_M1.hKpDivisor));
	PID_SetKI(&PIDIqHandle_M1, (int16_t) (q_ki * PIDIqHandle_M1.hKiDivisor));
	PID_SetKP(&PIDIdHandle_M1, (int16_t) (d_kp * PIDIdHandle_M1.hKpDivisor));
	PID_SetKI(&PIDIdHandle_M1, (int16_t) (d_ki * PIDIdHandle_M1.hKiDivisor));
}

void foc_set_sensor(FocSensorSelection sensor) {
	if (sensor == FOC_SENSOR_VIRTUAL_OPEN_LOOP) {
		STC_SetSpeedSensor(pMCI[M1 ]->pSTC, &VirtualSpeedSensorM1._Super);
	} else {
		STC_SetSpeedSensor(pMCI[M1 ]->pSTC, &STO_PLL_M1._Super);
	}
}

int16_t foc_get_encoder_lut_angle(void) {
	extern int16_t raw_angle;
	return encoder_lut_get_angle(raw_angle);
}

qd_f_t foc_get_current_ampere(void) {
	return MC_GetIqdMotor1_F();
}

qd_f_t foc_get_current_reference_ampere(void) {
	return MC_GetIqdrefMotor1_F();
}

qd_t OL_VqdConditioning(const OpenLoop_Handle_t *pHandle) {
	return (Vqd_ol);
}
