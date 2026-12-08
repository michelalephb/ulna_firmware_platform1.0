#include "main.h"
#include "sensors.h"
#include "Board/board.h"

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;
extern HRTIM_HandleTypeDef hhrtim1;
extern FDCAN_HandleTypeDef hfdcan1;

adc_raw_measurements_t adc_raw_measurements;
// clang-format off
// @formatter:off
static  SensorLinear bus_voltage_scale = {
	.scale = VOLTAGE_DIVIDER_SCALE(BOARD_BUS_DIV_R_HIGH_OHM, BOARD_BUS_DIV_R_LOW_OHM),
	.prescale_offset = 0.0f
};

static  SensorLinear bus_current_scale = {
	.scale = 8.68f, // Calibrated at 3A. todo calibrate again at 10A
	.prescale_offset = 0.0f
};

static  SensorLinear phase_u_current_scale = {
	.scale = -46.0f, // Calibrated at 3A. todo calibrate again at 10A
	.prescale_offset = (int16_t)-2042 // todo add auto offset calibration
};

static SensorLinear phase_v_current_scale = {
	.scale = -46.0f,
	.prescale_offset = (int16_t)-2042
};

/* Steinhart-Hart coefficients are estimates and need calibration. */
#define BOARD_NTC_MOTOR_PULLUP  (10000.0f)
static const Sensor_NTC_R motor_ntc = {
	.sh = {
		.A = 0.001129148f,
		.B = 0.000234125f,
		.C = 0.0000000876741f
	},
	.R = BOARD_NTC_MOTOR_PULLUP,
	.pullup_mode = Sensor_NTC_PULLUP
};

/* Steinhart-Hart coefficients are estimates and need calibration. */
#define BOARD_NTC_PCB_PULLUP  (10000.0f)
static const Sensor_NTC_R phase_ntc = {
	.sh = {
		.A = 1.0948e-3f,
		.B = 2.3866e-4f,
		.C = 7.8214e-8f
	},
	.R = BOARD_NTC_PCB_PULLUP,
	.pullup_mode = Sensor_NTC_PULLUP
};
volatile float mcu_temp_wrong;
SensorReadings board_sensors_read(void) {
	mcu_temp_wrong = __HAL_ADC_CALC_TEMPERATURE(ADC_REF_V, adc_raw_measurements.mcu_temp, ADC_RESOLUTION_12B); // todo fix measurement. Shows -75c, cause unknown.
	SensorReadings readings = {
		.bus_voltage_v = get_linear(&bus_voltage_scale, adc_raw_measurements.bus_v),
		.bus_current_a = get_linear(&bus_current_scale, adc_raw_measurements.bus_ia),
		.phase_u_current_a = get_linear(&phase_u_current_scale, adc_raw_measurements.u_ia),
		.phase_v_current_a = get_linear(&phase_v_current_scale, adc_raw_measurements.v_ia),
		.motor_temperature_c = get_ntc_r_c(&motor_ntc, adc_raw_measurements.motor_temp),
		.mcu_temperature_c  = 133.9365f - 0.1031746f * adc_raw_measurements.mcu_temp, // todo need calibration and verification across boards
		.phase_u_temperature_c = get_ntc_r_c(&phase_ntc, adc_raw_measurements.u_temp),
		.phase_v_temperature_c = get_ntc_r_c(&phase_ntc, adc_raw_measurements.v_temp),
		.phase_w_temperature_c = get_ntc_r_c(&phase_ntc, adc_raw_measurements.w_temp)
	};
	readings.phase_w_current_a = -readings.phase_u_current_a - readings.phase_v_current_a;
	return readings;
}
//@formatter:on
// clang-format on
void board_set_status_led(bool active) {
	(void) active;
#warning "todo Status LED inactive. port ASPEC from uart 1 to uart2 and restore PB7.GPIO_Label=MCU_LED"
	// Also handle generated PB4.GPIO_Label=M1_EN_DRIVER. 
	// In use: PC13.GPIO_Label=MCU_STB
//	HAL_GPIO_WritePin(MCU_LED_GPIO_Port, MCU_LED_Pin, active ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void board_init(void) {
	HAL_ADC_Stop_DMA(&hadc1); // Injected conversion started by MCSDC
	HAL_ADC_Stop_DMA(&hadc2); // Injected conversion started by MCSDC
	HAL_ADC_Stop_DMA(&hadc3);
	HAL_Delay(10);
	HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
	HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
	HAL_ADCEx_Calibration_Start(&hadc3, ADC_SINGLE_ENDED);
	// Triggered by HRTIM ~20-50k
	HAL_ADC_Start_DMA(&hadc1, (uint32_t*) &adc_raw_measurements.u_ia, 4);
	HAL_ADC_Start_DMA(&hadc2, (uint32_t*) &adc_raw_measurements.v_ia, 3);
	// Works in continuous mode, ~250hz
	HAL_ADC_Start_DMA(&hadc3, (uint32_t*) &adc_raw_measurements.bus_v, 4);
	// Leave ISR DMA_TC enabled only for adc1 or adc2
	__HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT);
	__HAL_DMA_DISABLE_IT(hadc2.DMA_Handle, (DMA_IT_TC | DMA_IT_HT | DMA_IT_TE));
	__HAL_DMA_DISABLE_IT(hadc3.DMA_Handle, (DMA_IT_TC | DMA_IT_HT | DMA_IT_TE));
}

void board_enable_foc_isr(bool en) {
	if (en) {
		__HAL_DMA_ENABLE_IT(hadc1.DMA_Handle, DMA_IT_TC);
	} else {
		__HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_TC);
	}
}

// todo remove adc isr frequency test code
volatile size_t tim_master_period;
volatile size_t tim_a_period;
volatile size_t tim_master;
volatile size_t tim_a;
volatile size_t cnt = 0;
typedef struct {
	size_t start_time;
	size_t isr_count;
	float freq;
} adc_isr_test;
adc_isr_test isr_req_tst[3] = { 0 };

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
	tim_master = __HAL_HRTIM_GetCounter(&hhrtim1, HRTIM_TIMERINDEX_MASTER);
	tim_a = __HAL_HRTIM_GetCounter(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A);
	tim_master_period = __HAL_HRTIM_GetPeriod(&hhrtim1, HRTIM_TIMERINDEX_MASTER);
	tim_a_period = __HAL_HRTIM_GetPeriod(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A);
	cnt++;
	/*
	 Expected:
	 tim_master ~ tim_master_period/2. ADC samples in the middle of PWM cycle : Pass
	 */

	adc_isr_test *tst;
	if (hadc == &hadc1) {
		tst = &isr_req_tst[0];
	} else if (hadc == &hadc2) {
		tst = &isr_req_tst[1];
	} else if (hadc == &hadc3) {
		tst = &isr_req_tst[2];
	} else {
		return;
	}
	// Correct first measurement
	size_t hat_ticks = HAL_GetTick();
	if (tst->start_time == 0) {
		tst->start_time = hat_ticks;
	}
	// Calculate isr frequency for all enabled ADC ISRs
	tst->isr_count++;
	size_t time_delta = hat_ticks - tst->start_time;
	if (time_delta > 1000 && tst->isr_count > 5) {
		tst->freq = (float) tst->isr_count * 1000.0f / (float) time_delta;
		tst->start_time = hat_ticks;
		tst->isr_count = 0;
	}
}

void board_can_init() {
	HAL_FDCAN_Start(&hfdcan1);
	HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
}

bool board_can_send(CanHeader header, uint8_t *data) {
	FDCAN_TxHeaderTypeDef TxHeader;
	TxHeader.Identifier = header.addr;
	TxHeader.IdType = header.extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
	TxHeader.TxFrameType = header.remote ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
	TxHeader.DataLength = header.dlc;
	TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
	TxHeader.FDFormat = FDCAN_CLASSIC_CAN; // FDCAN_FD_CAN
	// TxHeader.RTR = CAN_RTR_DATA;
	TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	TxHeader.MessageMarker = 0; //msg user identifier
	return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, data) == HAL_OK;
}

uint32_t board_can_get_tx_queue_free_level() {
	return HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1);
}

// Example RX handler
FDCAN_RxHeaderTypeDef pRxHeader;
uint8_t can_rx_data[64];
HAL_StatusTypeDef can_rx_ret;
uint32_t can_rx_fifo0; // can hold 3 FD frames
uint32_t can_rx_fifo1; // not configured, probably can hold another 3 FD frames
uint32_t can_tx_fifo; // also can hold 3 FD frames

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
	(void) hfdcan; // Only one CAN instance used
	(void) RxFifo0ITs; // Only one FIFO used
	can_tx_fifo = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1);
	can_rx_fifo0 = HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0);
	can_rx_fifo1 = HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO1);
	can_rx_ret = HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &pRxHeader, can_rx_data);
}
