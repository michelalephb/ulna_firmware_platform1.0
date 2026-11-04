#include "main.h"
#include "Board/board.h"

void inv_set_gate_driver_enabled(bool active) {
	HAL_GPIO_WritePin(MCU_STB_GPIO_Port, MCU_STB_Pin, active ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void board_set_status_led(bool active) {
	HAL_GPIO_WritePin(MCU_LED_GPIO_Port, MCU_LED_Pin, active ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
