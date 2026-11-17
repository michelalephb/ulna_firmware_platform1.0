#include "ma735.h"
#include <stddef.h>

#define MA735_CMD_READ  (0x4000U)
#define MA735_CMD_WRITE (0x8000U)
#define MA735_MAG_LOW_BITS  (0x40U)
#define MA735_MAG_HIGH_BITS (0x80U)

HAL_StatusTypeDef ma735_read_register(SPI_HandleTypeDef *hspi, ma735_register_t reg, uint8_t *value) {
	uint16_t tx = (uint16_t) (MA735_CMD_READ | ((uint16_t) reg << 8));
	uint16_t tx_angle = 0U;
	uint16_t rx = 0U;
	HAL_StatusTypeDef status;

	if ((hspi == NULL) || (value == NULL)) {
		return HAL_ERROR;
	}

	status = HAL_SPI_TransmitReceive(hspi, (uint8_t*) &tx, (uint8_t*) &rx, 1U, HAL_MAX_DELAY);
	if (status != HAL_OK) {
		return status;
	}
	status = HAL_SPI_TransmitReceive(hspi, (uint8_t*) &tx_angle, (uint8_t*) &rx, 1U, HAL_MAX_DELAY);
	if (status == HAL_OK) {
		*value = (uint8_t) (rx >> 8);
	}
	return status;
}

HAL_StatusTypeDef ma735_write_register(SPI_HandleTypeDef *hspi, ma735_register_t reg, uint8_t value) {
	uint16_t tx = (uint16_t) (MA735_CMD_WRITE | ((uint16_t) reg << 8) | value);
	uint16_t tx_angle = 0U;
	uint16_t rx = 0U;
	HAL_StatusTypeDef status;

	if (hspi == NULL) {
		return HAL_ERROR;
	}

	status = HAL_SPI_TransmitReceive(hspi, (uint8_t*) &tx, (uint8_t*) &rx, 1U, HAL_MAX_DELAY);
	if (status != HAL_OK) {
		return status;
	}
	HAL_Delay(20U); // Wait for EEPROM write completion as datasheet requires
	return HAL_SPI_TransmitReceive(hspi, (uint8_t*) &tx_angle, (uint8_t*) &rx, 1U, HAL_MAX_DELAY);
}

HAL_StatusTypeDef ma735_read_angle(SPI_HandleTypeDef *hspi, uint16_t *angle) {
	uint16_t cmd = 0U;
	if ((hspi == NULL) || (angle == NULL)) {
		return HAL_ERROR;
	}
	return HAL_SPI_TransmitReceive(hspi, (uint8_t*) &cmd, (uint8_t*) angle, 1U, 10U);
}

HAL_StatusTypeDef ma735_set_zero_setting(SPI_HandleTypeDef *hspi, uint16_t zero_value) {
	HAL_StatusTypeDef status = ma735_write_register(hspi, MA735_REGISTER_ZERO_LSB, (uint8_t) (zero_value & 0xFFU));
	if (status != HAL_OK) {
		return status;
	}
	return ma735_write_register(hspi, MA735_REGISTER_ZERO_MSB, (uint8_t) ((zero_value >> 8) & 0xFFU));
}

HAL_StatusTypeDef ma735_get_zero_setting(SPI_HandleTypeDef *hspi, uint16_t *zero_value) {
	uint8_t lsb;
	uint8_t msb;
	HAL_StatusTypeDef status;
	if ((hspi == NULL) || (zero_value == NULL)) {
		return HAL_ERROR;
	}
	status = ma735_read_register(hspi, MA735_REGISTER_ZERO_LSB, &lsb);
	if (status != HAL_OK) {
		return status;
	}
	status = ma735_read_register(hspi, MA735_REGISTER_ZERO_MSB, &msb);
	if (status == HAL_OK) {
		*zero_value = (uint16_t) (((uint16_t) msb << 8) | lsb);
	}
	return status;
}

HAL_StatusTypeDef ma735_set_bias_trimming(SPI_HandleTypeDef *hspi, const ma735_bias_trimming_t *trim) {
	uint8_t et;
	HAL_StatusTypeDef status;
	if ((hspi == NULL) || (trim == NULL)) {
		return HAL_ERROR;
	}
	status = ma735_write_register(hspi, MA735_REGISTER_BIAS_TRIM, trim->bct);
	if (status != HAL_OK) {
		return status;
	}
	et = (uint8_t) ((trim->enable_y ? 0x02U : 0U) | (trim->enable_x ? 0x01U : 0U));
	return ma735_write_register(hspi, MA735_REGISTER_TRIMMING_DIR, et);
}

HAL_StatusTypeDef ma735_get_bias_trimming(SPI_HandleTypeDef *hspi, ma735_bias_trimming_t *trim) {
	uint8_t et;
	HAL_StatusTypeDef status;
	if ((hspi == NULL) || (trim == NULL)) {
		return HAL_ERROR;
	}
	status = ma735_read_register(hspi, MA735_REGISTER_BIAS_TRIM, &trim->bct);
	if (status != HAL_OK) {
		return status;
	}
	status = ma735_read_register(hspi, MA735_REGISTER_TRIMMING_DIR, &et);
	if (status == HAL_OK) {
		trim->enable_x = (et & 0x01U) != 0U;
		trim->enable_y = (et & 0x02U) != 0U;
	}
	return status;
}

HAL_StatusTypeDef ma735_set_abz_settings(SPI_HandleTypeDef *hspi, const ma735_abz_settings_t *settings) {
	uint8_t reg4;
	uint8_t reg5;
	HAL_StatusTypeDef status;
	if ((hspi == NULL) || (settings == NULL)) {
		return HAL_ERROR;
	}
	reg4 = (uint8_t) (((settings->pulses_per_turn & 0x03U) << 6) | ((settings->index_len_pos & 0x0FU) << 2));
	reg5 = (uint8_t) ((settings->pulses_per_turn >> 2) & 0xFFU);
	status = ma735_write_register(hspi, MA735_REGISTER_PPT_ILIP, reg4);
	if (status != HAL_OK) {
		return status;
	}
	return ma735_write_register(hspi, MA735_REGISTER_PPT_MSB, reg5);
}

HAL_StatusTypeDef ma735_get_abz_settings(SPI_HandleTypeDef *hspi, ma735_abz_settings_t *settings) {
	uint8_t reg4;
	uint8_t reg5;
	HAL_StatusTypeDef status;
	if ((hspi == NULL) || (settings == NULL)) {
		return HAL_ERROR;
	}
	status = ma735_read_register(hspi, MA735_REGISTER_PPT_ILIP, &reg4);
	if (status != HAL_OK) {
		return status;
	}
	status = ma735_read_register(hspi, MA735_REGISTER_PPT_MSB, &reg5);
	if (status == HAL_OK) {
		settings->pulses_per_turn = (uint16_t) (((uint16_t) reg5 << 2) | (reg4 >> 6));
		settings->index_len_pos = (uint8_t) ((reg4 >> 2) & 0x0FU);
	}
	return status;
}

HAL_StatusTypeDef ma735_set_mag_thresholds(SPI_HandleTypeDef *hspi, const ma735_mag_thresholds_t *thresholds) {
	uint8_t reg6;
	if ((hspi == NULL) || (thresholds == NULL)) {
		return HAL_ERROR;
	}
	reg6 = (uint8_t) (((thresholds->low & 0x07U) << 5) | ((thresholds->high & 0x07U) << 2));
	return ma735_write_register(hspi, MA735_REGISTER_MAG_THRESH, reg6);
}

HAL_StatusTypeDef ma735_get_mag_thresholds(SPI_HandleTypeDef *hspi, ma735_mag_thresholds_t *thresholds) {
	uint8_t reg6;
	HAL_StatusTypeDef status;
	if ((hspi == NULL) || (thresholds == NULL)) {
		return HAL_ERROR;
	}
	status = ma735_read_register(hspi, MA735_REGISTER_MAG_THRESH, &reg6);
	if (status == HAL_OK) {
		thresholds->low = (uint8_t) ((reg6 >> 5) & 0x07U);
		thresholds->high = (uint8_t) ((reg6 >> 2) & 0x07U);
	}
	return status;
}

HAL_StatusTypeDef ma735_set_rotation_direction(SPI_HandleTypeDef *hspi, ma735_rotation_dir_t direction) {
	if ((hspi == NULL) || (direction > MA735_ROTATION_COUNTERCLOCKWISE)) {
		return HAL_ERROR;
	}
	return ma735_write_register(hspi, MA735_REGISTER_ROT_DIR, (uint8_t) direction << 7);
}

HAL_StatusTypeDef ma735_get_rotation_direction(SPI_HandleTypeDef *hspi, ma735_rotation_dir_t *direction) {
	uint8_t reg9;
	HAL_StatusTypeDef status;
	if ((hspi == NULL) || (direction == NULL)) {
		return HAL_ERROR;
	}
	status = ma735_read_register(hspi, MA735_REGISTER_ROT_DIR, &reg9);
	if (status == HAL_OK) {
		*direction = (reg9 & 0x80U) != 0U ? MA735_ROTATION_COUNTERCLOCKWISE : MA735_ROTATION_CLOCKWISE;
	}
	return status;
}

HAL_StatusTypeDef ma735_set_filter_window(SPI_HandleTypeDef *hspi, uint8_t filter_window) {
	return ma735_write_register(hspi, MA735_REGISTER_FILTER_WINDOW, filter_window);
}

HAL_StatusTypeDef ma735_get_filter_window(SPI_HandleTypeDef *hspi, uint8_t *filter_window) {
	return ma735_read_register(hspi, MA735_REGISTER_FILTER_WINDOW, filter_window);
}

HAL_StatusTypeDef ma735_set_hysteresis(SPI_HandleTypeDef *hspi, uint8_t hysteresis) {
	return ma735_write_register(hspi, MA735_REGISTER_HYSTERESIS, hysteresis);
}

HAL_StatusTypeDef ma735_get_hysteresis(SPI_HandleTypeDef *hspi, uint8_t *hysteresis) {
	return ma735_read_register(hspi, MA735_REGISTER_HYSTERESIS, hysteresis);
}

HAL_StatusTypeDef ma735_estimate_flux_strength(SPI_HandleTypeDef *hspi, ma735_flux_estimate_t *estimate) {
	ma735_mag_thresholds_t saved_thresholds;
	ma735_mag_thresholds_t thresholds;
	uint8_t status_value;
	HAL_StatusTypeDef status;

	if ((hspi == NULL) || (estimate == NULL)) {
		return HAL_ERROR;
	}
	status = ma735_get_mag_thresholds(hspi, &saved_thresholds);
	if (status != HAL_OK) {
		return status;
	}
	(void) saved_thresholds;
	estimate->level = 0U;
	estimate->is_too_low = false;
	estimate->is_too_high = false;

	thresholds.low = 0U;
	thresholds.high = 7U;
	status = ma735_set_mag_thresholds(hspi, &thresholds);
	if (status != HAL_OK) {
		return status;
	}
	status = ma735_read_register(hspi, MA735_REGISTER_MAG_STATUS, &status_value);
	if (status != HAL_OK) {
		return status;
	}
	if ((status_value & MA735_MAG_LOW_BITS) != 0U) {
		estimate->level = 0U;
		estimate->is_too_low = true;
	} else if ((status_value & MA735_MAG_HIGH_BITS) != 0U) {
		estimate->level = 7U;
		estimate->is_too_high = true;
	}

	for (uint8_t level = 0U; level <= 7U; ++level) {
		thresholds.low = level;
		thresholds.high = level;
		status = ma735_set_mag_thresholds(hspi, &thresholds);
		if (status != HAL_OK) {
			return status;
		}
		status = ma735_read_register(hspi, MA735_REGISTER_MAG_STATUS, &status_value);
		if (status != HAL_OK) {
			return status;
		}
		if ((status_value & MA735_MAG_LOW_BITS) != 0U) {
			estimate->level = (level > 0U) ? (uint8_t) (level - 1U) : 0U;
			break;
		}
		estimate->level = level;
	}

	thresholds.low = 1U;
	thresholds.high = 6U;
	return ma735_set_mag_thresholds(hspi, &thresholds);
}

// extern SPI_HandleTypeDef hspi1;

// uint8_t regs[0x2FU];

// float test_encoder(void) {
// 	ma735_flux_estimate_t flux = { 0U, false, false };
// 	for (size_t i = 0U; i < sizeof(regs); ++i) {
// 		(void) ma735_read_register(&hspi1, (ma735_register_t) i, &regs[i]);
// 	}
// 	(void) ma735_estimate_flux_strength(&hspi1, &flux);
// 	return (float) flux.level + 0.0000001f;
// }
