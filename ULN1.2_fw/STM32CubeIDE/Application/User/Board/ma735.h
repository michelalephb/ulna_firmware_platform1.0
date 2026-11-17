#ifndef MA735_H_
#define MA735_H_

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
	MA735_REGISTER_ZERO_LSB = 0x00,
	MA735_REGISTER_ZERO_MSB = 0x01,
	MA735_REGISTER_BIAS_TRIM = 0x02,
	MA735_REGISTER_TRIMMING_DIR = 0x03,
	MA735_REGISTER_PPT_ILIP = 0x04,
	MA735_REGISTER_PPT_MSB = 0x05,
	MA735_REGISTER_MAG_THRESH = 0x06,
	MA735_REGISTER_ROT_DIR = 0x09,
	MA735_REGISTER_FILTER_WINDOW = 0x0E,
	MA735_REGISTER_HYSTERESIS = 0x10,
	MA735_REGISTER_MAG_STATUS = 0x1B
} ma735_register_t;

typedef enum {
	MA735_ROTATION_CLOCKWISE = 0, MA735_ROTATION_COUNTERCLOCKWISE = 1
} ma735_rotation_dir_t;

typedef struct {
	uint8_t bct;
	bool enable_x;
	bool enable_y;
} ma735_bias_trimming_t;

typedef struct {
	uint16_t pulses_per_turn;
	uint8_t index_len_pos;
} ma735_abz_settings_t;

typedef struct {
	uint8_t low;
	uint8_t high;
} ma735_mag_thresholds_t;

typedef struct {
	uint8_t level;
	bool is_too_low;
	bool is_too_high;
} ma735_flux_estimate_t;

HAL_StatusTypeDef ma735_read_angle(SPI_HandleTypeDef *hspi, uint16_t *angle);
HAL_StatusTypeDef ma735_read_register(SPI_HandleTypeDef *hspi, ma735_register_t reg, uint8_t *value);
HAL_StatusTypeDef ma735_write_register(SPI_HandleTypeDef *hspi, ma735_register_t reg, uint8_t value);

HAL_StatusTypeDef ma735_set_zero_setting(SPI_HandleTypeDef *hspi, uint16_t zero_value);
HAL_StatusTypeDef ma735_get_zero_setting(SPI_HandleTypeDef *hspi, uint16_t *zero_value);
HAL_StatusTypeDef ma735_set_bias_trimming(SPI_HandleTypeDef *hspi, const ma735_bias_trimming_t *trim);
HAL_StatusTypeDef ma735_get_bias_trimming(SPI_HandleTypeDef *hspi, ma735_bias_trimming_t *trim);
HAL_StatusTypeDef ma735_set_abz_settings(SPI_HandleTypeDef *hspi, const ma735_abz_settings_t *settings);
HAL_StatusTypeDef ma735_get_abz_settings(SPI_HandleTypeDef *hspi, ma735_abz_settings_t *settings);
HAL_StatusTypeDef ma735_set_mag_thresholds(SPI_HandleTypeDef *hspi, const ma735_mag_thresholds_t *thresholds);
HAL_StatusTypeDef ma735_get_mag_thresholds(SPI_HandleTypeDef *hspi, ma735_mag_thresholds_t *thresholds);
HAL_StatusTypeDef ma735_set_rotation_direction(SPI_HandleTypeDef *hspi, ma735_rotation_dir_t direction);
HAL_StatusTypeDef ma735_get_rotation_direction(SPI_HandleTypeDef *hspi, ma735_rotation_dir_t *direction);
HAL_StatusTypeDef ma735_set_filter_window(SPI_HandleTypeDef *hspi, uint8_t filter_window);
HAL_StatusTypeDef ma735_get_filter_window(SPI_HandleTypeDef *hspi, uint8_t *filter_window);
HAL_StatusTypeDef ma735_set_hysteresis(SPI_HandleTypeDef *hspi, uint8_t hysteresis);
HAL_StatusTypeDef ma735_get_hysteresis(SPI_HandleTypeDef *hspi, uint8_t *hysteresis);
HAL_StatusTypeDef ma735_estimate_flux_strength(SPI_HandleTypeDef *hspi, ma735_flux_estimate_t *estimate);

#endif /* MA735_H_ */
