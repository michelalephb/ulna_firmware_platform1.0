#include "encoder_lut.h"

#include <string.h>
#include "encoders.h"
#include "bsp_flash.h"

static int16_t encoder_lut_single[ENCODER_LUT_SINGLE_REV_ITEMS] __attribute__((aligned(8))) = { 0 };
extern const int16_t encoder_lut_single_flash[ENCODER_LUT_SINGLE_REV_ITEMS];

void encoder_lut_init(void) {
	memset(encoder_lut_single, 0, sizeof(encoder_lut_single));
}

void encoder_lut_compute_single(int16_t offset, size_t motor_poles) {
	for (uint16_t i = 0; i < ENCODER_LUT_SINGLE_REV_ITEMS; i++) {
		encoder_lut_single[i] = ((int16_t) i << 3) * motor_poles + offset;
	}
}

int16_t encoder_lut_get_angle(int16_t encoder_raw_angle) {
	size_t index = ((uint16_t) encoder_raw_angle) >> 3;
	int16_t ret = (int16_t) encoder_lut_single[index]; // reduce 16->13 bit due to 32k ram
	return ret;
}

void lut_write(int16_t val, int16_t encoder_raw_angle) {
	if (val == 0) {
		val++;
	}
	size_t index = ((uint16_t) encoder_raw_angle) >> 3;
	encoder_lut_single[index] = val; // reduce 16->13 bit due to 32k ram
}

size_t lut_count_empty_slots() {
	size_t count = 0;
	for (size_t i = 0; i < ENCODER_LUT_SINGLE_REV_ITEMS; i++) {
		if (encoder_lut_single[i] == 0) {
			count++;
		}
	}
	return count;
}

bool encoder_lut_is_flash_filled() {
	const int16_t not_programmed = (int16_t) 0xffff;
	uint16_t empty_cnt = 0;
	for (size_t i = 0; i < ENCODER_LUT_SINGLE_REV_ITEMS; i++) {
		if (encoder_lut_single_flash[i] == not_programmed || encoder_lut_single_flash[i] == 0) {
			empty_cnt++;
		}
	}
	return empty_cnt < ENCODER_LUT_SINGLE_REV_ITEMS / 10;
}

void encoder_lut_copy_flash_to_ram() {
	memcpy(encoder_lut_single, &encoder_lut_single_flash, sizeof(encoder_lut_single));
}

void encoder_lut_copy_ram_to_flash() {
	// Check to confirm assumed LUT size. We need to manually map raw LUT to flash pages later
	if ((sizeof(encoder_lut_single[0]) != 2 || sizeof(encoder_lut_single) != 0x4000 || sizeof(encoder_lut_single_flash) != 0x4000)) {
		Error_Handler();
		return;
	}
	const uint8_t *flash_start = (const uint8_t*) encoder_lut_single_flash;
	const uint8_t *flash_end = flash_start + sizeof(encoder_lut_single_flash);
	const uint8_t *data_start = (const uint8_t*) encoder_lut_single;
	bsp_flash_erase_range(flash_start, flash_end); // Took 244ms
	bsp_flash_program_size(data_start, sizeof(encoder_lut_single), flash_start); // Took 244ms
}
