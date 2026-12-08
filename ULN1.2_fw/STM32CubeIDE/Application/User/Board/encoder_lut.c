#include "encoder_lut.h"

#include <string.h>
#include "encoders.h"

static int16_t encoder_lut_single[ENCODER_LUT_SINGLE_REV_ITEMS];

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
	size_t index = ((uint16_t) encoder_raw_angle) >> 3;
	encoder_lut_single[index] = val; // reduce 16->13 bit due to 32k ram

}
