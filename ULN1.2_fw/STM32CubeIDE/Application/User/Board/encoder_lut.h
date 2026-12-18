#ifndef ENCODER_LUT_H
#define ENCODER_LUT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ENCODER_LUT_SINGLE_REV_ITEMS 8192U
#define ENCODER_LUT_SINGLE_REV_SIZE (ENCODER_LUT_SINGLE_REV_ITEMS*2)

typedef enum {
	ENCODER_LUT_NOT_STARTED = 0, ENCODER_LUT_READY, ENCODER_LUT_VERIFY_FAILED, ENCODER_LUT_CAPTURE_IN_PROGRESS
} EncoderLutStatus;

void encoder_lut_init(void);
void encoder_lut_compute_single(int16_t offset, size_t motor_poles);
int16_t encoder_lut_get_angle(int16_t encoder_raw_angle);
void lut_write(int16_t val, int16_t encoder_raw_angle);
size_t lut_count_empty_slots();

bool encoder_lut_is_flash_filled();
void encoder_lut_copy_flash_to_ram();
void encoder_lut_copy_ram_to_flash();

#endif
