#include "angle.h"

#include <stdbool.h>
#include <stdint.h>
#include <limits.h>
#include <math.h>
#include <string.h>

#include "Board/encoders.h"
#include "Board/encoder_lut.h"

FocAngle foc_angle;

static void foc_angle_wrap(void) {
	if (foc_angle.angle > (float) INT16_MAX)
		foc_angle.angle -= 65535.0f;
	else if (foc_angle.angle < (float) INT16_MIN)
		foc_angle.angle += 65535.0f;
}

void foc_angle_inc(void) {
	foc_angle.angle += foc_angle.speed;
	foc_angle.el_distance += foc_angle.speed;
	foc_angle_wrap();
}

void foc_angle_init(void) {
	memset(&foc_angle, 0, sizeof(foc_angle));
	foc_angle_forced();
}

void foc_angle_forced(void) {
	foc_angle.angle = (float) encoder_lut_get_angle(raw_angle);
	foc_angle.forced = true;
}

void foc_angle_encoder(void) {
	foc_angle.forced = false;
}

void foc_angle_set_save(float abs) {
	if (!isfinite(abs)) {
		return;
	}

	foc_angle.angle = fmodf(abs, 65536.0f);
	foc_angle_wrap();
}

void foc_angle_inc_save(float rel) {
	foc_angle_set_save(foc_angle.angle + rel);
}
