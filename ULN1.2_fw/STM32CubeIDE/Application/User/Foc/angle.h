#ifndef FOC_ANGLE_H
#define FOC_ANGLE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct FocAngle {
	float angle;
	float el_distance;
	float speed;
	float target_speed;
	float acc;
	bool forced;
} FocAngle;

extern FocAngle foc_angle;

void foc_angle_init(void);
void foc_angle_forced(void);
void foc_angle_encoder(void);
void foc_angle_inc(void);
void foc_angle_set_save(float abs);
void foc_angle_inc_save(float rel);
#endif /* FOC_ANGLE_H */

