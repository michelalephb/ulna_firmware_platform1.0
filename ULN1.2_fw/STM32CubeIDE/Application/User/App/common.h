#ifndef COMMON
#define COMMON

#ifndef ROUND_UP
#define ROUND_UP(x) ((int)((x) + 0.5f))
#endif

#ifndef ROUND_DOWN
#define ROUND_DOWN(x) ((int)((x) - 0.5f))
#endif

#ifndef ROUND
#define ROUND(x) ((x) < 0 ? ROUND_DOWN(x) : ROUND_UP(x))
#endif

#ifndef ABS
#define ABS(x) ((x) > 0 ? (x) : -(x))
#endif

#ifndef MAX
#define MAX(x, y) ((x) > (y) ? (x) : (y))
#endif

#ifndef MIN
#define MIN(x, y) ((x) < (y) ? (x) : (y))
#endif

#ifndef CONSTRAIN
#define CONSTRAIN(value, lower, upper) ((value) < (lower) ? (lower) : ((value) > (upper) ? (upper) : (value)))
#endif

static inline long map_long(long x, long in_min, long in_max, long out_min, long out_max) {
	return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
static inline float map_float(float x, float in_min, float in_max, float out_min, float out_max) {
	return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
#endif /* COMMON */
