#ifndef SENSORS_H
#define SENSORS_H

#include <stdint.h>

// #define ADC_REF_V 3.3f
// #define ADC_MAX_COUNT         4096U
// #define ADC_REF_MIDPOINT          (ADC_REF_V / 2.0f)

#define KELVIN_OFFSET        273.15f

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The NTC coefficients use the Steinhart-Hart equation.
 * Resistance moved away as pull_up/down configuration available
 */
typedef struct {
	float A;
	float B;
	float C;
} Sensor_NTC;

typedef struct {
	float scale;
	int16_t prescale_offset;
} SensorLinear;

typedef struct {
	uint32_t timestamp_ms;
	float bus_voltage_v;
	float bus_current_a;
	float phase_u_current_a;
	float phase_v_current_a;
	float phase_w_current_a;
	float motor_temperature_c;
	float mcu_temperature_c;
	float phase_u_temperature_c;
	float phase_v_temperature_c;
	float phase_w_temperature_c;
} SensorReadings;

/* Returns physical readings from one snapshot; timestamp_ms is HAL tick time. */
SensorReadings board_sensors_read(void);

/* The fixed resistor connects to 3v3; the NTC connects to gnd. */
float get_resistance_pullup(float resistance, uint16_t adc_raw);

/* The fixed resistor connects to gnd; the NTC connects to 3v3. */
float get_resistance_pulldown(float resistance, uint16_t adc_raw);

float get_ntc_k(const Sensor_NTC *ntc, float ntc_res);
float get_ntc_c(const Sensor_NTC *ntc, float ntc_res);

/*
 * Converts the ADC reading to voltage, then returns scale * voltage + offset.
 * The scale and offset therefore use the units of the quantity being measured.
 */
float get_linear(const SensorLinear *sensor, uint16_t adc_raw);

typedef enum {
	Sensor_NTC_PULLUP, Sensor_NTC_PULLDOWN
} Sensor_NTC_OPT;
typedef struct {
	Sensor_NTC sh;
	float R;
	Sensor_NTC_OPT pullup_mode;
} Sensor_NTC_R;

// Helpers to cleanup NTC API
static inline float get_resistance(const Sensor_NTC_R *ntc_r, uint16_t adc_raw) {
	if (ntc_r->pullup_mode == Sensor_NTC_PULLUP) {
		return get_resistance_pullup(ntc_r->R, adc_raw);
	}
	return get_resistance_pulldown(ntc_r->R, adc_raw);
}

static inline float get_ntc_r_k(const Sensor_NTC_R *ntc_r, uint16_t adc_raw) {
	return get_ntc_k(&ntc_r->sh, get_resistance(ntc_r, adc_raw));
}

static inline float get_ntc_r_c(const Sensor_NTC_R *ntc_r, uint16_t adc_raw) {
	return get_ntc_c(&ntc_r->sh, get_resistance(ntc_r, adc_raw));
}

#ifdef __cplusplus
}
#endif

#endif /* SENSORS_H */
