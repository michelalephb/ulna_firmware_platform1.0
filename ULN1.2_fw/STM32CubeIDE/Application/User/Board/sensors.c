#include "sensors.h"
#include "board.h"

#include <math.h>
#include <stddef.h>

float get_resistance_pullup(float resistance, uint16_t adc_raw) {
	return resistance * ((float) adc_raw / (float) (ADC_MAX_COUNT - adc_raw));
}

float get_resistance_pulldown(float resistance, uint16_t adc_raw) {
	return resistance * ((float) (ADC_MAX_COUNT - adc_raw) / (float) adc_raw);
}

//float get_resistance_pullup(const Sensor_NTC *ntc, uint16_t adc_raw) {
//	/*
//	 * Assumes the fixed resistor connects to 3.3 V and the NTC connects
//	 * between the ADC input and ground.
//	 */
//	return ntc->R * ((float) adc_raw / (float) (ADC_MAX_COUNT - adc_raw));
//}

float get_ntc_k(const Sensor_NTC *ntc, float ntc_res) {
	float log_resistance = logf(ntc_res);
	float inverse_temperature = ntc->A + (ntc->B * log_resistance) + (ntc->C * log_resistance * log_resistance * log_resistance);
	return 1.0f / inverse_temperature;
}

float get_ntc_c(const Sensor_NTC *ntc, float ntc_res) {
	float temperature_kelvin = get_ntc_k(ntc, ntc_res);
	return temperature_kelvin - KELVIN_OFFSET;
}

float get_linear(const SensorLinear *sensor, uint16_t adc_raw) {
	int16_t raw = sensor->prescale_offset + (int16_t) adc_raw;
	float voltage = ((float) raw * ADC_REF_V) / (float) ADC_MAX_COUNT;
	return (sensor->scale * voltage);
}

