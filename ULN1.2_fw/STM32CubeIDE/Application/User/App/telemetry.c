#include <string.h>

#include "App/telemetry.h"

TelemetryData telemetry;
static TelemetryFloatFilter scaled_filters[10];
static TelemetryRawFilter raw_filters[11];
static float configured_raw_alpha;
static float configured_scaled_alpha;

void telemetry_reset(void) {
	memset(&telemetry, 0, sizeof(telemetry));
	memset(scaled_filters, 0, sizeof(scaled_filters));
	memset(raw_filters, 0, sizeof(raw_filters));
}

void telemetry_init(float raw_alpha, float scaled_alpha) {
	configured_raw_alpha = raw_alpha;
	configured_scaled_alpha = scaled_alpha;
	telemetry_reset();
}

float telemetry_filter_float(TelemetryFloatFilter *filter, float input, float alpha) {
	if (!filter->initialized) {
		for (size_t stage = 0U; stage < 3U; ++stage) {
			filter->stages[stage] = input;
		}
		filter->initialized = true;
		return input;
	}

	float output = input;
	for (size_t stage = 0U; stage < 3U; ++stage) {
		filter->stages[stage] += alpha * (output - filter->stages[stage]);
		output = filter->stages[stage];
	}
	return output;
}

uint16_t telemetry_filter_raw(TelemetryRawFilter *filter, uint16_t input, float alpha) {
	if (!filter->initialized) {
		for (size_t stage = 0U; stage < 3U; ++stage) {
			filter->stages[stage] = (float) input;
		}
		filter->initialized = true;
		return input;
	}

	float output = (float) input;
	for (size_t stage = 0U; stage < 3U; ++stage) {
		filter->stages[stage] += alpha * (output - filter->stages[stage]);
		output = filter->stages[stage];
	}
	return (uint16_t) (output + 0.5f);
}

void telemetry_update(const adc_raw_measurements_t *raw_values) {
	if (raw_values == NULL) {
		return;
	}

	telemetry.raw.u_ia = telemetry_filter_raw(&raw_filters[0], raw_values->u_ia, configured_raw_alpha);
	telemetry.raw.u_temp = telemetry_filter_raw(&raw_filters[1], raw_values->u_temp, configured_raw_alpha);
	telemetry.raw.v_temp = telemetry_filter_raw(&raw_filters[2], raw_values->v_temp, configured_raw_alpha);
	telemetry.raw.mcu_temp = telemetry_filter_raw(&raw_filters[3], raw_values->mcu_temp, configured_raw_alpha);
	telemetry.raw.v_ia = telemetry_filter_raw(&raw_filters[4], raw_values->v_ia, configured_raw_alpha);
	telemetry.raw.motor_temp = telemetry_filter_raw(&raw_filters[5], raw_values->motor_temp, configured_raw_alpha);
	telemetry.raw.w_temp = telemetry_filter_raw(&raw_filters[6], raw_values->w_temp, configured_raw_alpha);
	telemetry.raw.bus_v = telemetry_filter_raw(&raw_filters[7], raw_values->bus_v, configured_raw_alpha);
	telemetry.raw.bus_ia = telemetry_filter_raw(&raw_filters[8], raw_values->bus_ia, configured_raw_alpha);
	telemetry.raw.mcu_vbat = telemetry_filter_raw(&raw_filters[9], raw_values->mcu_vbat, configured_raw_alpha);
	telemetry.raw.mcu_vrefint = telemetry_filter_raw(&raw_filters[10], raw_values->mcu_vrefint, configured_raw_alpha);

	SensorReadings scaled = board_sensors_read();
	telemetry.scaled.bus_voltage_v = telemetry_filter_float(&scaled_filters[0], scaled.bus_voltage_v, configured_scaled_alpha);
	telemetry.scaled.bus_current_a = telemetry_filter_float(&scaled_filters[1], scaled.bus_current_a, configured_scaled_alpha);
	telemetry.scaled.phase_u_current_a = telemetry_filter_float(&scaled_filters[2], scaled.phase_u_current_a, configured_scaled_alpha);
	telemetry.scaled.phase_v_current_a = telemetry_filter_float(&scaled_filters[3], scaled.phase_v_current_a, configured_scaled_alpha);
	telemetry.scaled.phase_w_current_a = telemetry_filter_float(&scaled_filters[4], scaled.phase_w_current_a, configured_scaled_alpha);
	telemetry.scaled.motor_temperature_c = telemetry_filter_float(&scaled_filters[5], scaled.motor_temperature_c, configured_scaled_alpha);
	telemetry.scaled.mcu_temperature_c = telemetry_filter_float(&scaled_filters[6], scaled.mcu_temperature_c, configured_scaled_alpha);
	telemetry.scaled.phase_u_temperature_c = telemetry_filter_float(&scaled_filters[7], scaled.phase_u_temperature_c,
			configured_scaled_alpha);
	telemetry.scaled.phase_v_temperature_c = telemetry_filter_float(&scaled_filters[8], scaled.phase_v_temperature_c,
			configured_scaled_alpha);
	telemetry.scaled.phase_w_temperature_c = telemetry_filter_float(&scaled_filters[9], scaled.phase_w_temperature_c,
			configured_scaled_alpha);
}
