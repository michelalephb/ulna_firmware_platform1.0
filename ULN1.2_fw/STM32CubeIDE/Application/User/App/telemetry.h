#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>
#include <stdbool.h>
#include "Board/board.h"
#include "Board/sensors.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	float stages[3];
	bool initialized;
} TelemetryFloatFilter;

typedef struct {
	float stages[3];
	bool initialized;
} TelemetryRawFilter;

typedef struct {
	adc_raw_measurements_t raw;
	SensorReadings scaled;
} TelemetryData;

void telemetry_init(float raw_alpha, float scaled_alpha);
void telemetry_update(const adc_raw_measurements_t *raw_values);
void telemetry_reset(void);
float telemetry_filter_float(TelemetryFloatFilter *filter, float input, float alpha);
uint16_t telemetry_filter_raw(TelemetryRawFilter *filter, uint16_t input, float alpha);

extern TelemetryData telemetry;

#ifdef __cplusplus
}
#endif

#endif
