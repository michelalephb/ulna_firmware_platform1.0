#ifndef ENCODERS_H_
#define ENCODERS_H_

#include "main.h"
#include <stdint.h>

extern volatile int16_t raw_angle;

// Set angle digital filter window and start angle measurement using DMA
void encoders_start(uint8_t filter_window);

void encoders_spi_init(void);
void encoders_spi_it_enable(void);
void encoders_spi_it_disable(void);
HAL_StatusTypeDef encoders_start_angle_dma(void);
HAL_StatusTypeDef encoders_stop_angle_dma(void);

#endif /* ENCODERS_H_ */
