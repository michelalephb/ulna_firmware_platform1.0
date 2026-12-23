#include "Board/encoders.h"
#include "Board/board.h"

#include "ma735.h"

extern SPI_HandleTypeDef hspi1;

volatile int16_t raw_angle;

static void ma735_configure_filter_window(SPI_HandleTypeDef *hspi, uint8_t filter_window) {
	uint8_t current;

	HAL_StatusTypeDef status = ma735_get_filter_window(hspi, &current);
	if (status != HAL_OK) {
		Error_Handler();
	}
	if (current != filter_window) {
		status = ma735_set_filter_window(hspi, filter_window);
		if (status != HAL_OK) {
			Error_Handler();
		}
	}
}

void encoders_spi_init(void) {
	HAL_SPI_DeInit(&hspi1);
	hspi1.Instance = SPI1;
	hspi1.Init.Mode = SPI_MODE_MASTER;
	hspi1.Init.Direction = SPI_DIRECTION_2LINES;
	hspi1.Init.DataSize = SPI_DATASIZE_16BIT;
	hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
	hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
	hspi1.Init.NSS = SPI_NSS_HARD_OUTPUT;
	hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
	hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
	hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
	hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
	hspi1.Init.CRCPolynomial = 7;
	hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
	hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
	if (HAL_SPI_Init(&hspi1) != HAL_OK) {
		Error_Handler();
	}
	return;
}

void encoders_spi_it_enable(void) {
	__HAL_SPI_ENABLE_IT(&hspi1, SPI_IT_TXE | SPI_IT_RXNE);
	__HAL_DMA_ENABLE_IT(hspi1.hdmatx, DMA_IT_HT);
	__HAL_DMA_ENABLE_IT(hspi1.hdmarx, DMA_IT_HT);
}

void encoders_spi_it_disable(void) {
	__HAL_SPI_DISABLE_IT(&hspi1, SPI_IT_TXE | SPI_IT_RXNE);
	__HAL_DMA_DISABLE_IT(hspi1.hdmatx, DMA_IT_HT);
	__HAL_DMA_DISABLE_IT(hspi1.hdmarx, DMA_IT_HT);
}

HAL_StatusTypeDef encoders_start_angle_dma(void) {
	static uint16_t cmd_angle = 0x0000U; // Ma735 ic angle read cmd
	return HAL_SPI_TransmitReceive_DMA(&hspi1, (uint8_t*) &cmd_angle, (uint8_t*) &raw_angle, 1U); // Size 1U due to spi in 16bit mode.

}

HAL_StatusTypeDef encoders_stop_angle_dma(void) {
	return HAL_SPI_DMAStop(&hspi1);
}

void encoders_start(uint8_t filter_window) {
	encoders_spi_init();
	ma735_configure_filter_window(&hspi1, filter_window);
	HAL_StatusTypeDef status = encoders_start_angle_dma();
	encoders_spi_it_disable();
	if (status != HAL_OK) {
		Error_Handler();
	}
	// encoders_spi_it_disable(); todo verify spi and dma isr
}
