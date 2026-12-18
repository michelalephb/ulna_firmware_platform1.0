#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FLASH_PROGRAM_DOUBLEWORD_BYTES    8U
#define FLASH_PROGRAM_ROW_DOUBLEWORDS     32U
#define FLASH_PROGRAM_ROW_BYTES (FLASH_PROGRAM_DOUBLEWORD_BYTES * FLASH_PROGRAM_ROW_DOUBLEWORDS)

/**
 * @brief Erase flash pages covered by the half-open range [flash_start, flash_end).
 *
 * flash_end points one byte past the last byte in the range. Both
 * addresses must be page-aligned and the range must be contained in one bank.
 * Invalid input and HAL errors are reported through Error_Handler.
 */
void bsp_flash_erase_range(const void *flash_start, const void *flash_end);

/**
 * @brief Erase size bytes starting at flash_start.
 */
static inline void bsp_flash_erase_size(const void *flash_start, size_t size) {
	const uintptr_t flash_end_address = (uintptr_t) flash_start + size;
	bsp_flash_erase_range(flash_start, (const void*) flash_end_address);
}

/**
 * @brief Program the data range [data_start, data_end) to flash.
 *
 * data_end points one byte past the last byte in the source range. Its length
 * must be a non-zero multiple of 8 bytes. flash_start must be 8-byte aligned,
 * and the destination range must fit in flash. Invalid input and HAL errors
 * are reported through Error_Handler.
 */
void bsp_flash_program_range(const void *data_start, const void *data_end, const void *flash_start);

/**
 * @brief Program size bytes from data_start to flash_start.
 */
static inline void bsp_flash_program_size(const void *data_start, size_t size, const void *flash_start) {
	const uintptr_t data_end_address = (uintptr_t) data_start + size;
	bsp_flash_program_range(data_start, (const void*) data_end_address, flash_start);
}

/**
 * @brief Check whether every byte in [flash_start, flash_end) is erased.
 *
 * flash_end points one byte past the last byte in the range. Invalid
 * ranges are reported through Error_Handler and return false if the handler
 * returns.
 */
bool bsp_flash_blank_check_range(const void *flash_start, const void *flash_end);

/**
 * @brief Check whether size bytes starting at flash_start are erased.
 */
static inline bool bsp_flash_blank_check_size(const void *flash_start, size_t size) {
	const uintptr_t flash_end_address = (uintptr_t) flash_start + size;
	return bsp_flash_blank_check_range(flash_start, (const void*) flash_end_address);
}
/**
 * @brief Aligment should be FLASH_PROGRAM_DOUBLEWORD_BYTES or FLASH_PROGRAM_ROW_BYTES
 */
bool bsp_flash_range_is_valid(uintptr_t flash_range_start, uintptr_t flash_range_end, size_t alignment);

#endif
