#include "bsp_flash.h"

#include <string.h>

#include "main.h"

#if !defined(STM32G474xx)
#error "Flash code developed only for STM32G474xx"
#endif

/*
 ONLY FOR STM32G474
 Page size: 2K or 4k
 Mem layout:
 Single page: continuous 128K/256K/512K flash
 Dual page:
 Half of flash starts at FLASH_BASE, second half ALWAYS at FLASH_BANK2_OFFSET_BYTES
 128K/256K devices HAS memory gap between banks
 */

#define FLASH_BANK1_BASE                  (FLASH_BASE)
#define FLASH_BANK2_OFFSET_BYTES          0x40000U
#define FLASH_BANK2_BASE                  (FLASH_BASE + FLASH_BANK2_OFFSET_BYTES)
#define FLASH_PAGE_SIZE_DUAL_BANK_BYTES   2048U
#define FLASH_PAGE_SIZE_SINGLE_BANK_BYTES 4096U

static size_t bsp_flash_clear_erros() {
	pFlash.ErrorCode = 0;
	size_t errors = (FLASH->SR & FLASH_FLAG_SR_ERRORS);
	/* Clear error programming flags */
	__HAL_FLASH_CLEAR_FLAG(errors | FLASH_FLAG_ALL_ERRORS);
	return errors;
}

bool bsp_flash_is_dual_bank(void) {
	return (FLASH->OPTR & FLASH_OPTR_DBANK) != 0U;
}

static uintptr_t bsp_flash_get_bank_size(void) {
	return bsp_flash_is_dual_bank() ? FLASH_SIZE / 2U : FLASH_SIZE;
}

static uint32_t bsp_flash_get_page_size(void) {
	return bsp_flash_is_dual_bank() ? FLASH_PAGE_SIZE_DUAL_BANK_BYTES : FLASH_PAGE_SIZE_SINGLE_BANK_BYTES;
}

// Empty range is valid
bool bsp_flash_range_is_valid(uintptr_t flash_range_start, uintptr_t flash_range_end, size_t alignment) {
	const uintptr_t flash_base = (uintptr_t) FLASH_BANK1_BASE;
	const uintptr_t bank2_base = (uintptr_t) FLASH_BANK2_BASE;
	const uintptr_t bank_size = bsp_flash_get_bank_size();
	const uintptr_t bank1_end = flash_base + bank_size;
	const uintptr_t bank2_end = bank2_base + bank_size;

	if (alignment == 0U || flash_range_start >= flash_range_end || (flash_range_start % alignment) != 0U
			|| ((flash_range_end - flash_range_start) % alignment) != 0U || (flash_range_start % FLASH_PROGRAM_DOUBLEWORD_BYTES) != 0U
			|| ((flash_range_end - flash_range_start) %
			FLASH_PROGRAM_DOUBLEWORD_BYTES) != 0U || flash_range_start < flash_base) {
		return false;
	}
	if (flash_range_start >= flash_base && flash_range_start <= bank1_end) {
		return flash_range_end <= bank1_end;
	}
	if (!bsp_flash_is_dual_bank()) {
		return flash_range_end <= flash_base + FLASH_SIZE;
	}
	if (flash_range_start >= bank2_base && flash_range_start <= bank2_end) {
		return flash_range_end <= bank2_end;
	}
	return false;
}

static bool bsp_flash_validate_range(uintptr_t flash_range_start, uintptr_t flash_range_end, size_t alignment) {
	if (!bsp_flash_range_is_valid(flash_range_start, flash_range_end, alignment)) {
		Error_Handler();
		return false;
	}
	return true;
}

// Empty range is valid
static bool bsp_flash_data_validate_range(uintptr_t data_start, uintptr_t data_end) {
	// Data aligned to size_t is required only for fast programming. No need to enforce it.
	const bool ret = data_start != 0U && data_start <= data_end && ((data_end - data_start) % FLASH_PROGRAM_DOUBLEWORD_BYTES) == 0U;

	if (!ret) {
		Error_Handler();
	}
	return ret;
}

static bool bsp_flash_unlock(void) {
	if (HAL_FLASH_Unlock() != HAL_OK) {
		Error_Handler();
		return false;
	}
	return true;
}

static void bsp_flash_lock(void) {
	if (HAL_FLASH_Lock() != HAL_OK) {
		Error_Handler();
	}
}

static uint32_t bsp_flash_get_bank(uintptr_t flash_address) {
	bool bank2 = bsp_flash_is_dual_bank() && flash_address >= (uintptr_t) FLASH_BANK2_BASE;
	return bank2 ? FLASH_BANK_2 : FLASH_BANK_1;
}

static uint32_t bsp_flash_get_page(uintptr_t flash_address, uint32_t bank) {
	const uintptr_t bank_base = (bank == FLASH_BANK_2) ? (uintptr_t) FLASH_BANK2_BASE : (uintptr_t) FLASH_BANK1_BASE;

	return (uint32_t) ((flash_address - bank_base) / bsp_flash_get_page_size());
}

static inline HAL_StatusTypeDef bsp_flash_program_doubleword(uintptr_t flash_address, uintptr_t data_address) {
	uint64_t data;
	memcpy(&data, (const void*) data_address, sizeof(data));
	return HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, (uint32_t) flash_address, data);
}

void bsp_flash_erase_range(const void *flash_start, const void *flash_end) {
	const uintptr_t flash_range_start = (uintptr_t) flash_start;
	const uintptr_t flash_range_end = (uintptr_t) flash_end;
	const uint32_t page_size = bsp_flash_get_page_size();
	const size_t range_size = flash_range_end - flash_range_start;

	if (!bsp_flash_validate_range(flash_range_start, flash_range_end, page_size)) {
		return;
	}
	bsp_flash_clear_erros();
	if (!bsp_flash_unlock()) {
		return;
	}

	FLASH_EraseInitTypeDef erase_config = { 0 };
	uint32_t page_error = 0xFFFFFFFFU;
	erase_config.TypeErase = FLASH_TYPEERASE_PAGES;
	erase_config.Banks = bsp_flash_get_bank(flash_range_start);
	erase_config.Page = bsp_flash_get_page(flash_range_start, erase_config.Banks);
	erase_config.NbPages = (uint32_t) (range_size / page_size);
	HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase_config, &page_error);
	bsp_flash_lock();
	if (status != HAL_OK) {
		/* Error occurred while erasing flash memory. */
		Error_Handler();
	}
}

void bsp_flash_program_range(const void *data_start, const void *data_end, const void *flash_start) {
	uintptr_t flash_address = (uintptr_t) flash_start;
	uintptr_t data_address = (uintptr_t) data_start;
	const uintptr_t data_range_end = (uintptr_t) data_end;
	const size_t range_size = data_range_end - data_address;
	const uintptr_t flash_range_end = flash_address + range_size;

	if (!bsp_flash_data_validate_range(data_address, data_range_end)) {
		return;
	}

	if (!bsp_flash_validate_range(flash_address, flash_range_end,
	FLASH_PROGRAM_DOUBLEWORD_BYTES)) {
		return;
	}
	bsp_flash_clear_erros();

	if (!bsp_flash_unlock()) {
		return;
	}

	size_t remaining_bytes = range_size;
	bool status = true;
	while (remaining_bytes > 0U && status) {
		// Performance:  25ms per page erase, 25ms per page programming (2kb, doubleword mode)
		/* Enter critical section: Disable interrupts */
		uint32_t primask_bit = __get_PRIMASK();
		__disable_irq();
		status = bsp_flash_program_doubleword(flash_address, data_address) == HAL_OK;
		flash_address += FLASH_PROGRAM_DOUBLEWORD_BYTES;
		data_address += FLASH_PROGRAM_DOUBLEWORD_BYTES;
		remaining_bytes -= FLASH_PROGRAM_DOUBLEWORD_BYTES;
		/* Exit critical section: restore previous priority mask */
		__set_PRIMASK(primask_bit);
	}

//		FAST_PROGRAM seems to works only after bank mass erase

//	while (remaining_bytes > 0U && status) {
//		size_t remaining_rows = remaining_bytes / FLASH_PROGRAM_ROW_BYTES;
//		bool is_row_aligned = (flash_address % FLASH_PROGRAM_ROW_BYTES) == 0U;
//
//		if (is_row_aligned && remaining_rows > 0U && (data_address % sizeof(uint32_t)) == 0U) {
//			const uint32_t program_type = (remaining_rows > 1U) ? FLASH_TYPEPROGRAM_FAST : FLASH_TYPEPROGRAM_FAST_AND_LAST;
//
//			/* Fast program one 32-double-word row from the data buffer. */
//			status = HAL_FLASH_Program(program_type, (uint32_t) flash_address, (uint64_t) data_address) == HAL_OK;
//			flash_address += FLASH_PROGRAM_ROW_BYTES;
//			data_address += FLASH_PROGRAM_ROW_BYTES;
//			remaining_bytes -= FLASH_PROGRAM_ROW_BYTES;
//		} else {
//			/* Program one double-word when a fast-program row is unavailable. */
//			status = bsp_flash_program_doubleword(flash_address, data_address) == HAL_OK;
//			flash_address += FLASH_PROGRAM_DOUBLEWORD_BYTES;
//			data_address += FLASH_PROGRAM_DOUBLEWORD_BYTES;
//			remaining_bytes -= FLASH_PROGRAM_DOUBLEWORD_BYTES;
//		}
//	}
	bsp_flash_lock();
	if (!status) {
		CLEAR_BIT(FLASH->CR, FLASH_CR_FSTPG);
		/* Error occurred while programming flash memory. */
		Error_Handler();
		return;
	}
}

bool bsp_flash_blank_check_range(const void *flash_start, const void *flash_end) {
	const uintptr_t flash_range_start = (uintptr_t) flash_start;
	const uintptr_t flash_range_end = (uintptr_t) flash_end;
	const size_t range_size = flash_range_end - flash_range_start;

	if (!bsp_flash_range_is_valid(flash_range_start, flash_range_end,
	FLASH_PROGRAM_DOUBLEWORD_BYTES)) {
		return false;
	}

	const uint8_t *flash_data = (const uint8_t*) flash_range_start;
	for (size_t offset = 0U; offset < range_size; ++offset) {
		if (flash_data[offset] != 0xFFU) {
			return false;
		}
	}

	return true;
}
