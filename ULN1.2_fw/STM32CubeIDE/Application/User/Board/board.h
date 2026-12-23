#ifndef BOARD
#define BOARD

#include <stdbool.h>
#include <stdint.h>

#define ENC_FILTER_LUT 187
#define ENC_FILTER_RUN 119

// Direct GPIO register access for accurate code profililing
#define TP3_PF1_SET() {TP3_PF1_GPIO_Port->BSRR = TP3_PF1_Pin;}
#define TP3_PF1_RESET() {TP3_PF1_GPIO_Port->BRR = TP3_PF1_Pin;}
#define TP4_PC15_SET() {TP4_PC15_GPIO_Port->BSRR = TP4_PC15_Pin;}
#define TP4_PC15_RESET() {TP4_PC15_GPIO_Port->BRR = TP4_PC15_Pin;}

#define MAIN_CLK_MHZ       (160)

#define ADC_REF_V          (3.33f)
#define ADC_MAX_COUNT       (4096U)
#define ADC_REF_MIDPOINT    (ADC_REF_V / 2.0f)
#define ADC_REF_MIDPOINT_RAW    (ADC_MAX_COUNT / 2)

#define VOLTAGE_DIVIDER_SCALE(r_high_ohm, r_low_ohm) \
	(((r_high_ohm) + (r_low_ohm)) / (r_low_ohm))
#define INA_SCALE(opamp_gain, shunt_resistance_ohm) \
	(1.0f / ((opamp_gain) * (shunt_resistance_ohm)))

#define BOARD_BUS_DIV_R_HIGH_OHM (200000.0f)
#define BOARD_BUS_DIV_R_LOW_OHM  (10000.0f)

#define BOARD_BUS_CURRENT_OPAMP_GAIN         (100.0f)
#define BOARD_PHASE_CURRENT_OPAMP_GAIN       (20.0f)
#define BOARD_CURRENT_SHUNT_RESISTANCE_OHM   (0.001f)

typedef struct {
	/* Keep fields in ADC/rank order for DMA; member order may change in future board revisions. */
	uint16_t u_ia; /* adc1_ch1 */
	uint16_t u_temp; /* adc1_ch3 */
	uint16_t v_temp; /* adc1_ch4 */
	uint16_t mcu_temp; /* adc1_ch16 */
	uint16_t v_ia; /* adc2_ch2 */
	uint16_t motor_temp; /* adc2_ch12 */
	uint16_t w_temp; /* adc2_ch17 */
	uint16_t bus_v; /* adc3_ch1 */
	uint16_t bus_ia; /* adc3_ch12 */
	uint16_t mcu_vbat; /* adc3_ch17 */
	uint16_t mcu_vrefint; /* adc3_ch18 */
} adc_raw_measurements_t;

extern adc_raw_measurements_t adc_raw_measurements;

void board_init(void);
void board_set_status_led(bool active);
void board_enable_foc_isr(bool en);
/******** FDCAN INTERFACE ********/

typedef struct {
	uint32_t addr :29;
	uint32_t extended :1;
	uint32_t remote :1;
	uint32_t dlc;
} CanHeader;

void board_can_init();
bool board_can_send(CanHeader header, uint8_t *data);
uint32_t board_can_get_tx_queue_free_level();

#endif /* BOARD */
