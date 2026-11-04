#ifndef BOARD
#define BOARD

#include <stdbool.h>

#define MAIN_CLK_MHZ (160)

void inv_set_gate_driver_enabled(bool active);
void board_set_status_led(bool active);

#endif /* BOARD */
