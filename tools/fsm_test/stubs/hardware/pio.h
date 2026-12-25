#pragma once
/* Reemplazo mínimo del Pico SDK para compilar fsm_table.c en la PC. */
typedef unsigned int uint;
typedef struct pio_hw *PIO;
void pio_sm_exec(PIO pio, uint sm, uint instr);
