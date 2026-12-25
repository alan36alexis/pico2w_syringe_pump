#pragma once
/* Reemplazo mínimo del Pico SDK para compilar el código de Core 1 en la PC. */
#include <stdbool.h>
typedef unsigned int uint;
typedef struct pio_hw *PIO;
void pio_sm_exec(PIO pio, uint sm, uint instr);
typedef struct { int unused; } pio_program_t;
extern PIO const pio1;
uint pio_add_program(PIO pio, const pio_program_t *program);
int pio_claim_unused_sm(PIO pio, bool required);
