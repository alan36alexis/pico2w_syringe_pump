#pragma once
#include <stdint.h>
#include "hardware/pio.h"
extern const pio_program_t quadrature_encoder_program;
void quadrature_encoder_program_init(PIO pio, uint sm, uint pin, int max_step_rate);
int32_t quadrature_encoder_get_count(PIO pio, uint sm);
