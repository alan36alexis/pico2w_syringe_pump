#pragma once
#include <stdint.h>
#include "hardware/pio.h"
extern const pio_program_t pulse_counter_program;
void pulse_counter_program_init(PIO pio, uint sm, uint offset, uint pin);
int32_t pulse_counter_get_count(PIO pio, uint sm);
