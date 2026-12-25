#pragma once
#include <stdint.h>
#include "hardware/pio.h"
void adc_init(void);
void adc_gpio_init(uint gpio);
void adc_select_input(uint input);
uint16_t adc_read(void);
