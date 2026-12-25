#ifndef CORE1_MAIN_H
#define CORE1_MAIN_H

#include <stdint.h>

#include "fsm_states.h" /* Core1State_t, Core1Event_t (generados) */

/**
 * @brief Active total-travel calibration in encoder counts (LSW_START to
 * LSW_END).  Defined in core1_main.c.  Updated by a completed calibration
 * routine; restored from Flash by Core 0 at boot (task_init) since Core 1
 * starts before the config is loaded.  Falls back to
 * MAX_TRAVEL_ENCODER_COUNT when no stored calibration is valid.
 */
extern volatile int32_t calibration_max_encoder_count;

/**
 * @brief Entry point function for Core 1 (Baremetal)
 */
void core1_main(void);

/**
 * @brief Returns the last occlusion sensor ADC reading (12-bit, 0-4095)
 * sampled by Core 1. Core 1 is the guardian of the ADC hardware.
 */
uint16_t core1_get_occlusion_adc_raw(void);

/**
 * @brief Returns a human-readable string for a Core1State_t value.
 */
const char *get_state_name(Core1State_t state);

#endif // CORE1_MAIN_H
