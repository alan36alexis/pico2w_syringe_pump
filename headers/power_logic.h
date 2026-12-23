/**
 * @file power_logic.h
 * @brief Lógica pura de gestión de energía (sin SDK ni FreeRTOS).
 *
 * Se compila también en host: ver tools/power_test.
 */
#ifndef POWER_LOGIC_H
#define POWER_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    POWER_MODE_UNKNOWN = 0, // Sin muestra válida de VIN_SENS
    POWER_MODE_LINE,        // AC activa
    POWER_MODE_BATT         // Alimentado por batería
} PowerMode_t;

// Resultado de procesar una muestra (bitmask)
#define POWER_EVT_MODE_CHANGED (1u << 0)
#define POWER_EVT_WARN         (1u << 1) // Se alcanzó el 10%: avisar
#define POWER_EVT_WARN_CLEARED (1u << 2)
#define POWER_EVT_CUTOFF       (1u << 3) // Batería mínima: apagar

typedef struct {
    bool        on_battery_bus; // true: VIN_SENS mide el bus de baterías
    PowerMode_t mode;
    float       vbus_v;
    bool        warn_active;
    bool        cutoff_sent;
    uint32_t    warn_ms;   // Tiempo acumulado por debajo del umbral de aviso
    uint32_t    cutoff_ms; // Tiempo acumulado por debajo del mínimo
} PowerMonitor_t;

typedef struct {
    bool     armed;   // Se habilita al soltar la pulsación de encendido
    uint32_t held_ms;
} PowerButton_t;

/** Convierte la cuenta del ADC (12 bits) a tensión real antes del divisor. */
float power_raw_to_volts(uint16_t raw);

/** Carga estimada de la batería 4S (0..100 %) según la curva OCV. */
float power_battery_pct(float volts);

/** true si la tensión alcanza para encender (batería > mínimo o AC). */
bool power_voltage_ok_to_boot(float volts);

void power_monitor_init(PowerMonitor_t *m, bool on_battery_bus);

/**
 * Procesa una muestra de tensión.
 * @param charging CHRG_STATUS activo; solo decide el modo en el bus de baterías.
 * @param dt_ms    Tiempo desde la muestra anterior.
 * @return Bitmask POWER_EVT_*.
 */
uint32_t power_monitor_sample(PowerMonitor_t *m, float volts, bool charging,
                              uint32_t dt_ms);

/** @return true una sola vez por pulsación, al cumplirse hold_ms. */
bool power_button_update(PowerButton_t *b, bool pressed, uint32_t dt_ms,
                         uint32_t hold_ms);

#endif // POWER_LOGIC_H
