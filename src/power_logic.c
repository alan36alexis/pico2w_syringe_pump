#include "power_logic.h"
#include "system_config.h"

float power_raw_to_volts(uint16_t raw) {
    return (float)raw * VIN_SENS_ADC_VREF / VIN_SENS_ADC_MAX * VIN_SENS_DIVIDER_RATIO;
}

float power_battery_pct(float volts) {
    // Curva 4S de TODO_notes.txt: 12,0 V = 0 %, 14,8 V = 50 %, 16,8 V = 100 %
    if (volts <= 12.0f) return 0.0f;
    if (volts >= 16.8f) return 100.0f;
    if (volts < 14.8f) return (volts - 12.0f) * 50.0f / 2.8f;
    return 50.0f + (volts - 14.8f) * 50.0f / 2.0f;
}

bool power_voltage_ok_to_boot(float volts) {
    return volts > POWER_BATT_CUTOFF_V;
}

void power_monitor_init(PowerMonitor_t *m, bool on_battery_bus) {
    *m = (PowerMonitor_t){.on_battery_bus = on_battery_bus,
                          .mode = POWER_MODE_UNKNOWN};
}

static PowerMode_t next_mode(const PowerMonitor_t *m, float volts, bool charging) {
    if (volts < POWER_VBUS_PLAUSIBLE_MIN_V) return POWER_MODE_UNKNOWN;
    // En el bus de baterías no se ven los 24 V: solo se conoce la AC si carga
    if (m->on_battery_bus) return charging ? POWER_MODE_LINE : POWER_MODE_BATT;
    if (volts > POWER_VBUS_LINE_ON_V) return POWER_MODE_LINE;
    if (volts < POWER_VBUS_LINE_OFF_V) return POWER_MODE_BATT;
    // Banda de histéresis: conservar el modo anterior
    return (m->mode == POWER_MODE_UNKNOWN) ? POWER_MODE_BATT : m->mode;
}

uint32_t power_monitor_sample(PowerMonitor_t *m, float volts, bool charging,
                              uint32_t dt_ms) {
    uint32_t evt = 0;
    PowerMode_t mode = next_mode(m, volts, charging);

    m->vbus_v = volts;
    if (mode != m->mode) {
        m->mode = mode;
        evt |= POWER_EVT_MODE_CHANGED;
    }

    if (mode != POWER_MODE_BATT) {
        m->warn_ms = 0;
        m->cutoff_ms = 0;
        // Una lectura inválida no prueba que la batería se haya recuperado
        if (mode == POWER_MODE_LINE) {
            m->cutoff_sent = false;
            if (m->warn_active) {
                m->warn_active = false;
                evt |= POWER_EVT_WARN_CLEARED;
            }
        }
        return evt;
    }

    float pct = power_battery_pct(volts);
    m->warn_ms = (pct <= POWER_BATT_WARN_PCT) ? m->warn_ms + dt_ms : 0;
    m->cutoff_ms = (volts < POWER_BATT_CUTOFF_V) ? m->cutoff_ms + dt_ms : 0;

    if (!m->warn_active && m->warn_ms >= POWER_LOW_PERSIST_MS) {
        m->warn_active = true;
        evt |= POWER_EVT_WARN;
    } else if (m->warn_active && pct >= POWER_BATT_WARN_CLEAR_PCT) {
        m->warn_active = false;
        evt |= POWER_EVT_WARN_CLEARED;
    }

    if (!m->cutoff_sent && m->cutoff_ms >= POWER_LOW_PERSIST_MS) {
        m->cutoff_sent = true;
        evt |= POWER_EVT_CUTOFF;
    }
    return evt;
}

bool power_button_update(PowerButton_t *b, bool pressed, uint32_t dt_ms,
                         uint32_t hold_ms) {
    if (!pressed) {
        b->armed = true;
        b->held_ms = 0;
        return false;
    }
    if (!b->armed) return false;
    b->held_ms += dt_ms;
    if (b->held_ms < hold_ms) return false;
    b->armed = false; // Exigir que se suelte antes de otra solicitud
    return true;
}
