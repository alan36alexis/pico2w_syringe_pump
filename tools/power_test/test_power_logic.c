// Test en host de la lógica de energía (no requiere Pico SDK):
//   cd tools/power_test
//   gcc -Wall -Wextra -I../../headers -o test_power test_power_logic.c ../../src/power_logic.c -lm && ./test_power
#include "power_logic.h"
#include "system_config.h"
#include <math.h>
#include <stdio.h>

static int s_fail = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %d: %s\n", __LINE__, #c); s_fail++; } } while (0)

static uint32_t feed(PowerMonitor_t *m, float v, bool chrg, int ms) {
    uint32_t e = 0;
    for (int t = 0; t < ms; t += 500) e |= power_monitor_sample(m, v, chrg, 500);
    return e;
}

static void test_conversion(void) {
    CHECK(fabsf(power_raw_to_volts(2707) - 24.0f) < 0.02f); // 2,18 V en el ADC
    CHECK(fabsf(power_raw_to_volts(1354) - 12.0f) < 0.02f); // 1,09 V
    CHECK(power_battery_pct(11.0f) == 0.0f);
    CHECK(fabsf(power_battery_pct(12.56f) - 10.0f) < 0.1f);
    CHECK(fabsf(power_battery_pct(14.8f) - 50.0f) < 0.1f);
    CHECK(power_battery_pct(17.0f) == 100.0f);
    CHECK(!power_voltage_ok_to_boot(12.0f) && power_voltage_ok_to_boot(12.1f));
    CHECK(!power_voltage_ok_to_boot(0.0f) && power_voltage_ok_to_boot(24.0f));
}

static void test_modes(void) {
    PowerMonitor_t m;
    power_monitor_init(&m, false);
    CHECK(feed(&m, 24.0f, false, 500) == POWER_EVT_MODE_CHANGED);
    CHECK(m.mode == POWER_MODE_LINE);
    CHECK(feed(&m, 19.8f, false, 500) == 0 && m.mode == POWER_MODE_LINE);
    CHECK(feed(&m, 16.8f, false, 500) == POWER_EVT_MODE_CHANGED);
    CHECK(m.mode == POWER_MODE_BATT);
    CHECK(feed(&m, 19.8f, false, 500) == 0 && m.mode == POWER_MODE_BATT);

    // Bus de baterías: 16 V cargando es LINE; sin cargar, BATT
    power_monitor_init(&m, true);
    feed(&m, 16.0f, true, 500);
    CHECK(m.mode == POWER_MODE_LINE);
    feed(&m, 16.0f, false, 500);
    CHECK(m.mode == POWER_MODE_BATT);
}

static void test_low_battery(void) {
    PowerMonitor_t m;
    power_monitor_init(&m, false);
    CHECK(feed(&m, 14.0f, false, 10000) == POWER_EVT_MODE_CHANGED);
    // Caída breve por consumo del motor: no actúa
    CHECK(feed(&m, 11.5f, false, 2500) == 0);
    CHECK(feed(&m, 14.0f, false, 500) == 0);
    CHECK(feed(&m, 11.5f, false, 2500) == 0);
    CHECK(feed(&m, 14.0f, false, 500) == 0);
    // 10 % sostenido: un único aviso y sin apagado
    CHECK(feed(&m, 12.5f, false, 3000) == POWER_EVT_WARN);
    CHECK(feed(&m, 12.4f, false, 60000) == 0);
    // Justo en 12 V todavía no apaga; por debajo, sí y una sola vez
    CHECK(feed(&m, 12.0f, false, 10000) == 0);
    CHECK(feed(&m, 11.9f, false, 2500) == 0);
    CHECK(feed(&m, 11.9f, false, 500) == POWER_EVT_CUTOFF);
    CHECK(feed(&m, 11.9f, false, 10000) == 0);

    // Vuelve la AC antes del mínimo: se cancela el aviso
    power_monitor_init(&m, false);
    feed(&m, 12.4f, false, 5000);
    CHECK(m.warn_active);
    CHECK(feed(&m, 24.0f, false, 500) == (POWER_EVT_MODE_CHANGED | POWER_EVT_WARN_CLEARED));

    // VIN_SENS desconectado (banco por USB): nunca apaga
    power_monitor_init(&m, false);
    CHECK(feed(&m, 0.1f, false, 60000) == 0 && m.mode == POWER_MODE_UNKNOWN);
}

static bool hold(PowerButton_t *b, bool pressed, int ms) {
    bool fired = false;
    for (int t = 0; t < ms; t += 50) fired |= power_button_update(b, pressed, 50, POWER_OFF_HOLD_MS);
    return fired;
}

static void test_button(void) {
    PowerButton_t b = {0};
    CHECK(!hold(&b, true, 20000)); // La pulsación de encendido no apaga
    hold(&b, false, 50);
    CHECK(!hold(&b, true, POWER_OFF_HOLD_MS - 50));
    hold(&b, false, 50); // Soltar reinicia la cuenta
    CHECK(!hold(&b, true, POWER_OFF_HOLD_MS - 50));
    CHECK(hold(&b, true, 50));
    CHECK(!hold(&b, true, 20000)); // Una sola solicitud por pulsación
}

int main(void) {
    test_conversion();
    test_modes();
    test_low_battery();
    test_button();
    if (s_fail) printf("RESULT: %d FAIL\n", s_fail);
    else printf("RESULT: ALL PASS\n");
    return s_fail != 0;
}
