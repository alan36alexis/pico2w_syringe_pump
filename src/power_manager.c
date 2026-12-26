#include "power_manager.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "cmd_gate.h"
#include "config_manager.h"
#include "core1_main.h"
#include "crosscore_cmd.h"
#include "i2c_bus.h"
#include "io_expander.h"
#include "mock_pcal9555.h"
#include "pcal9555.h"
#include "power_logic.h"
#include "serial_consumer.h"
#include "system_config.h"
#include "system_queues.h"
#include "tmc2209.h"

// Durante el arranque se ejecuta antes que todo: el monoestable solo mantiene
// la alimentación durante 'Ton'. Después baja a una prioridad normal.
#define POWER_BOOT_PRIORITY  5
#define POWER_RUN_PRIORITY   3
#define POWER_STACK_WORDS    1024
#define POWER_PCAL_RETRIES   3
#define POWER_IDLE_STABLE_MS 300 // Motor detenido de forma continua antes de guardar
#define POWER_VIN_STALE_MS   2000

extern TMC2209_t *global_motor;

static QueueHandle_t  s_vin_q = NULL; // Longitud 1: última muestra cruda
static PowerMonitor_t s_monitor;
static PowerButton_t  s_button;
static TickType_t     s_last_vin_tick;

// Avance de la infusión, para el registro de apagado (escribe el broker)
static int32_t s_encoder_count;
static float   s_position_mm;
static float   s_progress_pct;

void power_manager_on_event(const SystemEvent_t *ev) {
    switch (ev->id) {
    case EV_HW_CORE1_STATUS:
        if (s_vin_q != NULL)
            xQueueOverwrite(s_vin_q, &ev->payload.core1_hw.vin_sens_raw);
        break;
    case EV_MOT_ENCODER:
        taskENTER_CRITICAL();
        s_encoder_count = ev->payload.motion.encoder_count;
        s_position_mm   = ev->payload.motion.position_mm;
        taskEXIT_CRITICAL();
        break;
    case EV_MOT_PROGRESS: {
        // Solo el de la dosis: un homing posterior no debe reemplazarlo
        Core1State_t st = cmd_gate_get_fsm_state();
        if (st != ST_DISPENSING && st != ST_DISPENSE_COMPLETED && st != ST_KVO) break;
        taskENTER_CRITICAL();
        s_progress_pct = ev->payload.motion.progress_pct;
        taskEXIT_CRITICAL();
        break;
    }
    default:
        break;
    }
}

static uint32_t ticks_to_ms(TickType_t ticks) {
    return (uint32_t)ticks * portTICK_PERIOD_MS;
}

static void beep(int count, uint32_t on_ms) {
    for (int i = 0; i < count; i++) {
        io_expander_set_output(EXP_PIN_BUZZER_CNTL, true);
        vTaskDelay(pdMS_TO_TICKS(on_ms));
        io_expander_set_output(EXP_PIN_BUZZER_CNTL, false);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// Tratamiento activo: el pulsador no puede apagar el equipo.
// Agregar ST_PAUSED (con sesión abierta) cuando exista en la FSM.
static bool state_is_infusion(Core1State_t st) {
    return st == ST_DISPENSING || st == ST_OCCLUSION_STOPPING ||
           st == ST_OCCLUSION_RELEASE || st == ST_OCCLUSION_PAUSED || st == ST_KVO;
}

static void emit_battery_alarm(uint8_t severity) {
    CORE0_EMIT(EV_ALARM_BATTERY_LOW, alarm,
               ((DtoAlarm_t){.alarm_id  = EV_ALARM_BATTERY_LOW,
                             .severity  = severity,
                             .fsm_state = (uint16_t)cmd_gate_get_fsm_state(),
                             .param_f   = s_monitor.vbus_v}));
}

// ---------------------------------------------------------------------------
// Encendido
// ---------------------------------------------------------------------------

static bool expander_boot_init(bool *latched) {
    uint16_t outputs = 0, dir = 0xFFFF;
    const uint16_t off_cntl = 1u << EXP_PIN_OFF_CNTL;

    if (!i2c_bus_init()) return false;

    for (int i = 0; i < POWER_PCAL_RETRIES; i++) {
        if (!pcal9555_read_output_state(&outputs, &dir)) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        // El PCAL9555 conserva sus registros si solo se reinició el micro. Con
        // OFF_CNTL como salida en 1 el equipo ya estaba enclavado: escribir 0
        // cortaría la alimentación en marcha. (Tras un encendido real, P1_0
        // es entrada.)
        *latched = !(dir & off_cntl) && (outputs & off_cntl);

        pcal9555_config_t cfg = {
            .i2c_addr        = PCAL9555_I2C_ADDR_DEFAULT,
            .dir_mask        = PCAL9555_DIR_MASK_DEFAULT,
            .pull_en_mask    = PCAL9555_PULL_EN_DEFAULT,
            .pull_sel_mask   = PCAL9555_PULL_SEL_DEFAULT,
            .initial_outputs = PCAL9555_OUTPUTS_DEFAULT | (*latched ? off_cntl : 0u)};
        if (io_expander_init(&cfg)) return true;
    }
    return false;
}

static bool boot_switch_pressed(void) {
    int stable = 0;
    for (int t = 0; t < POWER_BOOT_SW_TIMEOUT_MS; t += 10) {
        bool level = true;
        bool ok = pcal9555_read_pin(EXP_PIN_SW_DETECT_N, &level);
        stable = (ok && !level) ? stable + 1 : 0;
        if (stable >= 3) return true;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}

static void boot_latch(void) {
    if (!boot_switch_pressed()) {
        serial_log("!PWR", "latch=NO why=sw_released");
        return;
    }

    uint16_t raw = 0;
    bool have_vin = xQueuePeek(s_vin_q, &raw, pdMS_TO_TICKS(POWER_BOOT_VIN_TIMEOUT_MS)) == pdTRUE;
    float volts = power_raw_to_volts(raw);
    if (!have_vin || !power_voltage_ok_to_boot(volts)) {
        serial_log("!PWR", "latch=NO why=%s vbus=%.2f",
                   have_vin ? "low_volt" : "no_sample", volts);
        return;
    }

    bool ok = false;
    for (int i = 0; i < POWER_PCAL_RETRIES && !ok; i++)
        ok = io_expander_set_output(EXP_PIN_OFF_CNTL, true);
    serial_log(ok ? "SYS" : "!PWR", "latch=%s vbus=%.2f t=%u",
               ok ? "OK" : "I2C_FAIL", volts,
               (unsigned)ticks_to_ms(xTaskGetTickCount()));
}

// ---------------------------------------------------------------------------
// Apagado
// ---------------------------------------------------------------------------

// Detiene el motor y confirma que quede quieto. STOP se repite porque pueden
// quedar comandos previos en la cola que Core 1 ejecuta después.
static bool stop_and_wait_idle(void) {
    uint32_t idle_ms = 0;
    cmd_gate_execute(PUMP_ACTION_STOP, 0.0f, 0.0f);
    for (uint32_t t = 0; t < POWER_STOP_TIMEOUT_MS; t += 50) {
        vTaskDelay(pdMS_TO_TICKS(50));
        bool idle = cmd_gate_get_fsm_state() == ST_UNHOMED &&
                    global_motor != NULL && !tmc2209_is_moving(global_motor);
        if (idle) {
            idle_ms += 50;
            if (idle_ms >= POWER_IDLE_STABLE_MS) return true;
        } else {
            idle_ms = 0;
            cmd_gate_execute(PUMP_ACTION_STOP, 0.0f, 0.0f);
        }
    }
    return false;
}

static void save_shutdown_record(PowerOffReason_t reason, Core1State_t st) {
    const PumpContext_t *pump = cmd_gate_get_context();
    ShutdownRecord_t rec = {
        .reason            = (uint8_t)reason,
        .fsm_state         = (uint8_t)st,
        .vbus_v            = s_monitor.vbus_v,
        .uptime_s          = ticks_to_ms(xTaskGetTickCount()) / 1000u,
        .infused_volume_ml = pump->infused_volume_ml,
        .target_volume_ml  = pump->target_volume_ml,
        .rate_ml_h         = pump->current_rate_ml_h,
    };
    taskENTER_CRITICAL();
    rec.encoder_count = s_encoder_count;
    rec.position_mm   = s_position_mm;
    rec.progress_pct  = s_progress_pct;
    taskEXIT_CRITICAL();
    if (!config_manager_save_shutdown(&rec))
        serial_log("!PWR", "off_rec=NOT_SAVED");
}

static void power_off(PowerOffReason_t reason) {
    Core1State_t st = cmd_gate_get_fsm_state();

    if (reason == POWER_OFF_BATTERY) {
        emit_battery_alarm(3);
        io_expander_set_output(EXP_PIN_LED_ALARM, true);
    }
    CORE0_EMIT(EV_PWR_SHUTDOWN, param, (uint32_t)reason);

    // Desde acá solo STOP llega a Core 1
    crosscore_cmd_set_lockout(true);
    bool stopped = stop_and_wait_idle();

    // La escritura pausa a Core 1: requiere motor quieto y que Core 1 responda
    bool core1_alive = ticks_to_ms(xTaskGetTickCount() - s_last_vin_tick) < POWER_VIN_STALE_MS;
    uint16_t raw;
    if (xQueuePeek(s_vin_q, &raw, 0) == pdTRUE) core1_alive = true;
    if (stopped && core1_alive)
        save_shutdown_record(reason, st);
    else
        serial_log("!PWR", "off_rec=SKIPPED stop=%d core1=%d", stopped, core1_alive);

    beep(1, 500);
    vTaskDelay(pdMS_TO_TICKS(POWER_NOTIFY_DELAY_MS));

    for (;;) {
        // Si el equipo sigue vivo (USB, falla de I2C o pulsador presionado), insistir
        bool ok = io_expander_set_output(EXP_PIN_OFF_CNTL, false);
        serial_log("!PWR", "off_cntl=0 i2c=%s", ok ? "OK" : "FAIL");
        vTaskDelay(pdMS_TO_TICKS(ok ? 5000 : 100));
    }
}

// ---------------------------------------------------------------------------
// Monitoreo
// ---------------------------------------------------------------------------

static void process_vin(uint16_t raw) {
    TickType_t now = xTaskGetTickCount();
    uint32_t dt_ms = ticks_to_ms(now - s_last_vin_tick);
    s_last_vin_tick = now;

    bool installed = !io_expander_get_input_pin(EXP_PIN_BATT_INSTALL);
    bool charging  = installed && !io_expander_get_input_pin(EXP_PIN_CHRG_STATUS);
    PowerMode_t prev = s_monitor.mode;
    uint32_t evt = power_monitor_sample(&s_monitor, power_raw_to_volts(raw), charging, dt_ms);
    bool line = s_monitor.mode == POWER_MODE_LINE;
    bool pct_known = s_monitor.mode == POWER_MODE_BATT || (line && s_monitor.on_battery_bus);

    CORE0_EMIT(EV_PWR_BATTERY_UPD, power,
               ((DtoPower_t){
                   .battery_voltage_v = s_monitor.vbus_v,
                   .battery_pct = pct_known ? (uint8_t)(power_battery_pct(s_monitor.vbus_v) + 0.5f)
                                            : POWER_PCT_UNKNOWN,
                   .flags = (line ? POWER_FLAG_MAINS : 0u) |
                            (line && charging ? POWER_FLAG_CHARGING : 0u) |
                            (s_monitor.mode == POWER_MODE_BATT ? POWER_FLAG_ON_BATTERY : 0u)}));

    if (evt & POWER_EVT_MODE_CHANGED) {
        if (s_monitor.mode == POWER_MODE_UNKNOWN) {
            serial_log("!PWR", "vin=INVALID vbus=%.2f", s_monitor.vbus_v);
        } else {
            CORE0_EMIT(EV_PWR_MAINS_DETECT, param, (uint32_t)(line ? 1 : 0));
            // En el bus de baterías, fin de carga y corte de AC son indistinguibles
            if (prev == POWER_MODE_LINE && s_monitor.mode == POWER_MODE_BATT &&
                !s_monitor.on_battery_bus) {
                CORE0_EMIT(EV_ALARM_MAINS_LOST, alarm,
                           ((DtoAlarm_t){.alarm_id  = EV_ALARM_MAINS_LOST,
                                         .severity  = 1,
                                         .fsm_state = (uint16_t)cmd_gate_get_fsm_state(),
                                         .param_f   = s_monitor.vbus_v}));
            }
        }
    }
    if (evt & POWER_EVT_CUTOFF) power_off(POWER_OFF_BATTERY); // No retorna
    if (evt & POWER_EVT_WARN) emit_battery_alarm(2);
    if (evt & (POWER_EVT_WARN | POWER_EVT_WARN_CLEARED))
        io_expander_set_output(EXP_PIN_LED_ALARM, s_monitor.warn_active);
}

static void warn_off_blocked(void) {
    CORE0_EMIT(EV_PWR_OFF_BLOCKED, param, (uint32_t)cmd_gate_get_fsm_state());
    io_expander_set_output(EXP_PIN_LED_ALARM, true);
    beep(3, 100);
    io_expander_set_output(EXP_PIN_LED_ALARM, s_monitor.warn_active);
}

static void task_power(void *arg) {
    (void)arg;
    bool latched = false;

    if (!expander_boot_init(&latched)) {
        serial_log("!SYS", "exp=NOT_FOUND addr=0x%02X", PCAL9555_I2C_ADDR_DEFAULT);
#if ENABLE_MOCK_PCAL9555
        mock_pcal9555_start_task(1);
#endif
        // Sin expansor no hay OFF_CNTL, pulsador ni buzzer: placa de desarrollo
        vTaskDelete(NULL);
        return;
    }
    serial_log("SYS", "exp=OK addr=0x%02X", PCAL9555_I2C_ADDR_DEFAULT);

    if (latched)
        serial_log("SYS", "latch=KEPT why=mcu_restart");
    else
        boot_latch();

    vTaskPrioritySet(NULL, POWER_RUN_PRIORITY);
    io_expander_start_task(1);

    power_monitor_init(&s_monitor, VIN_SENS_ON_BATTERY_BUS != 0);
    TickType_t last = xTaskGetTickCount();
    TickType_t last_beep = last;
    s_last_vin_tick = last;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(POWER_TASK_PERIOD_MS));
        TickType_t now = xTaskGetTickCount();
        uint32_t dt_ms = ticks_to_ms(now - last);
        last = now;

        uint16_t raw;
        bool warned = s_monitor.warn_active;
        if (xQueueReceive(s_vin_q, &raw, 0) == pdTRUE) process_vin(raw);

        if (s_monitor.warn_active &&
            (!warned || ticks_to_ms(now - last_beep) >= POWER_WARN_REPEAT_MS)) {
            last_beep = now;
            beep(2, 100);
        }

        // Con el expansor caído, la última lectura no es confiable
        bool pressed = io_expander_is_online() &&
                       !io_expander_get_input_pin(EXP_PIN_SW_DETECT_N);
        if (power_button_update(&s_button, pressed, dt_ms, POWER_OFF_HOLD_MS)) {
            if (state_is_infusion(cmd_gate_get_fsm_state()))
                warn_off_blocked();
            else
                power_off(POWER_OFF_USER); // No retorna
        }
    }
}

void power_manager_start(void) {
    s_vin_q = xQueueCreate(1, sizeof(uint16_t));
    configASSERT(s_vin_q != NULL);
    xTaskCreate(task_power, "Power", POWER_STACK_WORDS, NULL, POWER_BOOT_PRIORITY, NULL);
}
