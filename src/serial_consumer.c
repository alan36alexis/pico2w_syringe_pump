#include "serial_consumer.h"
#include "system_queues.h"
#include "core1_main.h"
#include "system_config.h"
#include "crosscore_logger.h"
#include "pico/time.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#define SERIAL_PRIORITY    1
#define SERIAL_STACK_WORDS (configMINIMAL_STACK_SIZE * 4)

// Única salida de log del firmware: aplica el filtro, arma la línea completa y
// la imprime con un solo printf para que dos tareas no mezclen sus textos.
static void log_vline(uint32_t ts_ms, const char *tag, const char *fmt, va_list args) {
    if (!log_filter_is_enabled(tag)) return;

    char buf[256];
    int n = snprintf(buf, sizeof(buf), "@%4u.%1u %-4s: ",
                     (unsigned)(ts_ms / 1000), (unsigned)((ts_ms % 1000) / 100), tag);
    if (n < 0 || (size_t)n >= sizeof(buf)) return;
    vsnprintf(buf + n, sizeof(buf) - n, fmt, args);
    printf("%s\n", buf);
}

static void log_line(uint32_t ts_ms, const char *tag, const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    log_vline(ts_ms, tag, fmt, args);
    va_end(args);
}

void serial_log(const char *tag, const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    log_vline(to_ms_since_boot(get_absolute_time()), tag, fmt, args);
    va_end(args);
}

// The ONLY place in the firmware where SystemEventID_t values are mapped to
// human-readable strings. All other modules emit typed events — no strings.
static const char *pct_str(float pct, char *buf, size_t len) {
    if (pct < 0.0f) return "NA"; // PROGRESS_UNKNOWN
    snprintf(buf, len, "%.1f", pct);
    return buf;
}

static void print_event(const SystemEvent_t *ev) {
    switch (ev->id) {

    // TMC2209 Driver
    case EV_TMC_DRV_STATUS: {
        static const struct { uint8_t mask; const char *name; } FLAGS[] = {
            { TMC_FLAG_OT_WARN, "OT_WARN" }, { TMC_FLAG_OT_SHUT, "OT_SHUT" },
            { TMC_FLAG_SHORT_A, "SHORT_A" }, { TMC_FLAG_SHORT_B, "SHORT_B" },
            { TMC_FLAG_OPEN_A,  "OPEN_A"  }, { TMC_FLAG_OPEN_B,  "OPEN_B"  },
            { TMC_FLAG_UV_CP,   "UV_CP"   }, { TMC_FLAG_DRV_ERR, "DRV_ERR" },
        };
        uint8_t f = ev->payload.tmc.flags;
        if (f == 0) {
            log_line(ev->timestamp_ms, "TMC", "ok=1");
            break;
        }
        char names[72] = "";
        for (size_t i = 0; i < sizeof(FLAGS) / sizeof(FLAGS[0]); i++) {
            if (!(f & FLAGS[i].mask)) continue;
            if (names[0]) strcat(names, "|");
            strcat(names, FLAGS[i].name);
        }
        log_line(ev->timestamp_ms, "!TMC", "err=0x%02X fl=%s", f, names);
        break;
    }
    case EV_TMC_STALL:
        log_line(ev->timestamp_ms, "!TMC", "stall=%u",
                 ev->payload.tmc.stall_count);
        break;
    case EV_TMC_OVERTEMP:
        log_line(ev->timestamp_ms, "!TMC", "ot=1 fl=0x%02X",
                 ev->payload.tmc.flags);
        break;

    // Throttling state for high-frequency telemetry
    static uint32_t s_last_pressure_ms = 0;
    static uint32_t s_last_encoder_ms  = 0;
    static uint32_t s_last_speed_ms    = 0;
    static uint32_t s_last_progress_ms = 0;

    // Actuators / Sensors
    case EV_ACT_PRESSURE:
#if defined(SERIAL_THROTTLE_PRESSURE_MS) && (SERIAL_THROTTLE_PRESSURE_MS > 0)
        if ((ev->timestamp_ms - s_last_pressure_ms) < SERIAL_THROTTLE_PRESSURE_MS) {
            return;
        }
        s_last_pressure_ms = ev->timestamp_ms;
#endif
        log_line(ev->timestamp_ms, "ADC", "psi=%.1f mmhg=%.0f",
                 ev->payload.force.psi, ev->payload.force.mmhg);
        break;
    case EV_ACT_PRESSURE_OCC:
        log_line(ev->timestamp_ms, "!OCC", "psi=%.1f mmhg=%.0f",
                 ev->payload.force.psi, ev->payload.force.mmhg);
        break;
    case EV_ACT_LSW_END:
        log_line(ev->timestamp_ms, "MTR", "lsw=%s",
                 ev->payload.param ? "END" : "START");
        break;
    case EV_ACT_SYRINGE_DET:
        log_line(ev->timestamp_ms, "SYS", "syr=%u",
                 ev->payload.param ? 1 : 0);
        break;
    case EV_ACT_IO_EXP_INPUT:
        log_line(ev->timestamp_ms, "SYS", "exp=0x%04X",
                 (unsigned int)ev->payload.param);
        break;
    case EV_HW_CORE1_STATUS:
        log_line(ev->timestamp_ms, "HWS",
                 "frc=%.3f bub=%.3f lsw=%u,%u ena=%u dir=%u sg=%u",
                 ev->payload.core1_hw.frc_sens_v, ev->payload.core1_hw.bub_sens_v,
                 ev->payload.core1_hw.lsw_start, ev->payload.core1_hw.lsw_end,
                 ev->payload.core1_hw.motor_ena, ev->payload.core1_hw.motor_dir,
                 ev->payload.core1_hw.motor_stallguard);
        break;

    // Motion
    case EV_MOT_ENCODER:
#if defined(SERIAL_THROTTLE_ENCODER_MS) && (SERIAL_THROTTLE_ENCODER_MS > 0)
        if ((ev->timestamp_ms - s_last_encoder_ms) < SERIAL_THROTTLE_ENCODER_MS) {
            return;
        }
        s_last_encoder_ms = ev->timestamp_ms;
#endif
        log_line(ev->timestamp_ms, "ENC", "c=%d p=%.2f max=%.2f",
                 ev->payload.motion.encoder_count,
                 ev->payload.motion.position_mm,
                 calibration_max_encoder_count *
                     calc_um_per_pulse(USE_QUADRATURE_ENCODER) / 1000.0f);
        break;
    case EV_MOT_SPEED:
#if defined(SERIAL_THROTTLE_SPEED_MS) && (SERIAL_THROTTLE_SPEED_MS > 0)
        if ((ev->timestamp_ms - s_last_speed_ms) < SERIAL_THROTTLE_SPEED_MS) {
            return;
        }
        s_last_speed_ms = ev->timestamp_ms;
#endif
        log_line(ev->timestamp_ms, "MTR", "v=%.1f tgt=%.1f",
                 ev->payload.motion.encoder_speed_ums,
                 ev->payload.motion.target_speed_ums);
        break;
    case EV_MOT_PROGRESS: {
#if defined(SERIAL_THROTTLE_PROGRESS_MS) && (SERIAL_THROTTLE_PROGRESS_MS > 0)
        if (ev->payload.motion.progress_pct < 100.0f &&
            (ev->timestamp_ms - s_last_progress_ms) < SERIAL_THROTTLE_PROGRESS_MS) {
            return;
        }
        s_last_progress_ms = ev->timestamp_ms;
#endif
        char pct[8], car[8];
        log_line(ev->timestamp_ms, "PRG", "p=%s car=%s pos=%.2f",
                 pct_str(ev->payload.motion.progress_pct, pct, sizeof(pct)),
                 pct_str(ev->payload.motion.travel_pct, car, sizeof(car)),
                 ev->payload.motion.position_mm);
        break;
    }
    case EV_MOT_CORRECTION:
        log_line(ev->timestamp_ms, "MTR", "corr=%+.1f",
                 ev->payload.motion.correction_um);
        break;
    case EV_MOT_SPEED_WARN:
        log_line(ev->timestamp_ms, "!MTR", "warn=speed tgt=%.1f v=%.1f",
                 ev->payload.motion.target_speed_ums,
                 ev->payload.motion.encoder_speed_ums);
        break;

    // Network
    case EV_NET_WIFI_CONNECTING:
        log_line(ev->timestamp_ms, "NET", "wifi=CONNECTING");
        break;
    case EV_NET_WIFI_CONN:
        log_line(ev->timestamp_ms, "NET", "wifi=CONN rssi=%d ch=%u",
                 ev->payload.wifi.rssi_dbm, ev->payload.wifi.channel);
        break;
    case EV_NET_WIFI_DISC:
        log_line(ev->timestamp_ms, "!NET", "wifi=DISC why=%u",
                 (unsigned)ev->payload.param);
        break;
    case EV_NET_MQTT_CONN:
        log_line(ev->timestamp_ms, "NET", "mqtt=CONN");
        break;
    case EV_NET_MQTT_DISC:
        log_line(ev->timestamp_ms, "!NET", "mqtt=DISC");
        break;
    case EV_NET_MQTT_TX_DROP:
        log_line(ev->timestamp_ms, "!NET", "mqtt_drop=%u",
                 (unsigned)ev->payload.param);
        break;

    // FSM / Application
    case EV_APP_FSM_STATE:
        log_line(ev->timestamp_ms, "FSM", "from=%s to=%s",
                 get_state_name((Core1State_t)ev->payload.fsm.state_from),
                 get_state_name((Core1State_t)ev->payload.fsm.state_to));
        break;
    case EV_APP_SESSION_START:
        log_line(ev->timestamp_ms, "APP", "ses=START sid=%u v=%.1f r=%.2f d=%.1f",
                 (unsigned)ev->payload.session.session_id,
                 ev->payload.session.target_volume_ml,
                 ev->payload.session.rate_ml_h,
                 ev->payload.session.syringe_diam_mm);
        break;
    case EV_APP_SESSION_END:
        log_line(ev->timestamp_ms, "APP", "ses=END sid=%u v=%.2f t=%u",
                 (unsigned)ev->payload.session.session_id,
                 ev->payload.session.infused_volume_ml,
                 (unsigned)ev->payload.session.elapsed_s);
        break;
    case EV_APP_SESSION_UPD:
        log_line(ev->timestamp_ms, "APP", "ses=UPD sid=%u v=%.2f tgt=%.1f t=%u",
                 (unsigned)ev->payload.session.session_id,
                 ev->payload.session.infused_volume_ml,
                 ev->payload.session.target_volume_ml,
                 (unsigned)ev->payload.session.elapsed_s);
        break;
    case EV_APP_CMD_EXECUTED:
        log_line(ev->timestamp_ms, "CMD", "src=%u act=%u ok=%u",
                 ev->payload.manual_op.source,
                 ev->payload.manual_op.action_id,
                 ev->payload.manual_op.accepted ? 1 : 0);
        break;
    case EV_APP_CALIBRATION:
        log_line(ev->timestamp_ms, "CFG", "calib=%s max=%d pos=%.2f trig=%u",
                 ev->payload.calibration.success ? "OK" : "NO",
                 ev->payload.calibration.max_encoder_count,
                 ev->payload.calibration.travel_mm,
                 ev->payload.calibration.trigger);
        break;
    case EV_SYS_CALIBRATION_SAVED:
        log_line(ev->timestamp_ms, "CFG", "calib=SAVED");
        break;

    // Alarms (Always displayed)
    case EV_ALARM_OCCLUSION:
        log_line(ev->timestamp_ms, "!ALM", "alm=occ sid=%u p=%.1f st=%u",
                 (unsigned)ev->payload.alarm.session_id,
                 ev->payload.alarm.param_f,
                 ev->payload.alarm.fsm_state);
        break;
    case EV_ALARM_BUBBLE:
        log_line(ev->timestamp_ms, "!ALM", "alm=bub sid=%u v=%.3f st=%u",
                 (unsigned)ev->payload.alarm.session_id,
                 ev->payload.alarm.param_f,
                 ev->payload.alarm.fsm_state);
        break;
    case EV_ALARM_EOT:
        log_line(ev->timestamp_ms, "!ALM", "alm=eot sid=%u",
                 (unsigned)ev->payload.alarm.session_id);
        break;
    case EV_ALARM_DRV_FAULT:
        log_line(ev->timestamp_ms, "!ALM", "alm=drv st=%u",
                 ev->payload.alarm.fsm_state);
        break;
    case EV_ALARM_BATTERY_LOW:
        log_line(ev->timestamp_ms, "!ALM", "alm=bat lvl=%u vbus=%.2f",
                 ev->payload.alarm.severity, ev->payload.alarm.param_f);
        break;
    case EV_ALARM_MAINS_LOST:
        log_line(ev->timestamp_ms, "!ALM", "alm=mains");
        break;

    // Power
    case EV_PWR_BATTERY_UPD: {
        // Llega a 2 Hz: loguear cada 10 s o al cambiar el modo
        static uint32_t s_last_ms = 0;
        static int s_last_flags = -1;
        if (ev->payload.power.flags == s_last_flags &&
            ev->timestamp_ms - s_last_ms < 10000) return;
        s_last_ms = ev->timestamp_ms;
        s_last_flags = ev->payload.power.flags;
        if (ev->payload.power.battery_pct == POWER_PCT_UNKNOWN)
            log_line(ev->timestamp_ms, "SYS", "vbus=%.2f p=NA fl=0x%02X",
                     ev->payload.power.battery_voltage_v, ev->payload.power.flags);
        else
            log_line(ev->timestamp_ms, "SYS", "vbus=%.2f p=%u fl=0x%02X",
                     ev->payload.power.battery_voltage_v,
                     ev->payload.power.battery_pct, ev->payload.power.flags);
        break;
    }
    case EV_PWR_SHUTDOWN:
        log_line(ev->timestamp_ms, "!PWR", "off=%s",
                 ev->payload.param == POWER_OFF_BATTERY ? "battery" : "user");
        break;
    case EV_PWR_OFF_BLOCKED:
        log_line(ev->timestamp_ms, "!PWR", "off=BLOCKED st=%u",
                 (unsigned)ev->payload.param);
        break;
    case EV_PWR_MAINS_DETECT:
        log_line(ev->timestamp_ms, "SYS", "mains=%u",
                 ev->payload.param ? 1 : 0);
        break;

    // System health
    case EV_SYS_HEAP_UPD:
        log_line(ev->timestamp_ms, "SYS", "heap=%u dtx=%u drx=%u rssi=%d",
                 (unsigned)ev->payload.sys_health.min_free_heap_bytes,
                 (unsigned)ev->payload.sys_health.mqtt_tx_drops,
                 (unsigned)ev->payload.sys_health.mqtt_rx_drops,
                 ev->payload.sys_health.wifi_rssi_dbm);
        break;
    case EV_SYS_HEARTBEAT:
        log_line(ev->timestamp_ms, "SYS", "hb=%u",
                 (unsigned)ev->payload.param);
        break;
    case EV_SYS_CLI_READY:
        log_line(ev->timestamp_ms, "SYS", "cli=READY");
        break;

    case EV_DBG_STRING: {
        const char *msg_str = ev->payload.dbg_str.buf;
        char tag_str[8] = "DBG";
        if (msg_str[0] == '[') {
            const char *end_bracket = strchr(msg_str, ']');
            if (end_bracket != NULL && (end_bracket - msg_str) < 7) {
                size_t tag_len = end_bracket - (msg_str + 1);
                memcpy(tag_str, msg_str + 1, tag_len);
                tag_str[tag_len] = '\0';
                msg_str = end_bracket + 1;
                if (*msg_str == ':') msg_str++;
                while (*msg_str == ' ') msg_str++;
            }
        }
        log_line(ev->timestamp_ms, tag_str, "%s", msg_str);
        break;
    }

    default:
        log_line(ev->timestamp_ms, "???", "id=0x%04X p=0x%08X",
                 ev->id, (unsigned)ev->payload.param);
        break;
    }
}

static void task_serial_consumer(void *arg) {
    (void)arg;
    SystemEvent_t ev;

    for (;;) {
        if (xQueueReceive(g_serial_q, &ev, portMAX_DELAY) == pdTRUE)
            print_event(&ev);
    }
}

void serial_consumer_start(void) {
    xTaskCreate(task_serial_consumer, "SerialCons", SERIAL_STACK_WORDS,
                NULL, SERIAL_PRIORITY, NULL);
}
