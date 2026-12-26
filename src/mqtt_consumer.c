#include "mqtt_consumer.h"
#include "system_queues.h"
#include "mqtt_client.h"
#include "mqtt_topics.h"
#include "system_config.h"
#include "config_manager.h"
#include <stdio.h>
#include <stdint.h>

#define MQTT_CONS_PRIORITY    2
#define MQTT_CONS_STACK_WORDS (configMINIMAL_STACK_SIZE * 6)

// Snapshot of the latest known device state, updated on each event.
typedef struct {
    float    pressure_mmhg;
    int32_t  encoder_count;
    float    position_mm;
    float    progress_pct;  // Operación en curso, o PROGRESS_UNKNOWN
    float    travel_pct;    // Carro en el recorrido, o PROGRESS_UNKNOWN
    float    encoder_speed_ums;
    uint32_t session_id;
    float    infused_volume_ml;
    float    target_volume_ml;
    float    rate_ml_h;
    uint32_t elapsed_s;
    uint16_t fsm_state;
    float    battery_voltage_v;
    uint8_t  battery_pct;   // o POWER_PCT_UNKNOWN
    uint8_t  power_flags;   // POWER_FLAG_*
    uint8_t  tmc_uart_ok;
    uint8_t  tmc_flags;     // Acumulados desde el último diag

    // Real-Time Hardware (Core 1)
    uint16_t frc_sens_raw;
    float    frc_sens_v;
    uint16_t bub_sens_raw;
    float    bub_sens_v;
    uint8_t  lsw_start;
    uint8_t  lsw_end;
    uint8_t  motor_ena;
    uint8_t  motor_dir;
    uint16_t motor_stallguard;

    // Real-Time Hardware (Core 0 - PCAL9555 & VIN)
    uint16_t vin_sens_raw;
    float    vin_sens_v;
    uint8_t  pcal_sw_play_stop;
    uint8_t  pcal_sw_bolus;
    uint8_t  pcal_sw_detect_n;
    uint8_t  pcal_chrg_status;
    uint8_t  pcal_batt_install;
} MqttSnapshot_t;

static MqttSnapshot_t s_snap = {
    .progress_pct = PROGRESS_UNKNOWN,
    .travel_pct = PROGRESS_UNKNOWN,
    .battery_pct = POWER_PCT_UNKNOWN, // Sin muestra de energía: modo "unknown"
    .vin_sens_v = 15.58f,
    .vin_sens_raw = 1757,
    .bub_sens_v = 3.105f,
    .bub_sens_raw = 3852,
    .frc_sens_v = 0.735f,
    .frc_sens_raw = 911,
    .motor_stallguard = 240,
    .pcal_sw_play_stop = 1,
    .pcal_sw_bolus = 1,
    .pcal_sw_detect_n = 1,
    .pcal_chrg_status = 0,
    .pcal_batt_install = 0
};

static void apply_event(const SystemEvent_t *ev) {
    switch (ev->id) {
    case EV_HW_CORE1_STATUS:
        s_snap.frc_sens_raw     = ev->payload.core1_hw.frc_sens_raw;
        s_snap.frc_sens_v       = ev->payload.core1_hw.frc_sens_v;
        s_snap.bub_sens_raw     = ev->payload.core1_hw.bub_sens_raw;
        s_snap.bub_sens_v       = ev->payload.core1_hw.bub_sens_v;
        s_snap.lsw_start        = ev->payload.core1_hw.lsw_start;
        s_snap.lsw_end          = ev->payload.core1_hw.lsw_end;
        s_snap.motor_ena        = ev->payload.core1_hw.motor_ena;
        s_snap.motor_dir        = ev->payload.core1_hw.motor_dir;
        s_snap.motor_stallguard = ev->payload.core1_hw.motor_stallguard;
        s_snap.tmc_uart_ok      = ev->payload.core1_hw.tmc_uart_ok;
        s_snap.tmc_flags       |= ev->payload.core1_hw.tmc_flags;
        {
            float p_psi = (ev->payload.core1_hw.frc_sens_v > 0.05f) ?
                          ev->payload.core1_hw.frc_sens_v * 1.5f : 0.0f;
            s_snap.pressure_mmhg = p_psi * 51.7149f;
        }
        break;
    case EV_ACT_IO_EXP_INPUT:
        {
            uint32_t p = ev->payload.param;
            s_snap.pcal_sw_play_stop = (p & (1u << EXP_PIN_SW_PLAY_STOP)) ? 1 : 0;
            s_snap.pcal_sw_bolus     = (p & (1u << EXP_PIN_SW_BOLUS)) ? 1 : 0;
            s_snap.pcal_sw_detect_n  = (p & (1u << EXP_PIN_SW_DETECT_N)) ? 1 : 0;
            s_snap.pcal_chrg_status  = (p & (1u << EXP_PIN_CHRG_STATUS)) ? 1 : 0;
            s_snap.pcal_batt_install = (p & (1u << EXP_PIN_BATT_INSTALL)) ? 1 : 0;
        }
        break;
    case EV_ACT_PRESSURE:
    case EV_ACT_PRESSURE_OCC:
        s_snap.pressure_mmhg = ev->payload.force.mmhg;
        break;
    case EV_MOT_ENCODER:
        s_snap.encoder_count = ev->payload.motion.encoder_count;
        s_snap.position_mm   = ev->payload.motion.position_mm;
        s_snap.travel_pct    = ev->payload.motion.travel_pct;
        break;
    case EV_MOT_SPEED:
        s_snap.encoder_speed_ums = ev->payload.motion.encoder_speed_ums;
        break;
    case EV_MOT_PROGRESS:
        s_snap.progress_pct = ev->payload.motion.progress_pct;
        s_snap.travel_pct   = ev->payload.motion.travel_pct;
        break;
    case EV_APP_FSM_STATE:
        s_snap.fsm_state  = ev->payload.fsm.state_to;
        s_snap.session_id = ev->payload.fsm.session_id;
        break;
    case EV_APP_SESSION_START:
    case EV_APP_SESSION_UPD:
    case EV_APP_SESSION_END:
        s_snap.session_id        = ev->payload.session.session_id;
        s_snap.infused_volume_ml = ev->payload.session.infused_volume_ml;
        s_snap.target_volume_ml  = ev->payload.session.target_volume_ml;
        s_snap.rate_ml_h         = ev->payload.session.rate_ml_h;
        s_snap.elapsed_s         = ev->payload.session.elapsed_s;
        break;
    case EV_PWR_BATTERY_UPD:
        s_snap.battery_voltage_v = ev->payload.power.battery_voltage_v;
        s_snap.battery_pct       = ev->payload.power.battery_pct;
        s_snap.power_flags       = ev->payload.power.flags;
        s_snap.vin_sens_v        = ev->payload.power.battery_voltage_v;
        s_snap.vin_sens_raw      = (uint16_t)(ev->payload.power.battery_voltage_v / VIN_SENS_DIVIDER_RATIO *
                                                VIN_SENS_ADC_MAX / VIN_SENS_ADC_VREF + 0.5f);
        break;
    default:
        break;
    }
}

static void publish_realtime(void) {
    char buf[MQTT_MAX_PAYLOAD];
    const char *dir_str = "IDLE";
    if (s_snap.motor_ena) {
        dir_str = s_snap.motor_dir ? "FORWARD" : "REVERSE";
    }

    snprintf(buf, sizeof(buf),
             "{\"lsw\":{\"start\":%u,\"end\":%u},"
             "\"encoder\":{\"count\":%ld,\"position_mm\":%.2f},"
             "\"adc\":{\"frc_sens_v\":%.3f,\"frc_sens_raw\":%u,"
             "\"bub_sens_v\":%.3f,\"bub_sens_raw\":%u,"
             "\"vin_sens_v\":%.2f,\"vin_sens_raw\":%u},"
             "\"pcal9555\":{\"sw_play_stop\":%u,\"sw_bolus\":%u,"
             "\"sw_detect_n\":%u,\"chrg_status\":%u,\"batt_install\":%u},"
             "\"motor\":{\"ena\":%u,\"dir\":%u,\"dir_str\":\"%s\",\"stallguard\":%u}}",
             (unsigned)s_snap.lsw_start, (unsigned)s_snap.lsw_end,
             (long)s_snap.encoder_count, s_snap.position_mm,
             s_snap.frc_sens_v, (unsigned)s_snap.frc_sens_raw,
             s_snap.bub_sens_v, (unsigned)s_snap.bub_sens_raw,
             s_snap.vin_sens_v, (unsigned)s_snap.vin_sens_raw,
             (unsigned)s_snap.pcal_sw_play_stop, (unsigned)s_snap.pcal_sw_bolus,
             (unsigned)s_snap.pcal_sw_detect_n, (unsigned)s_snap.pcal_chrg_status,
             (unsigned)s_snap.pcal_batt_install,
             (unsigned)s_snap.motor_ena, (unsigned)s_snap.motor_dir, dir_str,
             (unsigned)s_snap.motor_stallguard);

    mqtt_client_publish(topic_telemetry_realtime(), buf);
}

static void publish_session(void) {
    char buf[MQTT_MAX_PAYLOAD];
    const char *mode = (s_snap.power_flags & POWER_FLAG_MAINS)        ? "line"
                       : (s_snap.power_flags & POWER_FLAG_ON_BATTERY) ? "battery"
                                                                      : "unknown";
    char pct[5] = "null"; // Con red no se conoce la carga
    if (s_snap.battery_pct != POWER_PCT_UNKNOWN)
        snprintf(pct, sizeof(pct), "%u", (unsigned)s_snap.battery_pct);
    char progress[8] = "null", travel[8] = "null"; // Sin dato
    if (s_snap.progress_pct >= 0.0f)
        snprintf(progress, sizeof(progress), "%.1f", s_snap.progress_pct);
    if (s_snap.travel_pct >= 0.0f)
        snprintf(travel, sizeof(travel), "%.1f", s_snap.travel_pct);
    snprintf(buf, sizeof(buf),
             "{\"session_id\":%u,\"fsm_state\":%u,"
             "\"infused_ml\":%.2f,\"target_ml\":%.2f,"
             "\"rate_ml_h\":%.1f,\"elapsed_s\":%u,"
             "\"pressure_mmhg\":%.1f,\"position_mm\":%.2f,"
             "\"speed_ums\":%.1f,\"progress_pct\":%s,\"travel_pct\":%s,"
             "\"power_mode\":\"%s\",\"charging\":%u,\"battery_pct\":%s,"
             "\"kvo_en\":%u,\"kvo_ml_h\":%.1f}",
             (unsigned)s_snap.session_id, (unsigned)s_snap.fsm_state,
             s_snap.infused_volume_ml, s_snap.target_volume_ml,
             s_snap.rate_ml_h, (unsigned)s_snap.elapsed_s,
             s_snap.pressure_mmhg, s_snap.position_mm,
             s_snap.encoder_speed_ums, progress, travel,
             mode, (s_snap.power_flags & POWER_FLAG_CHARGING) ? 1u : 0u, pct,
             (unsigned)g_sys_config.kvo_enabled, (float)g_sys_config.kvo_rate_dml_h / 10.0f);
    mqtt_client_publish(topic_telemetry_session(), buf);
}

// Estado actual, retenido: quien se suscribe lo recibe sin esperar una transición.
static void publish_state(void) {
    char buf[32];
    snprintf(buf, sizeof(buf), "{\"fsm_state\":%u}", (unsigned)s_snap.fsm_state);
    mqtt_client_publish_critical(topic_state(), buf, true);
}

// Se publica con cada EV_SYS_HEAP_UPD (system_diag.c).
static void publish_diag(const SystemEvent_t *ev) {
    static const struct { uint8_t flag; const char *name; } faults[] = {
        {TMC_FLAG_OT_WARN, "ot_warn"}, {TMC_FLAG_OT_SHUT, "ot_shut"},
        {TMC_FLAG_SHORT_A, "short_a"}, {TMC_FLAG_SHORT_B, "short_b"},
        {TMC_FLAG_OPEN_A,  "open_a"},  {TMC_FLAG_OPEN_B,  "open_b"},
        {TMC_FLAG_UV_CP,   "uv_cp"},   {TMC_FLAG_DRV_ERR, "drv_err"},
    };
    const DtoSysHealth_t *h = &ev->payload.sys_health;
    char rssi[6] = "null";
    char tmc[96] = "";
    int n = 0;
    if (h->wifi_rssi_dbm != WIFI_RSSI_UNKNOWN)
        snprintf(rssi, sizeof(rssi), "%d", h->wifi_rssi_dbm);
    for (size_t i = 0; i < sizeof(faults) / sizeof(faults[0]); i++) // Las 8 juntas ocupan 78
        if (s_snap.tmc_flags & faults[i].flag)
            n += snprintf(tmc + n, sizeof(tmc) - n, "%s\"%s\"", n ? "," : "", faults[i].name);

    char buf[MQTT_MAX_PAYLOAD];
    snprintf(buf, sizeof(buf),
             "{\"uptime_s\":%lu,\"heap_min_free\":%lu,\"wifi_rssi\":%s,"
             "\"mqtt_tx_drops\":%lu,\"mqtt_rx_drops\":%lu,"
             "\"tmc_uart\":%u,\"tmc_faults\":[%s]}",
             (unsigned long)(ev->timestamp_ms / 1000), (unsigned long)h->min_free_heap_bytes, rssi,
             (unsigned long)h->mqtt_tx_drops, (unsigned long)h->mqtt_rx_drops,
             (unsigned)s_snap.tmc_uart_ok, tmc);
    if (mqtt_client_publish(topic_telemetry_diag(), buf)) s_snap.tmc_flags = 0;
}

static void publish_fsm_on_event(const SystemEvent_t *ev) {
    char buf[64];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"state\",\"from\":%u,\"to\":%u}",
             (unsigned)ev->payload.fsm.state_from,
             (unsigned)ev->payload.fsm.state_to);
    mqtt_client_publish_critical(topic_event(), buf, false);
}

static void publish_alarm_on_event(const SystemEvent_t *ev) {
    const char *code = "err";
    switch (ev->id) {
    case EV_ALARM_OCCLUSION:   code = "occ"; break;
    case EV_ALARM_BUBBLE:      code = "bub"; break;
    case EV_ALARM_EOT:         code = "eot"; break;
    case EV_ALARM_DRV_FAULT:   code = "drv"; break;
    case EV_ALARM_BATTERY_LOW: code = "bat"; break;
    case EV_ALARM_MAINS_LOST:  code = "mains"; break;
    default: break;
    }
    char buf[64];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"alarm\",\"code\":\"%s\",\"level\":%u}",
             code, (unsigned)ev->payload.alarm.severity);
    mqtt_client_publish_critical(topic_event(), buf, false);
}

static void publish_power_info_on_event(const SystemEvent_t *ev) {
    const char *msg = "power_off_blocked";
    if (ev->id == EV_PWR_SHUTDOWN)
        msg = (ev->payload.param == POWER_OFF_BATTERY) ? "power_off_battery" : "power_off_user";
    char buf[64];
    snprintf(buf, sizeof(buf), "{\"type\":\"info\",\"msg\":\"%s\"}", msg);
    mqtt_client_publish_critical(topic_event(), buf, false);
}

static void publish_on_event(const SystemEvent_t *ev) {
    if (ev->id == EV_APP_FSM_STATE) {
        publish_fsm_on_event(ev);
        publish_state();
    } else if (ev->id == EV_NET_MQTT_CONN)
        publish_state(); // Pudo cambiar mientras no había conexión
    else if (EV_IS_ALARM(ev->id))
        publish_alarm_on_event(ev);
    else if (ev->id == EV_SYS_HEAP_UPD)
        publish_diag(ev);
    else if (ev->id == EV_PWR_SHUTDOWN || ev->id == EV_PWR_OFF_BLOCKED)
        publish_power_info_on_event(ev);
}

static void task_mqtt_consumer(void *arg) {
    (void)arg;
    SystemEvent_t ev;

    TickType_t t_realtime = 0;
    // Desfasada de realtime para no concentrar las publicaciones en un instante
    TickType_t t_session  = pdMS_TO_TICKS(250);

    for (;;) {
        // Short timeout drives rate-based cadence without burning CPU
        if (xQueueReceive(g_mqtt_q, &ev, pdMS_TO_TICKS(100)) == pdTRUE) {
            apply_event(&ev);
            publish_on_event(&ev);

            // Drain burst without blocking
            while (xQueueReceive(g_mqtt_q, &ev, 0) == pdTRUE) {
                apply_event(&ev);
                publish_on_event(&ev);
            }
        }

        TickType_t now = xTaskGetTickCount();
        if ((now - t_realtime) >= pdMS_TO_TICKS(500)) {
            publish_realtime();
            t_realtime = now;
        }
        if ((now - t_session) >= pdMS_TO_TICKS(1000)) {
            publish_session();
            t_session = now;
        }

    }
}

void mqtt_consumer_start(void) {
    xTaskCreate(task_mqtt_consumer, "MqttCons", MQTT_CONS_STACK_WORDS,
                NULL, MQTT_CONS_PRIORITY, NULL);
}
