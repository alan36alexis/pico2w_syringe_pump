/**
 * @file core1_live.c
 * @brief Core 1 simulado que se maneja paso a paso desde el editor de la FSM.
 *
 * Ejecuta el core1_main() real con la planta de core1_plant.h. Los comandos entran como texto por
 * cmd_dispatch_string() y cmd_gate, igual que en el equipo, y el log sale con el formato y los
 * filtros de serial_consumer.c. Lo compila y lo usa tools/fsm_gen/fsm_editor.py.
 *
 *   gcc -DENABLE_FSM_TABLE -Istubs -I../../headers -I../../lib/tmc2209 -o core1_live core1_live.c \
 *     ../../src/{cmd_dispatcher,cmd_gate,crosscore_cmd,syringe_pump_api,fsm_table,fsm_detect,closed_loop,encoder_watch,crosscore_logger}.c -lm
 *
 * Entrada, una orden por línea:
 *   cmd <texto>        comando de la CLI
 *   set <clave> <n>    cambia la planta: ver apply_setting()
 *   run <ms> <0|1>     avanza el tiempo; con 1 se detiene en el próximo cambio de estado
 *
 * Cada "run" responde una línea JSON con lo que pasó y cómo quedó todo. Termina al cerrarse stdin.
 */

#include "core1_plant.h"

#include "cmd_dispatcher.h"
#include "cmd_gate.h"
#include "core0_main.h"
#include "fsm_table.h"
#include "mqtt_client.h"
#include "serial_consumer.h"
#include "system_queues.h"

#include <stdarg.h>

/* =========================================================================
 * Respuesta en JSON
 * ========================================================================= */
#define MAX_LOG   400   /* por respuesta; lo que no entra se cuenta en "lost" */
#define MAX_ITEMS 1000  /* con lugar para los cambios de estado aunque el log se llene */
static char s_items[256 * 1024];
static size_t s_len;
static int s_count, s_lost;

static void put_text(const char *t) {
    s_items[s_len++] = '"';
    for (; *t && s_len < sizeof(s_items) - 16; t++) {
        unsigned char c = (unsigned char)*t;
        if (c == '"' || c == '\\') s_items[s_len++] = '\\';
        if (c >= ' ') s_items[s_len++] = (char)c;
    }
    s_items[s_len++] = '"';
}

static bool item_begin(const char *kind) {
    if (s_count >= (strcmp(kind, "log") ? MAX_ITEMS : MAX_LOG) || s_len > sizeof(s_items) - 1024) {
        s_lost++;
        return false;
    }
    s_len += (size_t)sprintf(s_items + s_len, "%s{\"t\":%lu,\"k\":\"%s\"", s_count++ ? "," : "",
                             (unsigned long)(P.us / 1000), kind);
    return true;
}
static void item_field(const char *name, const char *text) {
    s_len += (size_t)sprintf(s_items + s_len, ",\"%s\":", name);
    put_text(text);
}
static void item_end(void) { s_items[s_len++] = '}'; }

/* El log del firmware termina en printf(): se captura acá */
static int live_printf(const char *fmt, ...) {
    char line[320];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);
    if (item_begin("log")) {
        item_field("text", line);
        item_end();
    }
    return n;
}

/* =========================================================================
 * Core 1 real, con fsm_dispatch() observado
 * ========================================================================= */
static const char *const STATES[ST_COUNT] = FSM_STATE_NAMES;
static const char *const EVENTS[EV_COUNT] = FSM_EVENT_NAMES;

static FsmCtx_t    *s_ctx;
static Core1State_t s_state = ST_UNHOMED;
static bool         s_changed;
static double       s_plunger_um = PLUNGER_UM;  /* el émbolo avanza con el carro y no vuelve */
static double       s_dose_from_um = PLUNGER_UM;

/* event NULL: cambio que core1_main.c hace sin pasar por la tabla (STOP y comandos de banco) */
static void note_change(Core1State_t to, const char *event) {
    if (item_begin("fsm")) {
        item_field("from", STATES[s_state]);
        item_field("to", STATES[to]);
        if (event) item_field("ev", event);
        item_end();
    }
    if (to != s_state) s_changed = true;
    s_state = to;
}

static Core1State_t live_dispatch(FsmCtx_t *ctx, Core1State_t state, Core1Event_t event) {
    s_ctx = ctx;
    if (state != s_state) note_change(state, NULL);
    bool row = event != EV_NONE && fsm_accepts(ctx, state, event);
    Core1State_t next = fsm_dispatch(ctx, state, event);
    if (row) {
        if (event == EV_CMD_START_DISPENSE || event == EV_CMD_START_KVO) s_dose_from_um = fmax(s_plunger_um, P.car_um);
        note_change(next, EVENTS[event]);
    }
    return next;
}

#define fsm_dispatch live_dispatch
#include "../../src/core1_main.c"
#undef fsm_dispatch

#define printf live_printf
#include "../../src/serial_consumer.c"
#undef printf

/* =========================================================================
 * Colas y servicios de Core 0
 * ========================================================================= */
queue_t g_crosscore_event_q;
QueueHandle_t g_core0_event_q, g_serial_q;
SystemConfig_t g_sys_config = { .thresh_syringe_contact_v = ADC_THRESH_SYRINGE_REACHED_V_DEFAULT,
                                .thresh_occlusion_v = ADC_THRESH_OCCLUSION_V_DEFAULT,
                                .thresh_occ_release_v = ADC_THRESH_OCC_RELEASE_V_DEFAULT,
                                .auto_antibolus_enabled = ANTIBOLUS_AUTO_ENABLED_DEFAULT,
                                .kvo_rate_dml_h = KVO_RATE_DEFAULT_DMLH };
volatile bool g_calibration_dirty;
static Core1CmdMessage_t s_cmds[10];
static int s_ncmds;

/* Lo que hace event_broker.c, sin demora: sellar la hora, avisarle a cmd_gate e imprimir */
static void broker(const SystemEvent_t *e) {
    SystemEvent_t ev = *e;
    ev.timestamp_ms = (uint32_t)(P.us / 1000);
    if (ev.id == EV_APP_FSM_STATE) cmd_gate_update_fsm_state((Core1State_t)ev.payload.fsm.state_to);
    if (ev.id == EV_MOT_ENCODER) cmd_gate_update_position(ev.payload.motion.position_mm);
    print_event(&ev);
}

void queue_init(queue_t *q, unsigned size, unsigned count) { (void)q; (void)size; (void)count; }
bool queue_try_add(queue_t *q, const void *data) {
    if (q == &g_crosscore_event_q) { broker(data); return true; }
    if (s_ncmds == 10) return false;
    memcpy(&s_cmds[s_ncmds++], data, sizeof(s_cmds[0]));
    return true;
}
bool queue_try_remove(queue_t *q, void *data) {
    (void)q;
    if (!s_ncmds) return false;
    memcpy(data, &s_cmds[0], sizeof(s_cmds[0]));
    memmove(&s_cmds[0], &s_cmds[1], sizeof(s_cmds[0]) * (size_t)--s_ncmds);
    return true;
}
TickType_t xTaskGetTickCount(void) { return (TickType_t)(P.us / 1000); }
BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t wait) { (void)q; (void)wait; broker(item); return pdTRUE; }
BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t wait) { (void)q; (void)item; (void)wait; return pdFALSE; }

void config_set_adc_thresholds(float contact, float occlusion, float release) {
    if (contact > 0) g_sys_config.thresh_syringe_contact_v = contact;
    if (occlusion > 0) g_sys_config.thresh_occlusion_v = occlusion;
    if (release > 0) g_sys_config.thresh_occ_release_v = release;
    cmd_send_set_adc_thresholds(g_sys_config.thresh_syringe_contact_v, g_sys_config.thresh_occlusion_v,
                                g_sys_config.thresh_occ_release_v);
    serial_log("CFG", "syr=%.2f occ=%.2f rel=%.2f", g_sys_config.thresh_syringe_contact_v,
               g_sys_config.thresh_occlusion_v, g_sys_config.thresh_occ_release_v);
}
void config_set_antibolus_mode(bool automatic) {
    g_sys_config.auto_antibolus_enabled = automatic;
    cmd_send_set_antibolus_mode(automatic);
    serial_log("CFG", "abol=%s", automatic ? "AUTO" : "MANUAL");
}

void config_store_kvo(bool enabled, uint8_t rate_dml_h) {
    g_sys_config.kvo_enabled = enabled;
    g_sys_config.kvo_rate_dml_h = rate_dml_h;
}

/* Red y flash: no existen en la simulación */
static bool unavailable(void) { serial_log("SIM", "err=no_disponible"); return false; }
bool config_manager_save(bool force) { (void)force; return unavailable(); }
bool config_wifi_profile_add(const char *s, const char *p, const char *ip, uint16_t port) { (void)s; (void)p; (void)ip; (void)port; return unavailable(); }
bool config_wifi_profile_del(const char *s) { (void)s; return unavailable(); }
int  config_wifi_profile_get_all(WifiProfile_t *out, int max) { (void)out; (void)max; return 0; }
void config_set_wifi(const char *s, const char *p) { (void)s; (void)p; unavailable(); }
void config_set_wifi_ssid(const char *s) { (void)s; unavailable(); }
void config_set_wifi_pass(const char *p) { (void)p; unavailable(); }
void config_set_mqtt(const char *ip, uint16_t port) { (void)ip; (void)port; unavailable(); }
void config_set_mqtt_ip(const char *ip) { (void)ip; unavailable(); }
void config_set_mqtt_port(uint16_t port) { (void)port; unavailable(); }
void config_set_wifi_enabled(bool on) { (void)on; unavailable(); }
void mqtt_client_force_reconnect(void) { unavailable(); }
void wifi_manager_notify(void) {}
void wifi_manager_force_connect(const char *s) { (void)s; unavailable(); }
void wifi_manager_scan_and_print(void) { unavailable(); }

/* =========================================================================
 * Órdenes del editor
 * ========================================================================= */
static uint64_t s_run_until_us;
static bool s_stop_on_change, s_replying;

static bool apply_setting(const char *key, double v) {
    bool on = v != 0;
    if      (!strcmp(key, "occluded"))    P.occlusion_um = on ? fmax(P.car_um, PLUNGER_UM) : 1e9;
    else if (!strcmp(key, "force_v"))     P.extra_force_v = v;
    else if (!strcmp(key, "bubble"))      P.bubble_v = on ? 0.5 : 3.1;
    else if (!strcmp(key, "vin_v"))       P.vin_v = v;
    else if (!strcmp(key, "jam"))         P.jam = on;
    else if (!strcmp(key, "encoder"))     P.enc_fault = v == 1 ? ENC_DEAD : v == 2 ? ENC_ONE_CHANNEL : ENC_OK;
    else if (!strcmp(key, "lsw_start"))   P.lsw_start_broken = on;
    else if (!strcmp(key, "lsw_end"))     P.lsw_end_broken = on;
    else if (!strcmp(key, "backlash_um")) P.backlash_um = v;
    else if (!strcmp(key, "drv_err"))     P.gstat = TMC_GSTAT_DRV_ERR;      /* un solo ciclo */
    else if (!strcmp(key, "uv_cp"))       P.gstat_hold = on ? TMC_GSTAT_UV_CP : 0;
    else return false;
    return true;
}

static void reply(void) {
    const FsmCtx_t *c = s_ctx;
    double deadline = c && c->deadline_active ? (int32_t)(c->deadline_ms - (uint32_t)(P.us / 1000)) / 1000.0 : -1;
    printf("{\"t\":%lu,\"state\":\"%s\",\"moving\":%s,\"v\":%.2f,\"x\":%.1f,\"enc_x\":%.1f,\"lsw\":[%d,%d],"
           "\"force\":%.3f,\"bubble\":%.2f,\"vin\":%.1f,\"plunger\":%.1f,\"dose\":%.1f,\"target\":%.1f,"
           "\"deadline\":%.1f,\"calibrating\":%s,\"lost\":%d,\"items\":[%.*s]}\n",
           (unsigned long)(P.us / 1000), STATES[s_state], P.moving ? "true" : "false", P.moving ? P.dir * P.v : 0,
           P.car_um, P.enc_count * calc_um_per_pulse(true), gpio_get(LIMIT_SW_START_PIN), gpio_get(LIMIT_SW_END_PIN),
           force_v(), P.bubble_v, P.vin_v, s_plunger_um, s_plunger_um - s_dose_from_um, c ? dispense_plan_total_um(&c->plan) : 0,
           deadline, c && c->is_calibrating ? "true" : "false", s_lost, (int)s_len, s_items);
    fflush(stdout);
    s_len = 0;
    s_count = s_lost = 0;
}

static void on_cycle(void) {
    s_plunger_um = fmax(s_plunger_um, P.car_um);
    /* Un comando que llega en el ciclo en que se detiene el motor se pierde (iEV_TARGET_REACHED gana):
     * al parar por un cambio de estado se dejan pasar dos ciclos con el motor quieto. */
    static int s_settle;
    s_settle = (s_changed && !P.moving) ? s_settle + 1 : 0;
    if (P.us < s_run_until_us && !(s_stop_on_change && s_changed && (P.moving || s_settle > 2))) return;
    if (s_replying) reply();

    char line[256];
    while (fgets(line, sizeof(line), stdin)) {
        line[strcspn(line, "\r\n")] = '\0';
        char key[32];
        double v;
        unsigned long ms;
        int on_change;
        if (!strncmp(line, "cmd ", 4)) {
            CmdDispatchResult_t r = cmd_dispatch_string(line + 4, CMD_SRC_SERIAL, 0);
            if (item_begin("cmd")) {
                item_field("text", line + 4);
                item_field("reason", r.reason);
                item_end();
            }
        } else if (sscanf(line, "set %31s %lf", key, &v) == 2) {
            if (!apply_setting(key, v)) fprintf(stderr, "clave desconocida: %s\n", key);
        } else if (sscanf(line, "run %lu %d", &ms, &on_change) == 2) {
            s_run_until_us = P.us + (uint64_t)ms * 1000;
            s_stop_on_change = on_change;
            s_changed = false;
            s_replying = true;
            return;
        }
    }
    exit(0);
}

int main(void) {
    cmd_gate_init();
    Pump_SelectSyringe(19.13f, 20.0f); /* la del arranque: core0_main.c */
    P.enc_true = (long)floor(P.car_um / calc_um_per_pulse(true));
    core1_main();
}
