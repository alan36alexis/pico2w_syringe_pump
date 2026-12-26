#include "crosscore_logger.h"
#include "system_events.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define PSI_TO_MMHG 51.7149f

LogFilterConfig_t g_log_filter = {
    .show_tgt = true,
    .show_cfg = true,
    .show_kin = false,
    .show_prf = false,
    .show_fsm = true,
    .show_adc = false,
    .show_prg = false,
    .show_enc = false,
    .show_mtr = true,
    .show_hws = false,
    .show_net = true,
    .show_sys = true,
    .show_cmd = true,
    .show_dbg = true,
    .show_app = true,
    .show_ui  = true,
    .show_tst = true
};

// Categorías filtrables. Varias pueden compartir el mismo flag.
static const struct {
    const char *tag;
    bool       *flag;
} LOG_CATEGORIES[] = {
    { "TGT", &g_log_filter.show_tgt },
    { "CFG", &g_log_filter.show_cfg },
    { "KIN", &g_log_filter.show_kin },
    { "PRF", &g_log_filter.show_prf },
    { "FSM", &g_log_filter.show_fsm },
    { "ADC", &g_log_filter.show_adc },
    { "PRG", &g_log_filter.show_prg },
    { "ENC", &g_log_filter.show_enc },
    { "MTR", &g_log_filter.show_mtr },
    { "MOT", &g_log_filter.show_mtr },
    { "TMC", &g_log_filter.show_mtr },
    { "HWS", &g_log_filter.show_hws },
    { "NET", &g_log_filter.show_net },
    { "SYS", &g_log_filter.show_sys },
    { "CMD", &g_log_filter.show_cmd },
    { "DBG", &g_log_filter.show_dbg },
    { "APP", &g_log_filter.show_app },
    { "UI",  &g_log_filter.show_ui  },
    { "TST", &g_log_filter.show_tst },
};
#define LOG_CATEGORY_COUNT (sizeof(LOG_CATEGORIES) / sizeof(LOG_CATEGORIES[0]))

bool log_filter_set(const char *hdr, bool state) {
    bool all = (strcmp(hdr, "ALL") == 0);
    bool found = false;
    for (size_t i = 0; i < LOG_CATEGORY_COUNT; i++) {
        if (all || strcmp(hdr, LOG_CATEGORIES[i].tag) == 0) {
            *LOG_CATEGORIES[i].flag = state;
            found = true;
        }
    }
    return found;
}

bool log_filter_is_enabled(const char *tag) {
    if (!tag || tag[0] == '!') return true; // Alarms and errors are never silenced
    for (size_t i = 0; i < LOG_CATEGORY_COUNT; i++) {
        if (strcmp(tag, LOG_CATEGORIES[i].tag) == 0) return *LOG_CATEGORIES[i].flag;
    }
    return true;
}

static Core1State_t s_prev_fsm_state = (Core1State_t)0;

void logger_send_heartbeat(uint32_t count) {
    CORE1_EMIT(EV_SYS_HEARTBEAT, param, count);
}

void logger_send_pressure_update(float psi) {
    DtoForce_t dto = { .psi = psi, .mmhg = psi * PSI_TO_MMHG };
    CORE1_EMIT(EV_ACT_PRESSURE, force, dto);
}

void logger_send_pressure_alert(float psi) {
    DtoForce_t dto = { .psi = psi, .mmhg = psi * PSI_TO_MMHG };
    CORE1_EMIT(EV_ACT_PRESSURE_OCC, force, dto);
}

void logger_send_pressure_safe(float psi) {
    DtoForce_t dto = { .psi = psi, .mmhg = psi * PSI_TO_MMHG };
    CORE1_EMIT(EV_ACT_PRESSURE, force, dto);
}

void logger_send_motor_moving(void)     { /* covered by EV_APP_FSM_STATE */ }
void logger_send_motor_stopped(void)    { /* covered by EV_APP_FSM_STATE */ }
void logger_send_motor_retracting(void) { /* covered by EV_APP_FSM_STATE */ }

void logger_send_motor_start_hit(void) {
    CORE1_EMIT(EV_ACT_LSW_END, param, (uint32_t)0);
}

void logger_send_motor_end_hit(void) {
    CORE1_EMIT(EV_ACT_LSW_END, param, (uint32_t)1);
}

void logger_send_motor_stall(uint16_t stall) {
    DtoTmcStatus_t dto = { .stall_count = stall };
    CORE1_EMIT(EV_TMC_STALL, tmc, dto);
}

void logger_send_drv_status_error(uint16_t stall, uint32_t drv_status, uint32_t gstat) {
    (void)stall; (void)drv_status; (void)gstat;
    // Replaced by direct CORE1_EMIT with parsed flags in core1_main.c
}

void logger_send_uart_init_ok(uint32_t ioin)          { (void)ioin;   /* startup diagnostic */ }
void logger_send_uart_init_microsteps_read(uint16_t m) { (void)m;      /* startup diagnostic */ }
void logger_send_pins_init_mode(void)                  {               /* startup diagnostic */ }

void logger_send_uart_init_fail(void) {
    DtoAlarm_t dto = { .severity = 3, .alarm_id = EV_ALARM_DRV_FAULT };
    CORE1_EMIT(EV_ALARM_DRV_FAULT, alarm, dto);
}

void logger_send_string(const char *fmt, ...) {
    DtoDebugStr_t dto = {0};
    va_list args;
    va_start(args, fmt);
    vsnprintf(dto.buf, sizeof(dto.buf), fmt, args);
    va_end(args);
    CORE1_EMIT(EV_DBG_STRING, dbg_str, dto);
}

void logger_send_encoder_count(int32_t count, float position_mm, float travel_pct) {
    DtoMotion_t dto = { .encoder_count = count, .position_mm = position_mm, .travel_pct = travel_pct };
    CORE1_EMIT(EV_MOT_ENCODER, motion, dto);
}

void logger_send_encoder_indep_counts(int32_t count_a, int32_t count_b) {
    (void)count_a; (void)count_b; /* no EDA event for independent channel counts */
}

void logger_send_encoder_speed(float actual_ums, float target_ums) {
    DtoMotion_t dto = { .encoder_speed_ums = actual_ums, .target_speed_ums = target_ums };
    CORE1_EMIT(EV_MOT_SPEED, motion, dto);
}

void logger_send_speed_warning(float expected_ums, float actual_ums) {
    DtoMotion_t dto = { .target_speed_ums = expected_ums, .encoder_speed_ums = actual_ums };
    CORE1_EMIT(EV_MOT_SPEED_WARN, motion, dto);
}

void logger_send_correction_applied(float correction_um) {
    DtoMotion_t dto = { .correction_um = correction_um };
    CORE1_EMIT(EV_MOT_CORRECTION, motion, dto);
}

void logger_send_motor_progress(float pct, float position_mm, float travel_pct) {
    DtoMotion_t dto = { .progress_pct = pct, .position_mm = position_mm, .travel_pct = travel_pct };
    CORE1_EMIT(EV_MOT_PROGRESS, motion, dto);
}

void logger_send_fsm_state(Core1State_t state) {
    DtoFsm_t dto = {
        .state_from = (uint16_t)s_prev_fsm_state,
        .state_to   = (uint16_t)state,
        .session_id = 0
    };
    CORE1_EMIT(EV_APP_FSM_STATE, fsm, dto);
    s_prev_fsm_state = state;
}

void logger_send_alarm(SystemEventID_t id, uint8_t severity, Core1State_t state, float param) {
    DtoAlarm_t dto = {
        .alarm_id  = id,
        .severity  = severity,
        .fsm_state = (uint16_t)state,
        .param_f   = param
    };
    CORE1_EMIT(id, alarm, dto);
}
