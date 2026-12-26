#include "cmd_dispatcher.h"
#include "cmd_gate.h"
#include "crosscore_cmd.h"
#include "crosscore_logger.h"
#include "config_manager.h"
#include "mqtt_client.h"
#include "core0_main.h"
#include "core1_main.h"
#include "syringe_pump_api.h"
#include "system_config.h"
#include "system_queues.h"
#include "serial_consumer.h"
#include "pico/cyw43_arch.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Sentinel for action_id when a low-level / system command bypasses the FSM enum.
#define CMD_ACTION_LOWLEVEL 0xFF

static inline void print_fsm_rejected(void) {
    serial_log("CMD", "err=rejected st=%s", get_state_name(cmd_gate_get_fsm_state()));
}

static CmdDispatchResult_t dispatch_result(bool ok, const char *reason,
                                            CmdSource_t src, uint8_t action_id) {
    DtoManualOp_t op = {
        .source      = (uint16_t)src,
        .accepted    = ok ? 1u : 0u,
        .reject_code = ok ? 0u : 1u,
        .fsm_from    = 0,
        .fsm_to      = 0,
        .action_id   = action_id,
    };
    CORE0_EMIT(EV_APP_CMD_EXECUTED, manual_op, op);
    return (CmdDispatchResult_t){ .accepted = ok, .reason = reason };
}

static CmdDispatchResult_t set_log_filter(const char *hdr, bool state, CmdSource_t src) {
    bool ok = log_filter_set(hdr, state);
    if (ok) serial_log("CMD", "log=%s on=%d", hdr, state ? 1 : 0);
    else    serial_log("CMD", "err=no_category log=%s", hdr);
    return dispatch_result(ok, ok ? "ok" : "bad_format", src, CMD_ACTION_LOWLEVEL);
}

// Lee hasta max números separados por comas. Retorna cuántos leyó, o -1 si hay texto de más,
// un campo vacío, un valor no finito o más de max.
static int parse_floats(const char *s, float *out, int max) {
    for (int n = 0; n < max; n++) {
        char *end;
        out[n] = strtof(s, &end);
        if (end == s || !isfinite(out[n])) return -1;
        while (isspace((unsigned char)*end)) end++;
        if (*end == '\0') return n + 1;
        if (*end != ',') return -1;
        s = end + 1;
    }
    return -1;
}

CmdDispatchResult_t cmd_dispatch_string(const char *str, CmdSource_t src, int32_t cid) {
    (void)cid;  // ACK correlation is the caller's responsibility

    // ------------------------------------------------------------------
    // STOP — unconditional early exit (safety invariant: never gated by FSM)
    // Check stop_imm before stop because stop_imm starts with "stop".
    // ------------------------------------------------------------------
    if (strncmp(str, "stop_imm", 8) == 0 || strncmp(str, "STOP_IMM", 8) == 0 ||
        strncmp(str, "stop",     4) == 0 || strncmp(str, "STOP",     4) == 0) {
        bool ok = cmd_gate_execute(PUMP_ACTION_STOP, 0.0f, 0.0f);
        return dispatch_result(ok, ok ? "ok" : "queue_full", src, (uint8_t)PUMP_ACTION_STOP);
    }

    // ------------------------------------------------------------------
    // FSM commands — validated against current Core 1 state via cmd_gate
    // ------------------------------------------------------------------
    if (strncmp(str, "fsm_home,", 9) == 0) {
        bool ok = cmd_gate_execute(PUMP_ACTION_HOME, (float)atof(str + 9), 0.0f);
        if (!ok) print_fsm_rejected();
        return dispatch_result(ok, ok ? "ok" : "invalid_state", src, (uint8_t)PUMP_ACTION_HOME);
    }
    if (strncmp(str, "fsm_search,", 11) == 0) {
        bool ok = cmd_gate_execute(PUMP_ACTION_SEARCH_SYRINGE, (float)atof(str + 11), 0.0f);
        if (!ok) print_fsm_rejected();
        return dispatch_result(ok, ok ? "ok" : "invalid_state", src, (uint8_t)PUMP_ACTION_SEARCH_SYRINGE);
    }
    if (strncmp(str, "fsm_dispense,", 13) == 0) {
        // fsm_dispense,<um_1>,<um/s_1>[,...,<um_5>,<um/s_5>]
        float v[2 * DISPENSE_MAX_SEGMENTS];
        int n = parse_floats(str + 13, v, 2 * DISPENSE_MAX_SEGMENTS);
        DispensePlan_t plan = {0};
        if (n > 0 && n % 2 == 0) {
            plan.count = (uint32_t)n / 2;
            for (uint32_t i = 0; i < plan.count; i++) {
                plan.seg[i].um  = v[2 * i];
                plan.seg[i].ums = v[2 * i + 1];
            }
        }
        const char *reason = cmd_gate_start_dispense(&plan);
        bool ok = strcmp(reason, "ok") == 0;
        if (strcmp(reason, "invalid_state") == 0) print_fsm_rejected();
        else if (!ok) serial_log("CMD", "err=%s cmd=fsm_dispense", reason);
        return dispatch_result(ok, reason, src, (uint8_t)PUMP_ACTION_START_DISPENSE);
    }
    if (strncmp(str, "fsm_kvo", 7) == 0 && (str[7] == '\0' || str[7] == ',')) {
        // fsm_kvo[,<um/s>]: sin velocidad usa el caudal de config_kvo
        float vel = Pump_GetKvoVelocityUms();
        if (str[7] == ',' && (parse_floats(str + 8, &vel, 1) != 1 || !Pump_IsKvoVelocity(vel))) {
            serial_log("CMD", "err=format cmd=fsm_kvo");
            return dispatch_result(false, "bad_format", src, (uint8_t)PUMP_ACTION_START_KVO);
        }
        bool ok = cmd_gate_execute(PUMP_ACTION_START_KVO, vel, 0.0f);
        if (!ok) print_fsm_rejected();
        return dispatch_result(ok, ok ? "ok" : "invalid_state", src, (uint8_t)PUMP_ACTION_START_KVO);
    }
    if (strncmp(str, "fsm_search_eot", 14) == 0) {
        bool ok = cmd_gate_execute(PUMP_ACTION_SEARCH_EOT, 0.0f, 0.0f);
        if (!ok) print_fsm_rejected();
        return dispatch_result(ok, ok ? "ok" : "invalid_state", src, (uint8_t)PUMP_ACTION_SEARCH_EOT);
    }
    if (strncmp(str, "fsm_reset", 9) == 0) {
        bool ok = cmd_gate_execute(PUMP_ACTION_RESET, 0.0f, 0.0f);
        return dispatch_result(ok, ok ? "ok" : "queue_full", src, (uint8_t)PUMP_ACTION_RESET);
    }
    if (strncmp(str, "fsm_cont", 8) == 0) {
        bool ok = cmd_gate_execute(PUMP_ACTION_CONTINUE_DISPENSE, 0.0f, 0.0f);
        if (!ok) print_fsm_rejected();
        return dispatch_result(ok, ok ? "ok" : "invalid_state", src, (uint8_t)PUMP_ACTION_CONTINUE_DISPENSE);
    }
    if (strncmp(str, "fsm_occ_rel", 11) == 0) {
        bool ok = cmd_gate_execute(PUMP_ACTION_OCC_RELEASE, 0.0f, 0.0f);
        if (!ok) print_fsm_rejected();
        return dispatch_result(ok, ok ? "ok" : "invalid_state", src, (uint8_t)PUMP_ACTION_OCC_RELEASE);
    }
    if (strncmp(str, "fsm_resume", 10) == 0) {
        bool ok = cmd_gate_execute(PUMP_ACTION_RESUME, 0.0f, 0.0f);
        if (!ok) print_fsm_rejected();
        return dispatch_result(ok, ok ? "ok" : "invalid_state", src, (uint8_t)PUMP_ACTION_RESUME);
    }
    if (strncmp(str, "fsm_calibrate", 13) == 0) {
        // Velocidades opcionales: fsm_calibrate[,vel_move[,vel_seek]] (0 = default)
        float calib_vel_move = 0.0f, calib_vel_seek = 0.0f;
        if (str[13] == ',') {
            calib_vel_move = (float)atof(str + 14);
            const char *sep = strchr(str + 14, ',');
            if (sep) calib_vel_seek = (float)atof(sep + 1);
        }
        bool ok = cmd_gate_execute(PUMP_ACTION_CALIBRATE, calib_vel_move, calib_vel_seek);
        if (!ok) print_fsm_rejected();
        return dispatch_result(ok, ok ? "ok" : "invalid_state", src, (uint8_t)PUMP_ACTION_CALIBRATE);
    }
    if (strncmp(str, "fsm_enc_reset", 13) == 0) {
        // Utilitario: pone en cero la cuenta del encoder. No pasa por el gate
        // ni cambia el estado de la FSM.
        bool ok = cmd_send_enc_reset();
        return dispatch_result(ok, ok ? "ok" : "queue_full", src, CMD_ACTION_LOWLEVEL);
    }

    // ------------------------------------------------------------------
    // Low-level motor commands (bypass FSM state validation)
    // ------------------------------------------------------------------
    bool home_start = strncmp(str, "home_start,", 11) == 0;
    if (home_start || strncmp(str, "home_end,", 9) == 0) {
        // Con velocidad 0 usan la de homing, igual que fsm_home
        float vel;
        if (parse_floats(str + (home_start ? 11 : 9), &vel, 1) != 1 || vel < 0.0f) {
            serial_log("CMD", "err=format cmd=%s", home_start ? "home_start" : "home_end");
            return dispatch_result(false, "bad_format", src, CMD_ACTION_LOWLEVEL);
        }
        if (vel == 0.0f) vel = FSM_HOME_VELOCITY_UMS;
        bool ok = home_start ? cmd_send_home_start(vel) : cmd_send_home_end(vel);
        return dispatch_result(ok, ok ? "ok" : "queue_full", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "nsteps,", 7) == 0) {
        char tmp[64];
        strncpy(tmp, str + 7, sizeof(tmp) - 1);
        tmp[sizeof(tmp) - 1] = '\0';
        char *comma = strchr(tmp, ',');
        if (!comma) {
            serial_log("CMD", "err=format cmd=nsteps");
            return dispatch_result(false, "bad_format", src, CMD_ACTION_LOWLEVEL);
        }
        *comma = '\0';
        bool ok = cmd_send_move_nsteps((int32_t)atoi(tmp), (float)atof(comma + 1));
        return dispatch_result(ok, ok ? "ok" : "queue_full", src, CMD_ACTION_LOWLEVEL);
    }

    // ------------------------------------------------------------------
    // Log filter & Telemetry utilities
    // ------------------------------------------------------------------
    if (strcmp(str, "adc") == 0 || strcmp(str, "read_adc") == 0 ||
        strcmp(str, "ADC") == 0 || strcmp(str, "READ_ADC") == 0) {
        uint16_t raw = core1_get_occlusion_adc_raw();
        float volt = (float)raw * 3.3f / 4095.0f;
        serial_log("CMD", "adc=%u v=%.3f", raw, volt);
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "log_en,", 7) == 0) {
        return set_log_filter(str + 7, true, src);
    }
    if (strncmp(str, "log_dis,", 8) == 0) {
        return set_log_filter(str + 8, false, src);
    }

    // ------------------------------------------------------------------
    // Wi-Fi Profiles & Scan Commands
    // ------------------------------------------------------------------
    if (strncmp(str, "wifi_add,", 9) == 0) {
        char tmp[140];
        strncpy(tmp, str + 9, sizeof(tmp) - 1);
        tmp[sizeof(tmp) - 1] = '\0';
        char *p_ssid = tmp;
        char *p_pass = strchr(p_ssid, ',');
        if (!p_pass) {
            serial_log("CFG", "err=format cmd=wifi_add");
            return dispatch_result(false, "bad_format", src, CMD_ACTION_LOWLEVEL);
        }
        *p_pass = '\0';
        p_pass++;
        char *p_ip = strchr(p_pass, ',');
        char *p_port_str = NULL;
        if (p_ip) {
            *p_ip = '\0';
            p_ip++;
            p_port_str = strchr(p_ip, ',');
            if (p_port_str) {
                *p_port_str = '\0';
                p_port_str++;
            }
        }
        uint16_t port = (p_port_str && p_port_str[0] != '\0') ? (uint16_t)atoi(p_port_str) : 1883;
        bool ok = config_wifi_profile_add(p_ssid, p_pass, p_ip, port);
        if (ok) {
            wifi_manager_notify();
        }
        return dispatch_result(ok, ok ? "ok" : "err", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "wifi_del,", 9) == 0) {
        bool ok = config_wifi_profile_del(str + 9);
        if (ok) {
            wifi_manager_notify();
        }
        return dispatch_result(ok, ok ? "ok" : "err", src, CMD_ACTION_LOWLEVEL);
    }
    if (strcmp(str, "wifi_list") == 0 || strcmp(str, "WIFI_LIST") == 0) {
        WifiProfile_t profiles[MAX_WIFI_PROFILES];
        int count = config_wifi_profile_get_all(profiles, MAX_WIFI_PROFILES);
        serial_log("CFG", "prof=%d/%d ssid='%s' ip=%s:%d",
                   count, MAX_WIFI_PROFILES,
                   g_sys_config.wifi_ssid, g_sys_config.mqtt_ip, g_sys_config.mqtt_port);
        for (int i = 0; i < count; i++) {
            serial_log("CFG", "n=%d/%d ssid='%s' sec=%s ip=%s:%d",
                   i + 1, count,
                   profiles[i].ssid,
                   (profiles[i].pass[0] != '\0') ? "WPA2" : "OPEN",
                   profiles[i].mqtt_ip,
                   profiles[i].mqtt_port);
        }
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strcmp(str, "wifi_scan") == 0 || strcmp(str, "WIFI_SCAN") == 0) {
        wifi_manager_scan_and_print();
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "wifi_connect,", 13) == 0) {
        const char *target_ssid = str + 13;
        wifi_manager_force_connect(target_ssid);
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }

    // ------------------------------------------------------------------
    // Legacy Configuration commands
    // ------------------------------------------------------------------
    if (strncmp(str, "config_wifi,", 12) == 0) {
        char tmp[128];
        strncpy(tmp, str + 12, sizeof(tmp) - 1);
        tmp[sizeof(tmp) - 1] = '\0';
        char *comma = strchr(tmp, ',');
        if (!comma) {
            serial_log("CFG", "err=format cmd=config_wifi");
            return dispatch_result(false, "bad_format", src, CMD_ACTION_LOWLEVEL);
        }
        *comma = '\0';
        config_set_wifi(tmp, comma + 1);
        wifi_manager_notify();
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "config_mqtt,", 12) == 0) {
        char tmp[64];
        strncpy(tmp, str + 12, sizeof(tmp) - 1);
        tmp[sizeof(tmp) - 1] = '\0';
        char *comma = strchr(tmp, ',');
        if (!comma) {
            serial_log("CFG", "err=format cmd=config_mqtt");
            return dispatch_result(false, "bad_format", src, CMD_ACTION_LOWLEVEL);
        }
        *comma = '\0';
        config_set_mqtt(tmp, (uint16_t)atoi(comma + 1));
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "set_ssid,", 9) == 0) {
        config_set_wifi_ssid(str + 9);
        wifi_manager_notify();
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "set_wpass,", 10) == 0) {
        config_set_wifi_pass(str + 10);
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "set_mqtt_ip,", 12) == 0) {
        config_set_mqtt_ip(str + 12);
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "set_mqtt_port,", 14) == 0) {
        config_set_mqtt_port((uint16_t)atoi(str + 14));
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "config_thresholds,", 18) == 0) {
        char tmp[64];
        strncpy(tmp, str + 18, sizeof(tmp) - 1);
        tmp[sizeof(tmp) - 1] = '\0';
        char *c1 = strchr(tmp, ',');
        if (!c1) {
            serial_log("CFG", "err=format cmd=config_thresholds");
            return dispatch_result(false, "bad_format", src, CMD_ACTION_LOWLEVEL);
        }
        *c1 = '\0';
        char *c2 = strchr(c1 + 1, ',');
        if (!c2) {
            serial_log("CFG", "err=format cmd=config_thresholds");
            return dispatch_result(false, "bad_format", src, CMD_ACTION_LOWLEVEL);
        }
        *c2 = '\0';
        float v_s = (float)atof(tmp);
        float v_o = (float)atof(c1 + 1);
        float v_r = (float)atof(c2 + 1);
        config_set_adc_thresholds(v_s, v_o, v_r);
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "set_syringe_thresh,", 19) == 0) {
        float v = (float)atof(str + 19);
        config_set_adc_thresholds(v, 0.0f, 0.0f);
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "set_occ_thresh,", 15) == 0) {
        float v = (float)atof(str + 15);
        config_set_adc_thresholds(0.0f, v, 0.0f);
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "set_occ_rel_thresh,", 19) == 0) {
        float v = (float)atof(str + 19);
        config_set_adc_thresholds(0.0f, 0.0f, v);
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "set_antibolus_auto,", 19) == 0) {
        bool auto_en = (atoi(str + 19) != 0);
        config_set_antibolus_mode(auto_en);
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "config_antibolus,", 17) == 0) {
        const char *val = str + 17;
        bool auto_en = true;
        if (strcmp(val, "manual") == 0 || strcmp(val, "0") == 0 || strcmp(val, "false") == 0) {
            auto_en = false;
        } else if (strcmp(val, "auto") == 0 || strcmp(val, "1") == 0 || strcmp(val, "true") == 0) {
            auto_en = true;
        } else {
            serial_log("CFG", "err=format cmd=config_antibolus");
            return dispatch_result(false, "bad_format", src, CMD_ACTION_LOWLEVEL);
        }
        config_set_antibolus_mode(auto_en);
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "config_kvo,", 11) == 0) {
        // config_kvo,<0|1>[,<mL/h>]: sin caudal conserva el que tenía
        float v[2] = { 0.0f, Pump_GetKvoRate() };
        int n = parse_floats(str + 11, v, 2);
        if (n < 1 || (v[0] != 0.0f && v[0] != 1.0f) || !Pump_SetKvo(v[0] == 1.0f, v[1])) {
            serial_log("CFG", "err=format cmd=config_kvo");
            return dispatch_result(false, "bad_format", src, CMD_ACTION_LOWLEVEL);
        }
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "config_save", 11) == 0) {
        config_manager_save(false);
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "config_info", 11) == 0) {
        serial_log("CFG", "prof=%d/%d ssid='%s' ip=%s:%d",
               g_sys_config.wifi_profile_count,
               MAX_WIFI_PROFILES,
               g_sys_config.wifi_ssid,
               g_sys_config.mqtt_ip,
               g_sys_config.mqtt_port);
        serial_log("CFG", "syr=%.2f occ=%.2f rel=%.2f abol=%s kvo=%s q=%.1f",
               g_sys_config.thresh_syringe_contact_v,
               g_sys_config.thresh_occlusion_v,
               g_sys_config.thresh_occ_release_v,
               g_sys_config.auto_antibolus_enabled ? "AUTO" : "MANUAL",
               g_sys_config.kvo_enabled ? "ON" : "OFF", Pump_GetKvoRate());
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }

    // ------------------------------------------------------------------
    // Network commands
    // ------------------------------------------------------------------
    if (strncmp(str, "reconnect", 9) == 0) {
        serial_log("NET", "wifi=RECONNECT");
        cyw43_arch_lwip_begin();
        cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
        cyw43_arch_lwip_end();
        mqtt_client_force_reconnect();
        wifi_manager_notify();
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "net_disable", 11) == 0) {
        config_set_wifi_enabled(false);
        mqtt_client_force_reconnect();
        cyw43_arch_disable_sta_mode();
        wifi_manager_notify();
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }
    if (strncmp(str, "net_enable", 10) == 0) {
        config_set_wifi_enabled(true);
        cyw43_arch_enable_sta_mode();
        wifi_manager_notify();
        return dispatch_result(true, "ok", src, CMD_ACTION_LOWLEVEL);
    }

    // ------------------------------------------------------------------
    // Legacy fallback: "target_um,velocity_ums"
    // ------------------------------------------------------------------
    {
        char tmp[64];
        strncpy(tmp, str, sizeof(tmp) - 1);
        tmp[sizeof(tmp) - 1] = '\0';
        char *comma = strchr(tmp, ',');
        if (comma) {
            *comma = '\0';
            float target = (float)atof(tmp);
            float vel    = (float)atof(comma + 1);
            bool ok = cmd_send_move_linear_um(target, vel);
            return dispatch_result(ok, ok ? "ok" : "queue_full", src, CMD_ACTION_LOWLEVEL);
        }
    }

    serial_log("CMD", "err=unknown cmd='%s'", str);
    return dispatch_result(false, "unknown_cmd", src, CMD_ACTION_LOWLEVEL);
}
