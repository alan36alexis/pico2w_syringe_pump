#include "syringe_pump_api.h"
#include "cmd_gate.h"
#include "config_manager.h"
#include "crosscore_cmd.h"
#include "system_config.h"
#include "core1_main.h"
#include "serial_consumer.h"
#include <math.h>
#include <stdio.h>

// Encabezado de mensaje: respeta la longitud estándar de 3 caracteres de los headers del firmware ([ADC], [FSM], [CFG], etc.)
#ifndef PUMP_LOG_HDR
#define PUMP_LOG_HDR "[ADC]:"
#endif

#define PI 3.1415926535f

static PumpContext_t ctx;
static SyringeProfile_t current_syringe;
static bool syringe_selected = false;
static float syringe_area_mm2 = 0.0f;

// --- Internal Math & Kinematics ---

float Pump_MlToUm(float volume_ml, float area_mm2) {
    if (!isfinite(volume_ml) || !isfinite(area_mm2) ||
        volume_ml < 0.0f || area_mm2 <= 0.0f) return 0.0f;
    // Volume in mm^3
    float volume_mm3 = volume_ml * 1000.0f;
    // Length in mm
    float length_mm = volume_mm3 / area_mm2;
    // Length in um
    return length_mm * 1000.0f;
}

float Pump_MlPerSecondToUmPerSecond(float rate_ml_s, float area_mm2) {
    return Pump_MlToUm(rate_ml_s, area_mm2);
}

float Pump_MlPerHourToUmPerSecond(float rate_ml_h, float area_mm2) {
    if (!isfinite(rate_ml_h) || rate_ml_h < 0.0f) return 0.0f;
    return Pump_MlPerSecondToUmPerSecond(rate_ml_h / 3600.0f, area_mm2);
}

// --- API Implementation ---

void Pump_Init(void) {
    ctx.target_volume_ml = 0.0f;
    ctx.infused_volume_ml = 0.0f;
    ctx.current_rate_ml_h = 0.0f;
    ctx.current_pressure_mmhg = 0.0f;
    ctx.occlusion_threshold_mmhg = OCC_THRESHOLD_L3_MMHG;
    ctx.elapsed_time_s = 0.0f;
    ctx.state = PUMP_STATE_STOPPED;
    
    ctx.alarms.occlusion = false;
    ctx.alarms.near_end_of_infusion = false;
    ctx.alarms.end_of_infusion = false;
    ctx.alarms.bubble_in_line = false;
    ctx.alarms.syringe_empty = false;
    ctx.alarms.system_error = false;
    
    syringe_selected = false;
}

bool Pump_SelectSyringe(float internal_diameter_mm, float max_capacity_ml) {
    if (internal_diameter_mm <= 0.0f || max_capacity_ml <= 0.0f) {
        return false;
    }
    current_syringe.internal_diameter_mm = internal_diameter_mm;
    current_syringe.max_capacity_ml = max_capacity_ml;
    
    float radius_mm = internal_diameter_mm / 2.0f;
    syringe_area_mm2 = PI * radius_mm * radius_mm;
    
    syringe_selected = true;
    Pump_SyncKvo(); // La velocidad de KVO depende del área
    return true;
}

void Pump_ResetSyringe(void) {
    if (ctx.state != PUMP_STATE_STOPPED) {
        Pump_Stop();
    }
    
    syringe_selected = false;
    current_syringe.internal_diameter_mm = 0.0f;
    current_syringe.max_capacity_ml = 0.0f;
    syringe_area_mm2 = 0.0f;
    Pump_SyncKvo();
    
    ctx.target_volume_ml = 0.0f;
    ctx.infused_volume_ml = 0.0f;
    ctx.current_rate_ml_h = 0.0f;
    ctx.elapsed_time_s = 0.0f;
    ctx.state = PUMP_STATE_STOPPED;
    
    ctx.alarms.near_end_of_infusion = false;
    ctx.alarms.end_of_infusion = false;
    ctx.alarms.syringe_empty = false;
}

bool Pump_Mode_Continuous(float rate_ml_h) {
    if (!syringe_selected) return false;
    // IEC bounds validation (e.g., minimum 0.01 mL/h, maximum 2000 mL/h)
    if (rate_ml_h < 0.01f || rate_ml_h > 2000.0f) return false;
    
    float velocity_ums = Pump_MlPerHourToUmPerSecond(rate_ml_h, syringe_area_mm2);
    float remaining_ml = current_syringe.max_capacity_ml - ctx.infused_volume_ml;
    
    if (remaining_ml <= 0.0f) return false;
    float target_um = Pump_MlToUm(remaining_ml, syringe_area_mm2);
    
    ctx.target_volume_ml = current_syringe.max_capacity_ml; // Infuse until empty
    ctx.current_rate_ml_h = rate_ml_h;
    ctx.state = PUMP_STATE_INFUSING_CONTINUOUS;
    
    // Command Core 1 to execute movement
    return cmd_send_move_linear_um(target_um, velocity_ums);
}

bool Pump_Mode_Bolus(float bolus_volume_ml, float bolus_rate_ml_h) {
    if (!syringe_selected) return false;
    if (bolus_volume_ml <= 0.0f || bolus_rate_ml_h <= 0.0f) return false;
    
    float remaining_in_syringe = current_syringe.max_capacity_ml - ctx.infused_volume_ml;
    if (bolus_volume_ml > remaining_in_syringe) return false; // Cannot bolus more than available

    float velocity_ums = Pump_MlPerHourToUmPerSecond(bolus_rate_ml_h, syringe_area_mm2);
    float target_um = Pump_MlToUm(bolus_volume_ml, syringe_area_mm2);
    
    // In bolus mode, the target volume is just the bolus size added to current infused
    ctx.target_volume_ml = ctx.infused_volume_ml + bolus_volume_ml;
    ctx.current_rate_ml_h = bolus_rate_ml_h;
    ctx.state = PUMP_STATE_INFUSING_BOLUS;
    
    return cmd_send_move_linear_um(target_um, velocity_ums);
}

bool Pump_Mode_Purge(void) {
    if (!syringe_selected) return false;
    
    float purge_rate = PURGE_FLOW_RATE_MLH;
    float purge_volume = PURGE_VOLUME_ML;
    
    float velocity_ums = Pump_MlPerHourToUmPerSecond(purge_rate, syringe_area_mm2);
    float target_um = Pump_MlToUm(purge_volume, syringe_area_mm2);
    
    ctx.state = PUMP_STATE_PURGING;
    ctx.current_rate_ml_h = purge_rate;
    
    return cmd_send_move_linear_um(target_um, velocity_ums);
}

bool Pump_Mode_KVO(void) {
    if (!cmd_gate_execute(PUMP_ACTION_START_KVO, Pump_GetKvoVelocityUms(), 0.0f)) return false;
    ctx.state = PUMP_STATE_KVO;
    ctx.current_rate_ml_h = Pump_GetKvoRate();
    return true;
}

float Pump_GetKvoRate(void) {
    return (float)g_sys_config.kvo_rate_dml_h / 10.0f;
}

float Pump_GetKvoVelocityUms(void) {
    return syringe_selected ? Pump_MlPerHourToUmPerSecond(Pump_GetKvoRate(), syringe_area_mm2) : 0.0f;
}

bool Pump_IsKvoVelocity(float velocity_ums) {
    // Margen de 1 %: el comando trae la velocidad redondeada
    const float per_dml_h = Pump_MlPerHourToUmPerSecond(0.1f, syringe_area_mm2);
    return syringe_selected && velocity_ums >= per_dml_h * KVO_RATE_MIN_DMLH * 0.99f &&
           velocity_ums <= per_dml_h * KVO_RATE_MAX_DMLH * 1.01f;
}

void Pump_SyncKvo(void) {
    cmd_send_set_kvo(g_sys_config.kvo_enabled != 0, Pump_GetKvoVelocityUms());
}

bool Pump_SetKvo(bool enabled, float rate_ml_h) {
    const float dml_h = roundf(rate_ml_h * 10.0f);
    if (!(dml_h >= KVO_RATE_MIN_DMLH && dml_h <= KVO_RATE_MAX_DMLH)) return false;
    config_store_kvo(enabled, (uint8_t)dml_h);
    Pump_SyncKvo();
    serial_log("CFG", "kvo=%s q=%.1f", enabled ? "ON" : "OFF", Pump_GetKvoRate());
    return true;
}

bool Pump_Stop(void) {
    ctx.state = PUMP_STATE_STOPPED;
    ctx.current_rate_ml_h = 0.0f;
    return cmd_send_stop_motor();
}

// --- Security and Monitoring ---

void Pump_SetOcclusionThreshold(uint8_t level) {
    // 4 levels mapping 225 to 975 mmHg
    switch(level) {
        case 0: ctx.occlusion_threshold_mmhg = OCC_THRESHOLD_L0_MMHG; break;
        case 1: ctx.occlusion_threshold_mmhg = OCC_THRESHOLD_L1_MMHG; break;
        case 2: ctx.occlusion_threshold_mmhg = OCC_THRESHOLD_L2_MMHG; break;
        case 3:
        default: ctx.occlusion_threshold_mmhg = OCC_THRESHOLD_L3_MMHG; break;
    }
}

uint16_t Pump_ReadOcclusionSensor(void) {
    uint16_t raw_val = core1_get_occlusion_adc_raw();
    float voltage = (float)raw_val * 3.3f / (float)(1 << 12);
    serial_log("ADC", "raw=%u v=%.2f", raw_val, voltage);
    return raw_val;
}

void Pump_CheckAlarms(void) {
    // 1. Occlusion validation
    if (ctx.current_pressure_mmhg >= ctx.occlusion_threshold_mmhg) {
        if (!ctx.alarms.occlusion) {
            ctx.alarms.occlusion = true;
            Pump_Stop(); // Critical safety: stop immediately
            ctx.state = PUMP_STATE_ALARM;
        }
    } else {
        ctx.alarms.occlusion = false;
    }
    
    // 2. Near end of infusion (Last 10%)
    if (ctx.target_volume_ml > 0.0f) {
        float remaining_ml = ctx.target_volume_ml - ctx.infused_volume_ml;
        if (remaining_ml > 0.0f && remaining_ml <= (ctx.target_volume_ml * 0.10f)) {
            ctx.alarms.near_end_of_infusion = true;
        } else {
            ctx.alarms.near_end_of_infusion = false;
        }
        
        // 3. End of infusion
        if (ctx.infused_volume_ml >= ctx.target_volume_ml) {
            if (!ctx.alarms.end_of_infusion) {
                ctx.alarms.end_of_infusion = true;
                // El paso a KVO lo decide la FSM de Core 1 (config_kvo)
            }
        } else {
            ctx.alarms.end_of_infusion = false;
        }
    }
    
    // 4. Syringe exactly empty safety check
    if (ctx.infused_volume_ml >= current_syringe.max_capacity_ml && syringe_selected) {
        ctx.alarms.syringe_empty = true;
        Pump_Stop(); // Must stop if physical limit reached
        ctx.state = PUMP_STATE_ALARM;
    }
}

void Pump_UpdatePressure(float pressure_mmhg) {
    ctx.current_pressure_mmhg = pressure_mmhg;
    Pump_CheckAlarms();
}

void Pump_UpdateInfusedVolume(float delta_ml) {
    ctx.infused_volume_ml += delta_ml;
    Pump_CheckAlarms();
}

void Pump_Tick(uint32_t delta_ms) {
    if (delta_ms == 0) return;
    
    // Only accumulate volume and time if we are actually pumping
    if (ctx.state == PUMP_STATE_INFUSING_CONTINUOUS ||
        ctx.state == PUMP_STATE_INFUSING_BOLUS ||
        ctx.state == PUMP_STATE_PURGING ||
        ctx.state == PUMP_STATE_KVO) {
        
        float delta_s = (float)delta_ms / 1000.0f;
        ctx.elapsed_time_s += delta_s;
        
        // current_rate_ml_h is in mL/h. Convert to mL/s.
        float rate_ml_s = ctx.current_rate_ml_h / 3600.0f;
        float delta_ml = rate_ml_s * delta_s;
        
        Pump_UpdateInfusedVolume(delta_ml);
    }
}

// --- Telemetry (IoT) ---

void Pump_GetTelemetryJSON(char* json_buffer, size_t max_len) {
    float remaining_ml = ctx.target_volume_ml - ctx.infused_volume_ml;
    if (remaining_ml < 0.0f) remaining_ml = 0.0f;
    
    float time_remaining_h = 0.0f;
    if (ctx.current_rate_ml_h > 0.0f && 
       (ctx.state == PUMP_STATE_INFUSING_CONTINUOUS || 
        ctx.state == PUMP_STATE_INFUSING_BOLUS || 
        ctx.state == PUMP_STATE_KVO)) {
        time_remaining_h = remaining_ml / ctx.current_rate_ml_h;
    }
    
    snprintf(json_buffer, max_len,
        "{\"vol_inf\":%.2f,"
        "\"vol_tgt\":%.2f,"
        "\"rate\":%.2f,"
        "\"t_ela_s\":%.1f,"
        "\"t_rem_h\":%.2f,"
        "\"pres\":%.1f,"
        "\"st\":%d,"
        "\"alm\":{\"occ\":%d,\"near\":%d,\"end\":%d,\"bub\":%d,\"emp\":%d,\"err\":%d}}",
        ctx.infused_volume_ml, 
        ctx.target_volume_ml, 
        ctx.current_rate_ml_h, 
        ctx.elapsed_time_s,
        time_remaining_h, 
        ctx.current_pressure_mmhg,
        (int)ctx.state,
        (int)ctx.alarms.occlusion, 
        (int)ctx.alarms.near_end_of_infusion, 
        (int)ctx.alarms.end_of_infusion,
        (int)ctx.alarms.bubble_in_line, 
        (int)ctx.alarms.syringe_empty, 
        (int)ctx.alarms.system_error);
}

const PumpContext_t* Pump_GetContext(void) {
    return &ctx;
}
