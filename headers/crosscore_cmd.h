#ifndef CROSSCORE_CMD_H
#define CROSSCORE_CMD_H

#include <stdint.h>
#include <stdbool.h>
#include "dispense_plan.h"
#include "pico/util/queue.h"

// Define the queue that will pass commands from Core 0 to Core 1
extern queue_t crosscore_cmd_queue;

// Command IDs
typedef enum {
    CMD_MOVE_LINEAR_UM = 0,
    CMD_STOP_MOTOR,
    CMD_MOVE_2PART_PROFILE,
    CMD_HOME_START,
    CMD_HOME_END,
    CMD_MOVE_NSTEPS,
    CMD_STOP_IMMEDIATE,
    CMD_HOME,
    CMD_SEARCH_SYRINGE,
    CMD_START_DISPENSE,
    CMD_SEARCH_EOT,
    CMD_RESET,
    CMD_CONTINUE_DISPENSE,
    CMD_OCC_RELEASE,
    CMD_RESUME_DISPENSE,
    CMD_CALIBRATE,
    CMD_ENC_RESET,
    CMD_SET_ADC_THRESHOLDS,
    CMD_SET_ANTIBOLUS_MODE,
    CMD_START_KVO,
    CMD_SET_KVO,
    // Add more commands here as needed
} Core1CmdID_t;

// Payload Struct (Union to save space)
typedef struct {
    Core1CmdID_t id;
    union {
        struct {
            float target_um;
            float target_velocity_ums;
        } move_linear;
        struct {
            float start_freq;
            uint32_t a_p1;
            float f_mid_accel;
            uint32_t a_p2;
            float f_target;
            uint32_t c_steps;
            uint32_t d_p1;
            float f_mid_decel;
            uint32_t d_p2;
            float f_end;
        } move_2part;
        struct {
            float target_velocity_ums;
        } move_home;
        struct {
            int32_t nsteps;
            float freq_hz;
        } move_nsteps;
        DispensePlan_t start_dispense;
        struct {
            float velocity_ums;
        } start_kvo;
        struct {
            bool  enabled;            /* Al terminar la dosis pasa a KVO */
            float velocity_ums;       /* 0 = sin jeringa seleccionada: no pasa a KVO */
        } kvo_config;
        struct {
            float move_velocity_ums;  /* Fase 1: buscar LSW_START (0 = default) */
            float seek_velocity_ums;  /* Fase 2: buscar LSW_END   (0 = default) */
        } calibrate;
        struct {
            float v_syringe_contact;  /* Umbral detección inicio jeringa (V) */
            float v_occlusion;        /* Umbral detección oclusión (V) */
            float v_occ_release;      /* Umbral alivio de presión (V) */
        } adc_thresholds;
        struct {
            bool auto_enabled;        /* Modo anti-bolus: true = automático, false = manual */
        } antibolus;
        uint32_t raw_data; // For arbitrary data
    } payload;
} Core1CmdMessage_t;

// Initialization function (called by Core 0 before starting scheduler)
void crosscore_cmd_init(void);

// Bloquea todo comando hacia Core 1 salvo STOP (secuencia de apagado).
void crosscore_cmd_set_lockout(bool enabled);

// Helper functions for Core 0 (Non-blocking)
bool cmd_send_move_linear_um(float target_um, float target_velocity_ums);
bool cmd_send_stop_motor(void);
bool cmd_send_move_2part_profile(float start_freq, uint32_t a_p1, float f_mid_accel,
                                 uint32_t a_p2, float f_target, uint32_t c_steps,
                                 uint32_t d_p1, float f_mid_decel, uint32_t d_p2,
                                 float f_end);
bool cmd_send_home_start(float target_velocity_ums);
bool cmd_send_home_end(float target_velocity_ums);
bool cmd_send_move_nsteps(int32_t nsteps, float freq_hz);
bool cmd_send_stop_immediate(void);

// FSM Commands
bool cmd_send_home(float velocity_ums);
bool cmd_send_search_syringe(float velocity_ums);
bool cmd_send_start_dispense(const DispensePlan_t *plan);
bool cmd_send_start_kvo(float velocity_ums);
bool cmd_send_search_eot(void);
bool cmd_send_reset(void);
bool cmd_send_continue_dispense(void);
bool cmd_send_occ_release(void);
bool cmd_send_resume_dispense(void);
bool cmd_send_calibrate(float move_velocity_ums, float seek_velocity_ums);
bool cmd_send_enc_reset(void);
bool cmd_send_set_adc_thresholds(float v_syringe, float v_occlusion, float v_release);
bool cmd_send_set_antibolus_mode(bool auto_enabled);
bool cmd_send_set_kvo(bool enabled, float velocity_ums);

#endif // CROSSCORE_CMD_H
