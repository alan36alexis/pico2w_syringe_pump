/**
 * @file fsm_table.c
 * @brief Table-driven FSM implementation for Core 1 motion states.
 *
 * Commit 4 state: all action functions make real driver calls.
 * Wired into core1_main.c under #ifdef ENABLE_FSM_TABLE in Commit 5.
 *
 * Estados, eventos, transiciones y acciones por bloques salen de tools/fsm_gen/fsm.json
 * (fsm_rows.h y fsm_actions.h son generados).
 * Acá van las demás actions, los bloques, los guards y el dispatcher.
 * Tests en PC: tools/fsm_test/ (cobertura y comportamiento de las tablas).
 *
 * IEC 62304 change log:
 *   Commit 2 — baseline table structure; 28 preserved transitions + stubs.
 *   Commit 3 — add Layer 1 fault rows + iEV_ENCODER_STALL + iEV_TIMEOUT.
 *   Commit 4 — replace stubs with real driver calls; validate golden table.
 */

#include "fsm_table.h"
#include "system_config.h"
#include "crosscore_logger.h"

#include "pico/time.h"

#include <math.h>
#include <stddef.h>

#define LOG_DEBUG(...) logger_send_string(__VA_ARGS__)

/* -------------------------------------------------------------------------
 * Private helper macros (Commit 4)
 * ------------------------------------------------------------------------- */

/* Mirror of RESET_ENCODER_COUNTS() from core1_main.c.
 * Uses the PIO fields stored in FsmCtx_t instead of function-local vars. */
#define RESET_ENCODER_VIA_CTX(ctx)  do {                                       \
    if ((ctx)->use_quadrature) {                                                \
        pio_sm_exec((ctx)->pio_enc, (ctx)->sm_enc_q, 0xe040u); /* set y,0 */  \
    } else {                                                                    \
        pio_sm_exec((ctx)->pio_enc, (ctx)->sm_enc_a, 0xa02bu);                 \
        pio_sm_exec((ctx)->pio_enc, (ctx)->sm_enc_b, 0xa02bu);                 \
    }                                                                           \
    *(ctx)->last_encoder_count       = 0;                                       \
    *(ctx)->last_encoder_a           = 0;                                       \
    *(ctx)->last_encoder_b           = 0;                                       \
    *(ctx)->last_speed_encoder_count = 0;                                       \
    (ctx)->scl->start_encoder_count_cl = 0;                                    \
    (ctx)->position_known = true;                                               \
} while (0)

/* Set the Layer-3 deadline for a move of |dist_um| at vel_ums. */
#define SET_DEADLINE(ctx, dist_um, vel_ums) do {                               \
    uint32_t _t_nom = (uint32_t)fminf(fabsf(dist_um) / (vel_ums) * 1000.0f,   \
                                      DEADLINE_MAX_NOMINAL_MS);                \
    (ctx)->deadline_ms    = to_ms_since_boot(get_absolute_time())              \
                          + DEADLINE_K * _t_nom + DEADLINE_FLOOR_MS;           \
    (ctx)->deadline_active = true;                                              \
} while (0)

/* Fixed deadline for brake/release phases, where there is no distance to
 * derive one from.  Keeping deadline_active true here also keeps the Layer-2
 * encoder-stall watchdog armed — otherwise a brake that dies mid-way leaves
 * the FSM waiting forever in ST_BRAKING_LSW_*. */
#define SET_DEADLINE_FIXED(ctx, ms) do {                                        \
    (ctx)->deadline_ms    = to_ms_since_boot(get_absolute_time()) + (ms);       \
    (ctx)->deadline_active = true;                                              \
} while (0)

/* Programa el release de LSW diferido: el lanzamiento real lo hace
 * fsm_service_release_deadtime() al vencer LSW_REVERSAL_DEAD_TIME_MS.
 * El dead-time deja asentar la caja reductora antes de invertir el giro. */
static void schedule_release(FsmCtx_t *ctx, int32_t steps) {
    ctx->release_pending = true;
    ctx->release_steps   = steps;
    ctx->release_due_ms  = to_ms_since_boot(get_absolute_time())
                         + LSW_REVERSAL_DEAD_TIME_MS;
}

void fsm_brake(FsmCtx_t *ctx) {
    if (ctx->motor->mode == TMC2209_MODE_NSTEPS ||
        ctx->scl->expected_target_velocity_ums < BRAKE_RAMP_MIN_VELOCITY_UMS)
        tmc2209_stop(ctx->motor);
    else
        tmc2209_abort_profile_dma(ctx->motor);
}

static inline void do_move(FsmCtx_t *ctx, float um, float vel_ums) {
    closed_loop_init_move(ctx->scl, um, vel_ums, ctx->current_encoder_count);
    ctx->move_linear_fn(ctx->motor, um, vel_ums);
    SET_DEADLINE(ctx, um, vel_ums);
}

/* -------------------------------------------------------------------------
 * Dosis en tramos y KVO
 * ------------------------------------------------------------------------- */

void fsm_clear_infusion(FsmCtx_t *ctx) {
    ctx->plan.count = 0;
    ctx->segment    = 0;
    ctx->kvo_active = false;
}

/* Sin encoder no se sabe cuánto avanzó la dosis y cada tramo repetiría los anteriores. */
_Static_assert(ENABLE_ENCODER, "Las dosis en tramos y la reanudación necesitan el encoder");

static float calc_dispense_moved_um(const FsmCtx_t *ctx) {
    return (float)(ctx->current_encoder_count - ctx->dispense_start_encoder_count) *
           calc_um_per_pulse(ctx->use_quadrature);
}

static float calc_dispense_remaining_um(const FsmCtx_t *ctx) {
    return ctx->dispense_target_um - calc_dispense_moved_um(ctx);
}

/* Posición prevista al final de un tramo, desde el inicio de la dosis. */
static float plan_target_um(const FsmCtx_t *ctx, uint32_t segment) {
    float um = 0.0f;
    for (uint32_t i = 0; i <= segment; i++) um += ctx->plan.seg[i].um;
    return um;
}

/* Próximo tramo con recorrido por delante; plan.count si no queda ninguno. */
static uint32_t next_segment(const FsmCtx_t *ctx) {
    uint32_t i = ctx->segment + 1;
    while (i < ctx->plan.count &&
           plan_target_um(ctx, i) - calc_dispense_moved_um(ctx) <= CORRECTION_DEADBAND_UM)
        i++;
    return i < ctx->plan.count ? i : ctx->plan.count;
}

static void run_segment(FsmCtx_t *ctx, uint32_t segment) {
    ctx->segment = segment;
    ctx->dispense_target_um    = plan_target_um(ctx, segment);
    ctx->dispense_velocity_ums = ctx->plan.seg[segment].ums;
    float um = calc_dispense_remaining_um(ctx);
    LOG_DEBUG("[FSM]: seg=%lu/%lu um=%.1f v=%.2f", (unsigned long)(segment + 1),
              (unsigned long)ctx->plan.count, um, ctx->dispense_velocity_ums);
    do_move(ctx, um, ctx->dispense_velocity_ums);
}

static void run_kvo(FsmCtx_t *ctx, float vel_ums) {
    fsm_clear_infusion(ctx);
    ctx->kvo_active       = true;
    ctx->kvo_velocity_ums = vel_ums;
    LOG_DEBUG("[FSM]: kvo=RUN v=%.3f", vel_ums);
    do_move(ctx, SEEK_TRAVEL_UM, vel_ums); // sin dosis: lo corta un comando, una oclusión o LSW_END
}

float fsm_dispense_progress_pct(const FsmCtx_t *ctx) {
    float total = dispense_plan_total_um(&ctx->plan);
    if (total <= 0.0f) return 0.0f;
    return fminf(fmaxf(calc_dispense_moved_um(ctx) / total * 100.0f, 0.0f), 100.0f);
}

bool fsm_progress_pct(const FsmCtx_t *ctx, Core1State_t state, float *pct) {
    bool to_start = state == ST_HOMING || state == ST_CALIB_SEEK_START;
    bool to_end   = state == ST_SEARCHING_EOT || state == ST_CALIB_SEEK_END;

    *pct = PROGRESS_UNKNOWN;
    if (state == ST_DISPENSING) {
        *pct = fsm_dispense_progress_pct(ctx);
    } else if (state == ST_DISPENSE_COMPLETED || state == ST_KVO) {
        *pct = 100.0f;
    } else if (to_start || to_end) {
        int32_t start = ctx->scl->start_encoder_count_cl;
        int32_t total = (to_end ? ctx->travel_encoder_count : 0) - start;
        /* El 100 % se informa recién al tocar el switch */
        if (ctx->position_known && total != 0)
            *pct = fminf(fmaxf((float)(ctx->current_encoder_count - start) / (float)total * 100.0f, 0.0f), 99.9f);
    } else if (state != ST_SEARCHING_SYRINGE && state != ST_MANUAL_OVERRIDE) {
        return false;
    }
    return true;
}

float fsm_travel_pct(const FsmCtx_t *ctx, int32_t encoder_count) {
    if (!ctx->position_known || ctx->travel_encoder_count <= 0) return PROGRESS_UNKNOWN;
    return fminf(fmaxf((float)encoder_count / (float)ctx->travel_encoder_count * 100.0f, 0.0f), 100.0f);
}

/* LSW_END con una infusión en curso: el paciente deja de recibir la droga. */
static void end_infusion_at_lsw(FsmCtx_t *ctx) {
    if (ctx->state == ST_DISPENSING || ctx->state == ST_KVO || ctx->state == ST_OCCLUSION_STOPPING)
        logger_send_alarm(EV_ALARM_EOT, 3, ctx->state, 0.0f);
    fsm_clear_infusion(ctx);
}

/* -------------------------------------------------------------------------
 * Action functions (Commit 4 — real driver calls)
 * ------------------------------------------------------------------------- */

/* Generic no-op: used for transitions that require no hardware side-effect. */
static void act_stub(FsmCtx_t *ctx) { (void)ctx; }

/* Reset to UNHOMED: clear flags that must not survive across reset.
 * is_calibrating MUST be cleared here — if a calibration aborted via fault
 * and then EV_CMD_RESET is sent, the guard_is_calibrating path in
 * ST_RELEASING_LSW_START would fire incorrectly on the next homing sequence. */
static void act_reset_to_unhomed(FsmCtx_t *ctx) {
    tmc2209_stop(ctx->motor);
    fsm_clear_infusion(ctx);
    ctx->is_calibrating  = false;
    ctx->deadline_active = false;
    ctx->has_syringe_contact = false;
    ctx->syringe_start_encoder_count = 0;
    if (ctx->scl) {
        ctx->scl->waiting_for_correction = false;
    }
}

/* ---- Global handlers ---- */

static void act_abort_brake_start(FsmCtx_t *ctx) {
    /* LSW_START_HIT is THE position reference (calibrating or not): reset the
     * encoder before braking so count zero sits at the switch actuation point.
     * This is one of only three reset sources (boot and fsm_enc_reset are the
     * other two). */
    RESET_ENCODER_VIA_CTX(ctx);
    ctx->has_syringe_contact = false;
    ctx->syringe_start_encoder_count = 0;
    fsm_clear_infusion(ctx);
    fsm_brake(ctx);
    SET_DEADLINE_FIXED(ctx, BRAKE_DEADLINE_MS);
}

/* For LSW_END hit during calibration, save the max encoder count before
 * braking.  core1_main.c sets on_calibration_complete_fn in Commit 5.
 * is_calibrating is cleared here: the capture completes the calibration, and
 * leaving the flag set would make the NEXT homing bifurcate back into
 * ST_CALIB_SEEK_END at the ST_RELEASING_LSW_START guard. */
static void act_abort_brake_end(FsmCtx_t *ctx) {
    if (ctx->is_calibrating && ctx->on_calibration_complete_fn) {
        ctx->on_calibration_complete_fn(ctx->current_encoder_count);
    }
    ctx->is_calibrating = false;
    end_infusion_at_lsw(ctx);
    fsm_brake(ctx);
    SET_DEADLINE_FIXED(ctx, BRAKE_DEADLINE_MS);
}

/* Motor was already stopped when LSW_START fired (e.g. at startup).
 * Same position-reference reset as act_abort_brake_start. */
static void act_release_lsw_start(FsmCtx_t *ctx) {
    RESET_ENCODER_VIA_CTX(ctx);
    ctx->has_syringe_contact = false;
    ctx->syringe_start_encoder_count = 0;
    fsm_clear_infusion(ctx);
    tmc2209_stop(ctx->motor);
    schedule_release(ctx, 1000000);
    SET_DEADLINE_FIXED(ctx, LSW_RELEASE_DEADLINE_MS);
}

/* Motor was already stopped when LSW_END fired.  Same calibration capture as
 * act_abort_brake_end: if the debounced hit lands with the motor already
 * stopped mid-calibration, the max count must still be saved (parity with the
 * pre-table inline handler, which captured on state alone). */
static void act_release_lsw_end(FsmCtx_t *ctx) {
    if (ctx->is_calibrating && ctx->on_calibration_complete_fn) {
        ctx->on_calibration_complete_fn(ctx->current_encoder_count);
    }
    ctx->is_calibrating = false;
    end_infusion_at_lsw(ctx);
    tmc2209_stop(ctx->motor);
    schedule_release(ctx, -1000000);
    SET_DEADLINE_FIXED(ctx, LSW_RELEASE_DEADLINE_MS);
}

/* Layer 1 / ENCODER_FAULT / stall / timeout: safe stop. */
static void act_fault_stop(FsmCtx_t *ctx) {
    tmc2209_stop(ctx->motor);
    fsm_clear_infusion(ctx);
    ctx->deadline_active = false;
}

/* ---- Local (per-state) handlers ---- */

static void act_home_start(FsmCtx_t *ctx) {
    ctx->has_syringe_contact = false;
    ctx->syringe_start_encoder_count = 0;
    closed_loop_init_move(ctx->scl, -SEEK_TRAVEL_UM, ctx->cmd_velocity_ums,
                          ctx->current_encoder_count);
    ctx->move_linear_fn(ctx->motor, -SEEK_TRAVEL_UM, ctx->cmd_velocity_ums);
    SET_DEADLINE(ctx, -SEEK_TRAVEL_UM, ctx->cmd_velocity_ums);
}

/* Begin calibration: seek toward LSW_START. Sets is_calibrating flag used by
 * the guard in ST_RELEASING_LSW_START to bifurcate toward ST_CALIB_SEEK_END. */
static void act_calib_seek_start(FsmCtx_t *ctx) {
    float vel = (ctx->calib_move_vel_ums > 0.0f) ? ctx->calib_move_vel_ums
                                                 : CALIBRATION_MOVE_SPEED;
    ctx->is_calibrating = true;
    closed_loop_init_move(ctx->scl, -SEEK_TRAVEL_UM, vel, ctx->current_encoder_count);
    ctx->move_linear_fn(ctx->motor, -SEEK_TRAVEL_UM, vel);
    SET_DEADLINE(ctx, -SEEK_TRAVEL_UM, vel);
}

/* Normal homing complete (non-calibration path).  The position reference was
 * already zeroed at the LSW_START hit (act_abort_brake_start /
 * act_release_lsw_start); the count here reflects brake + release travel from
 * the actuation point — do NOT reset it again. */
static void act_stop_at_home(FsmCtx_t *ctx) {
    tmc2209_stop(ctx->motor);
    ctx->is_calibrating  = false;
    ctx->deadline_active = false;
}

/* Calibration phase 2: after LSW_START released, seek LSW_END. */
static void act_seek_calib_end(FsmCtx_t *ctx) {
    float vel = (ctx->calib_seek_vel_ums > 0.0f) ? ctx->calib_seek_vel_ums
                                                 : CALIBRATION_SEEK_SPEED;
    tmc2209_stop(ctx->motor);
    closed_loop_init_move(ctx->scl, SEEK_TRAVEL_UM, vel, ctx->current_encoder_count);
    ctx->move_linear_fn(ctx->motor, SEEK_TRAVEL_UM, vel);
    SET_DEADLINE(ctx, SEEK_TRAVEL_UM, vel);
}

/* After braking on LSW_START: begin controlled release. */
static void act_send_nsteps_release_start(FsmCtx_t *ctx) {
    schedule_release(ctx, 1000000);
    SET_DEADLINE_FIXED(ctx, LSW_RELEASE_DEADLINE_MS);
}

/* After braking on LSW_END: begin controlled release. */
static void act_send_nsteps_release_end(FsmCtx_t *ctx) {
    schedule_release(ctx, -1000000);
    SET_DEADLINE_FIXED(ctx, LSW_RELEASE_DEADLINE_MS);
}

static void act_search_syringe(FsmCtx_t *ctx) {
    closed_loop_init_move(ctx->scl, POS_JERINGA_TEST_UM, ctx->cmd_velocity_ums,
                          ctx->current_encoder_count);
    ctx->move_linear_fn(ctx->motor, POS_JERINGA_TEST_UM, ctx->cmd_velocity_ums);
    SET_DEADLINE(ctx, POS_JERINGA_TEST_UM, ctx->cmd_velocity_ums);
}

static void act_stop_on_contact(FsmCtx_t *ctx) {
    tmc2209_stop(ctx->motor);
    ctx->deadline_active = false;
    ctx->syringe_start_encoder_count = ctx->current_encoder_count;
    ctx->has_syringe_contact = true;
    LOG_DEBUG("[FSM]: contact=1 enc=%ld pos=%.1f",
              (long)ctx->syringe_start_encoder_count,
              (float)ctx->syringe_start_encoder_count * calc_um_per_pulse(ctx->use_quadrature));
}

static void act_start_dispense(FsmCtx_t *ctx) {
    fsm_clear_infusion(ctx);
    ctx->plan = ctx->cmd_plan;
    ctx->dispense_start_encoder_count = ctx->current_encoder_count;

    if (!ctx->has_syringe_contact) {
        ctx->syringe_start_encoder_count = ctx->current_encoder_count;
        ctx->has_syringe_contact = true;
    }

    run_segment(ctx, 0);
}

/* El tramo terminó (o ya no le queda recorrido al reanudar): sigue con el próximo. */
static void act_next_segment(FsmCtx_t *ctx) { run_segment(ctx, next_segment(ctx)); }

/* KVO pedido con fsm_kvo: cmd_gate ya resolvió la velocidad. */
static void act_start_kvo(FsmCtx_t *ctx) { run_kvo(ctx, ctx->cmd_velocity_ums); }

/* KVO al terminar la dosis, con la velocidad configurada. */
static void act_dose_to_kvo(FsmCtx_t *ctx) { run_kvo(ctx, ctx->kvo_config_ums); }

/* Después de una oclusión, a la velocidad que tenía. */
static void act_resume_kvo(FsmCtx_t *ctx) { run_kvo(ctx, ctx->kvo_velocity_ums); }

/* CL correction check is intercepted by core1_main.c before iEV_TARGET_REACHED
 * reaches the FSM: only dispatched when CL is satisfied.  This action just
 * clears the deadline. */
static void act_dispense_target_reached(FsmCtx_t *ctx) {
    ctx->deadline_active = false;
}

static void act_abort_occlusion(FsmCtx_t *ctx) {
    fsm_brake(ctx);
    ctx->deadline_active = false;
    if (ctx->scl) {
        ctx->scl->waiting_for_correction = false;
    }
}

static void act_search_eot(FsmCtx_t *ctx) {
    closed_loop_init_move(ctx->scl, SEEK_TRAVEL_UM, 1200.0f, ctx->current_encoder_count);
    ctx->move_linear_fn(ctx->motor, SEEK_TRAVEL_UM, 1200.0f);
    SET_DEADLINE(ctx, SEEK_TRAVEL_UM, 1200.0f);
}

static void act_stop_at_eot(FsmCtx_t *ctx) {
    tmc2209_stop(ctx->motor);
    ctx->deadline_active = false;
}

static void act_occ_release_move(FsmCtx_t *ctx) {
    tmc2209_stop(ctx->motor);

    float um_per_pulse = calc_um_per_pulse(ctx->use_quadrature);
    float current_pos_um = (float)ctx->current_encoder_count * um_per_pulse;

    // Límite 1: Configurado máximo de release (OCCLUSION_RELEASE_MAX_UM, ej. 5000 um)
    float release_um = OCCLUSION_RELEASE_MAX_UM;

    // Límite 2: Inicio de la jeringa (syringe reached)
    // No retroceder más allá del punto donde se detectó el émbolo de la jeringa
    if (ctx->has_syringe_contact) {
        float syringe_start_um = (float)ctx->syringe_start_encoder_count * um_per_pulse;
        float dist_to_syringe = current_pos_um - syringe_start_um;
        if (dist_to_syringe < 0.0f) {
            dist_to_syringe = 0.0f;
        }
        if (dist_to_syringe < release_um) {
            release_um = dist_to_syringe;
        }
    }

    // Límite 3: LSW_START (posición de Home / 0 um)
    // No retroceder más allá del switch de origen
    float dist_to_lsw_start = current_pos_um;
    if (dist_to_lsw_start < 0.0f) {
        dist_to_lsw_start = 0.0f;
    }
    if (dist_to_lsw_start < release_um) {
        release_um = dist_to_lsw_start;
    }

    LOG_DEBUG("[FSM]: occ_rel=-%.1f max=%.1f pos=%.1f",
              release_um, OCCLUSION_RELEASE_MAX_UM, current_pos_um);

    if (release_um < CORRECTION_DEADBAND_UM) {
        release_um = CORRECTION_DEADBAND_UM;
    }

    closed_loop_init_move(ctx->scl, -release_um, OCCLUSION_RELEASE_SPEED_UMS, ctx->current_encoder_count);
    ctx->move_linear_fn(ctx->motor, -release_um, OCCLUSION_RELEASE_SPEED_UMS);
    SET_DEADLINE(ctx, -release_um, OCCLUSION_RELEASE_SPEED_UMS);
}

static void act_stop_occ_paused(FsmCtx_t *ctx) {
    tmc2209_stop(ctx->motor);
    ctx->deadline_active = false;
    if (ctx->scl) {
        ctx->scl->waiting_for_correction = false;
    }
}

static void act_resume_dispense_complete(FsmCtx_t *ctx) {
    tmc2209_stop(ctx->motor);
    ctx->deadline_active = false;
    if (ctx->scl) {
        ctx->scl->waiting_for_correction = false;
    }
    LOG_DEBUG("[FSM]: resume=DONE");
}

/* Resume the original dispense: calculates remaining distance from initial target
 * and current encoder position (taking into account any reverse release move). */
static void act_resume_dispense(FsmCtx_t *ctx) {
    float remaining_um = calc_dispense_remaining_um(ctx);

    LOG_DEBUG("[FSM]: resume=RUN rem=%.1f net=%.1f v=%.1f",
              remaining_um, calc_dispense_moved_um(ctx), ctx->dispense_velocity_ums);
    do_move(ctx, remaining_um, ctx->dispense_velocity_ums);
}

static void act_manual_stop(FsmCtx_t *ctx) {
    tmc2209_stop(ctx->motor);
    ctx->is_calibrating  = false;
    ctx->deadline_active = false;
}

/* CL correction for ST_MANUAL_OVERRIDE is handled by core1_main.c (same
 * pattern as ST_DISPENSING).  The FSM stays in ST_MANUAL_OVERRIDE. */
static void act_manual_cl_correction(FsmCtx_t *ctx) { (void)ctx; }

/* -------------------------------------------------------------------------
 * Guards
 * ------------------------------------------------------------------------- */
bool guard_is_calibrating(const FsmCtx_t *ctx)  { return ctx->is_calibrating; }
bool guard_not_calibrating(const FsmCtx_t *ctx) { return !ctx->is_calibrating; }
bool guard_motor_moving(const FsmCtx_t *ctx)    { return ctx->motor_is_moving; }
bool guard_motor_stopped(const FsmCtx_t *ctx)   { return !ctx->motor_is_moving; }

bool guard_resume_has_remaining(const FsmCtx_t *ctx) {
    float remaining_um = calc_dispense_remaining_um(ctx);
    if (ctx->dispense_target_um >= 0.0f) {
        return (remaining_um > CORRECTION_DEADBAND_UM) && (ctx->dispense_velocity_ums > 0.0f);
    } else {
        return (remaining_um < -CORRECTION_DEADBAND_UM) && (ctx->dispense_velocity_ums > 0.0f);
    }
}

bool guard_resume_is_completed(const FsmCtx_t *ctx) {
    return !guard_resume_has_remaining(ctx);
}

bool guard_auto_antibolus_enabled(const FsmCtx_t *ctx)  { return ctx->auto_antibolus; }
bool guard_auto_antibolus_disabled(const FsmCtx_t *ctx) { return !ctx->auto_antibolus; }

bool guard_has_next_segment(const FsmCtx_t *ctx) { return next_segment(ctx) < ctx->plan.count; }
bool guard_kvo_enabled(const FsmCtx_t *ctx) { return ctx->kvo_enabled && ctx->kvo_config_ums > 0.0f; }
bool guard_paused_in_kvo(const FsmCtx_t *ctx) { return ctx->kvo_active; }

/* -------------------------------------------------------------------------
 * Bloques de las acciones que se arman en fsm.json (fsm_actions.h, generado)
 * ------------------------------------------------------------------------- */

static inline void do_stop(FsmCtx_t *ctx) {
    tmc2209_stop(ctx->motor);
    ctx->deadline_active = false;
    ctx->scl->waiting_for_correction = false;
}

/* El final del frenado llega como iEV_TARGET_REACHED. */
static inline void do_brake(FsmCtx_t *ctx) {
    ctx->scl->waiting_for_correction = false;
    fsm_brake(ctx);
    SET_DEADLINE_FIXED(ctx, BRAKE_DEADLINE_MS);
}

static inline void do_dispense_remaining(FsmCtx_t *ctx) { act_resume_dispense(ctx); }
static inline void do_relieve(FsmCtx_t *ctx) { act_occ_release_move(ctx); }

static inline void do_save_contact(FsmCtx_t *ctx) {
    ctx->syringe_start_encoder_count = ctx->current_encoder_count;
    ctx->has_syringe_contact = true;
}

static inline void do_clear_contact(FsmCtx_t *ctx) {
    ctx->syringe_start_encoder_count = 0;
    ctx->has_syringe_contact = false;
}

static inline void do_end_calibration(FsmCtx_t *ctx) { ctx->is_calibrating = false; }

static inline void do_alarm(FsmCtx_t *ctx, SystemEventID_t id, uint8_t severity) {
    logger_send_alarm(id, severity, ctx->state, 0.0f);
}

#include "fsm_actions.h"

/* GLOBAL[] y TRANSITIONS[] */
#include "fsm_rows.h"

#define GLOBAL_SIZE ((int)(sizeof(GLOBAL) / sizeof(GLOBAL[0])))
#define TRANSITIONS_SIZE ((int)(sizeof(TRANSITIONS) / sizeof(TRANSITIONS[0])))

/* Fila que atiende el evento, o NULL. Con ctx == NULL no evalúa los guards. */
static const Transition_t *find_row(const FsmCtx_t *ctx, Core1State_t state, Core1Event_t event)
{
    /* 1. GLOBAL table — skipped entirely when in ST_FAULT */
    if (state != ST_FAULT) {
        for (int i = 0; i < GLOBAL_SIZE; i++) {
            if (GLOBAL[i].trigger != event) continue;
            if (ctx && GLOBAL[i].guard && !GLOBAL[i].guard(ctx)) continue;
            return &GLOBAL[i];
        }
    }

    /* 2. TRANSITIONS table — first matching row with passing guard wins */
    for (int i = 0; i < TRANSITIONS_SIZE; i++) {
        if (TRANSITIONS[i].from != state)    continue;
        if (TRANSITIONS[i].trigger != event) continue;
        if (ctx && TRANSITIONS[i].guard && !TRANSITIONS[i].guard(ctx)) continue;
        return &TRANSITIONS[i];
    }
    return NULL;
}

bool fsm_listens(Core1State_t state, Core1Event_t event) { return find_row(NULL, state, event) != NULL; }

bool fsm_accepts(const FsmCtx_t *ctx, Core1State_t state, Core1Event_t event) {
    return find_row(ctx, state, event) != NULL;
}

/* -------------------------------------------------------------------------
 * fsm_dispatch — evaluate GLOBAL then TRANSITIONS, apply policy on miss.
 * ------------------------------------------------------------------------- */
Core1State_t fsm_dispatch(FsmCtx_t *ctx, Core1State_t state, Core1Event_t event)
{
    if (event == EV_NONE) return state;

    ctx->state = state;
    const Transition_t *row = find_row(ctx, state, event);
    if (row) {
        if (row->action) row->action(ctx);
        return row->to;
    }

    /* 3. Default policy for unmatched cells */
    FsmPolicy_t pol = fsm_default_policy(state, event);
    if (pol == POL_ILLEGAL) {
        /* Decision A (Alan, 2026-06-26): illegal transition -> ST_FAULT + log.
         * Full implementation deferred to Commit 6 pending state-by-state
         * review. Stub: log only, no fault yet. */
        LOG_DEBUG("[!FSM]: err=illegal st=%d ev=%d", (int)state, (int)event);
    }
    return state; /* POL_IGNORE or POL_ILLEGAL stub: stay in current state */
}

/* -------------------------------------------------------------------------
 * fsm_service_release_deadtime — lanzamiento diferido del release de LSW.
 * Llamado cada ciclo del loop de Core 1 antes de fsm_dispatch().
 * ------------------------------------------------------------------------- */
void fsm_service_release_deadtime(FsmCtx_t *ctx, Core1State_t state)
{
    if (!ctx->release_pending) return;

    /* La FSM salió del estado de release (STOP, fault, reset o el switch se
     * liberó solo durante el dead-time): cancelar el lanzamiento. */
    if (state != ST_RELEASING_LSW_START && state != ST_RELEASING_LSW_END) {
        ctx->release_pending = false;
        return;
    }

    if (to_ms_since_boot(get_absolute_time()) >= ctx->release_due_ms) {
        ctx->release_pending = false;
        tmc2209_send_nsteps_at_freq(ctx->motor, ctx->release_steps, 2000.0f);
    }
}

/* -------------------------------------------------------------------------
 * fsm_default_policy — stub: POL_IGNORE for all unmatched cells.
 * Commit 6 refines this with a full per-(state,event) classification.
 * ------------------------------------------------------------------------- */
FsmPolicy_t fsm_default_policy(Core1State_t state, Core1Event_t event)
{
    (void)state;
    (void)event;
    return POL_IGNORE;
}
