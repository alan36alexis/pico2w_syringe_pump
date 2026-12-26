/**
 * @file fsm_table.h
 * @brief Table-driven FSM for Core 1 motion states.
 *
 * Architecture: two tables + policy.
 *
 *   GLOBAL[]      — High-priority rows with from == ST_COUNT ("any state").
 *                   Evaluated FIRST. Applies to all states except ST_FAULT
 *                   (dispatcher skips GLOBAL when state == ST_FAULT).
 *
 *   TRANSITIONS[] — Per-state rows. Evaluated after GLOBAL fails to match.
 *
 *   default_policy() — Called when no row matches. Returns POL_IGNORE or
 *                      POL_ILLEGAL. No silent default:break allowed.
 *
 * Dispatch order preserves the priority implicit in the original switch:
 *   global (LSW, fault, stall, timeout) > local state logic.
 *
 * IEC 62304 traceability: tools/fsm_test/test_fsm_audit.c checks on the PC the
 * coverage matrix of these tables. It must pass on every commit that modifies
 * them.
 *
 * StallGuard note: TMC2209 SG_RESULT is unreliable at low speeds (the
 * exact regime where homing and release moves operate), so it is NOT used
 * as a safety mechanism. It remains available as optional diagnostic
 * telemetry only. Safety detection uses Layers 1–3 (spatial completeness,
 * encoder stall window, and deadline timeout).
 */

#ifndef FSM_TABLE_H
#define FSM_TABLE_H

#include "core1_main.h"
#include "closed_loop.h"
#include "dispense_plan.h"
#include "encoder_watch.h"
#include "tmc2209.h"

#include "hardware/pio.h"

#include <stdbool.h>
#include <stdint.h>

/* -------------------------------------------------------------------------
 * Policy for unmatched (state, event) cells
 * ------------------------------------------------------------------------- */
typedef enum {
    POL_IGNORE  = 0, /* Event is irrelevant in this state. Stay, no log.      */
    POL_ILLEGAL = 1, /* Event is physically impossible in this state.          */
                     /* -> ST_FAULT + log (Decision A, applied in Commit 6).  */
    POL_VALID   = 2, /* Internal: cell is covered by a table row.             */
} FsmPolicy_t;

/* -------------------------------------------------------------------------
 * FSM context — all mutable state that action/guard functions may access.
 * Populated by core1_main.c before calling fsm_dispatch().
 * ------------------------------------------------------------------------- */
typedef struct {
    /* ---- Motor ---- */
    TMC2209_t *motor;

    /* Linear move launcher — points to tmc2209_move_linear_um_dma() wrapper
     * defined in core1_main.c. Using a function pointer avoids exposing a
     * static local function across translation units. */
    void      (*move_linear_fn)(TMC2209_t *motor, float target_um, float vel_ums);

    /* Current command payload (set by core1_main.c when dispatching CMD events) */
    float      cmd_velocity_ums;
    DispensePlan_t cmd_plan;

    /* ---- Dose in progress: up to DISPENSE_MAX_SEGMENTS stretches ----
     * plan.count == 0 means there is none. STOP, reset, a fault or a limit
     * switch clear it (fsm_clear_infusion). */
    DispensePlan_t plan;
    uint32_t   segment;               /* index of the stretch in progress */

    /* ---- Dispense tracking for segments and pause/resume ----
     * dispense_target_um is the position planned for the end of the current
     * segment, measured from the start of the dose. Aiming every segment (and
     * every resume) at it keeps the errors from adding up. */
    float      dispense_target_um;
    float      dispense_velocity_ums;
    int32_t    dispense_start_encoder_count;

    /* ---- KVO ----
     * kvo_enabled / kvo_config_ums: configuration (CMD_SET_KVO), read when the
     * dose ends. kvo_active / kvo_velocity_ums: the KVO in progress, kept
     * across an occlusion so that resuming returns to it. */
    bool       kvo_enabled;
    float      kvo_config_ums;
    bool       kvo_active;
    float      kvo_velocity_ums;

    /* ---- Syringe engagement position (backward limit for occlusion release) ----
     * Recorded by act_stop_on_contact when the syringe is found (ST_SEARCHING_SYRINGE).
     * Prevents occlusion release from backing off beyond the start of the syringe plunger. */
    int32_t    syringe_start_encoder_count;
    bool       has_syringe_contact;

    /* ---- Anti-bolus Mode ----
     * When true (default), occlusion automatically triggers backward release move
     * on motor stop (ST_OCCLUSION_STOPPING -> ST_OCCLUSION_RELEASE).
     * When false, pump stays in ST_OCCLUSION_STOPPING awaiting EV_CMD_OCC_RELEASE. */
    bool       auto_antibolus;

    /* Motor moving state — updated each polling cycle by core1_main.c BEFORE
     * calling fsm_dispatch(). Guards read this field; they do NOT call the
     * hardware directly, keeping dispatch hardware-free. */
    bool       motor_is_moving;

    /* ---- Encoder / PIO ---- */
    PIO        pio_enc;
    uint       sm_enc_q;   /* quadrature state machine */
    uint       sm_enc_a;   /* pulse-counter channel A  */
    uint       sm_enc_b;   /* pulse-counter channel B  */
    bool       use_quadrature;
    int32_t   *last_encoder_count;
    int32_t   *last_encoder_a;
    int32_t   *last_encoder_b;
    int32_t   *last_speed_encoder_count;
    /* The count is measured from LSW_START: set when it is hit, cleared by
     * fsm_enc_reset and by an encoder stall. False at power-on. */
    bool       position_known;
    int32_t    travel_encoder_count;  /* LSW_START to LSW_END, set by core1_main.c */

    /* ---- Closed-loop ---- */
    ClosedLoopState_t *scl;

    /* ---- Calibration bifurcation guard (Decision B) ----
     * Set to true by act_calib_seek_start; cleared by any reset action.
     * The ST_RELEASING_LSW_START bifurcation uses guard_is_calibrating /
     * guard_not_calibrating to select the correct post-release state. */
    bool       is_calibrating;

    /* ---- Calibration velocities ----
     * Set by core1_main.c when CMD_CALIBRATE arrives (payload or defaults).
     * seek vel must persist in the ctx: act_seek_calib_end fires cycles later
     * (on iEV_LSW_START_RELEASED), when cmd_velocity_ums is no longer valid. */
    float      calib_move_vel_ums;   /* Fase 1: hacia LSW_START */
    float      calib_seek_vel_ums;   /* Fase 2: hacia LSW_END   */

    /* ---- Layer 2: encoder stall detection ----
     * Updated by the polling section in core1_main.c (encoder_watch_update).
     * When stall is detected, core1_main.c injects iEV_ENCODER_STALL
     * before calling fsm_dispatch(). */
    EncoderWatch_t encoder_watch;

    /* ---- Layer 3: derived deadline timeout ----
     * Calculated by action functions when launching a move:
     *   deadline_ms = now_ms + DEADLINE_K * t_nominal_ms + DEADLINE_FLOOR_MS
     * Checked by polling section; triggers iEV_TIMEOUT when exceeded. */
    uint32_t   deadline_ms;
    bool       deadline_active;

    /* ---- Dead-time de release en LSW ----
     * Programado por las actions de release (schedule_release); el lanzamiento
     * real lo hace fsm_service_release_deadtime() al vencer
     * LSW_REVERSAL_DEAD_TIME_MS, solo si el estado sigue siendo
     * ST_RELEASING_LSW_*. Si la FSM salió de ahí, el pending se auto-cancela. */
    bool       release_pending;
    uint32_t   release_due_ms;
    int32_t    release_steps;    /* +1000000 (LSW_START) / -1000000 (LSW_END) */

    /* Estado en el que se ejecuta la action. Lo completa fsm_dispatch(). */
    Core1State_t state;

    /* ---- Current encoder snapshot ----
     * core1_main.c reads the encoder and stores it here immediately before
     * calling fsm_dispatch().  Action functions that need the encoder count
     * (closed_loop_init_move, calibration save) read this field instead of
     * accessing the PIO hardware directly. */
    int32_t    current_encoder_count;

    /* ---- Calibration-complete callback ----
     * Set by core1_main.c (Commit 5) to save calibrated_max_encoder_count to
     * g_sys_config and set g_calibration_dirty.  NULL-safe: action checks
     * before calling.  Called by act_abort_brake_end when is_calibrating. */
    void     (*on_calibration_complete_fn)(int32_t max_encoder_count);
} FsmCtx_t;

/* -------------------------------------------------------------------------
 * Transition table entry
 * ------------------------------------------------------------------------- */
typedef void (*FsmAction_t)(FsmCtx_t *ctx);
typedef bool (*FsmGuard_t)(const FsmCtx_t *ctx);

typedef struct {
    Core1State_t  from;     /* Source state. ST_COUNT == "any state" (GLOBAL). */
    Core1Event_t  trigger;  /* Event that fires this row.                       */
    Core1State_t  to;       /* Destination state after action.                  */
    FsmAction_t   action;   /* Called before state change. NULL == no action.   */
    FsmGuard_t    guard;    /* Must return true for row to fire. NULL == always. */
} Transition_t;

/* -------------------------------------------------------------------------
 * Public API
 * ------------------------------------------------------------------------- */

/**
 * @brief Dispatch one event through the FSM.
 *
 * Evaluation order:
 *   1. GLOBAL[] (skipped when state == ST_FAULT)
 *   2. TRANSITIONS[] (first row where from==state, trigger==event, guard passes)
 *   3. fsm_default_policy() for unmatched cells
 *
 * The matched action is called BEFORE the state transition.
 *
 * @param ctx    Mutable FSM context; must be initialized by core1_main.c
 * @param state  Current FSM state
 * @param event  Event to process (EV_NONE is a no-op)
 * @return       Next FSM state
 */
Core1State_t fsm_dispatch(FsmCtx_t *ctx, Core1State_t state, Core1Event_t event);

/** @brief Hay una fila para (state, event), sin mirar los guards. */
bool fsm_listens(Core1State_t state, Core1Event_t event);

/** @brief fsm_dispatch() ejecutaría una fila: hay una y su guard se cumple. */
bool fsm_accepts(const FsmCtx_t *ctx, Core1State_t state, Core1Event_t event);

/**
 * @brief Determine the default policy for an unmatched (state, event) pair.
 *
 * Returns POL_IGNORE or POL_ILLEGAL. Never returns POL_VALID (that is only
 * for table-covered cells).
 *
 * Current stub: returns POL_IGNORE for all cells.
 * Commit 6 refines this with the full classification.
 */
FsmPolicy_t fsm_default_policy(Core1State_t state, Core1Event_t event);

/**
 * @brief Lanza el release diferido de LSW cuando vence el dead-time.
 *
 * Llamar cada ciclo del loop de Core 1 (antes de fsm_dispatch). Si hay un
 * release pendiente y el estado ya no es ST_RELEASING_LSW_*, lo cancela
 * (cubre STOP, fault, reset y release espontáneo del switch).
 */
void fsm_service_release_deadtime(FsmCtx_t *ctx, Core1State_t state);

/** @brief Olvida la dosis y el KVO en curso. No toca el motor ni la configuración. */
void fsm_clear_infusion(FsmCtx_t *ctx);

/** @brief Avance de toda la dosis (0-100 %), sumando sus tramos. */
float fsm_dispense_progress_pct(const FsmCtx_t *ctx);

/**
 * @brief Avance de lo que hace el motor en `state`, medido con el encoder.
 *
 * Hacia un final de carrera cuenta desde donde arrancó el movimiento, y solo si la posición es
 * confiable. Buscando el émbolo o en un movimiento de banco no se sabe: PROGRESS_UNKNOWN.
 *
 * @return false si el estado no cambia el avance: vale el último informado (p. ej. en una oclusión).
 */
bool fsm_progress_pct(const FsmCtx_t *ctx, Core1State_t state, float *pct);

/**
 * @brief Ubicación del carro en el recorrido: 0 % en LSW_START, 100 % en LSW_END.
 *
 * No depende de la operación en curso. PROGRESS_UNKNOWN si la posición no es confiable.
 */
float fsm_travel_pct(const FsmCtx_t *ctx, int32_t encoder_count);

/**
 * @brief Detiene el movimiento con rampa si la velocidad lo requiere.
 *
 * Corta los pulsos directamente si es nsteps (no tiene rampa) o si va por debajo de
 * BRAKE_RAMP_MIN_VELOCITY_UMS. El final del frenado llega como iEV_TARGET_REACHED.
 */
void fsm_brake(FsmCtx_t *ctx);

/* ---- Guards ---- */
bool guard_is_calibrating(const FsmCtx_t *ctx);
bool guard_not_calibrating(const FsmCtx_t *ctx);
bool guard_motor_moving(const FsmCtx_t *ctx);
bool guard_motor_stopped(const FsmCtx_t *ctx);
bool guard_resume_has_remaining(const FsmCtx_t *ctx);
bool guard_resume_is_completed(const FsmCtx_t *ctx);
bool guard_auto_antibolus_enabled(const FsmCtx_t *ctx);
bool guard_auto_antibolus_disabled(const FsmCtx_t *ctx);
bool guard_has_next_segment(const FsmCtx_t *ctx);
bool guard_kvo_enabled(const FsmCtx_t *ctx);
bool guard_paused_in_kvo(const FsmCtx_t *ctx);

#endif /* FSM_TABLE_H */
