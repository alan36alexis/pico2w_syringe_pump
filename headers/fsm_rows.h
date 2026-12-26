/* GENERADO por tools/fsm_gen/fsm_gen.py a partir de fsm.json. No editar a mano. */
/* Solo para src/fsm_table.c: usa sus actions y guards, que son static. */
#ifndef FSM_ROWS_H
#define FSM_ROWS_H

/* Se evalúa primero, en todos los estados salvo ST_FAULT. from == ST_COUNT: cualquiera. */
static const Transition_t GLOBAL[] = {
    /* LSW_START hit while motor is moving -> controlled brake */
    { ST_COUNT, iEV_LSW_START_HIT, ST_BRAKING_LSW_START,
      act_abort_brake_start, guard_motor_moving },
    /* LSW_START hit while motor is already stopped (startup / manual) */
    { ST_COUNT, iEV_LSW_START_HIT, ST_RELEASING_LSW_START,
      act_release_lsw_start, guard_motor_stopped },
    /* LSW_END hit while motor is moving -> controlled brake */
    { ST_COUNT, iEV_LSW_END_HIT, ST_BRAKING_LSW_END,
      act_abort_brake_end, guard_motor_moving },
    /* LSW_END hit while motor is already stopped */
    { ST_COUNT, iEV_LSW_END_HIT, ST_RELEASING_LSW_END,
      act_release_lsw_end, guard_motor_stopped },
    /* TMC2209 driver error (drv_err / uv_cp from GSTAT). Dispatched by core1_main.c right
     * after reading the driver status. */
    { ST_COUNT, iEV_ENCODER_FAULT, ST_FAULT,
      act_fault_stop, NULL },
    /* Layer 2: the encoder does not follow the motor (stuck carriage or dead encoder).
     * Injected by core1_main.c from encoder_watch_update() or from the closed-loop correction,
     * before calling fsm_dispatch(). */
    { ST_COUNT, iEV_ENCODER_STALL, ST_FAULT,
      act_fault_stop, NULL },
    /* Layer 3: deadline exceeded — move took > DEADLINE_K * t_nominal + DEADLINE_FLOOR_MS.
     * Covers a step-generator that stops pulsing without emitting iEV_TARGET_REACHED or moving
     * the encoder. */
    { ST_COUNT, iEV_TIMEOUT, ST_FAULT,
      act_fault_stop, NULL },
};

/* Transiciones de cada estado. Gana la primera fila cuyo guard se cumple. */
static const Transition_t TRANSITIONS[] = {
    /* --- ST_UNHOMED: Sin referencia de posición --- */
    { ST_UNHOMED, EV_CMD_HOME, ST_HOMING,
      act_home_start, NULL },
    { ST_UNHOMED, EV_CMD_CALIBRATE, ST_CALIB_SEEK_START,
      act_calib_seek_start, NULL },

    /* --- ST_HOMING: Busca el switch de inicio --- */
    /* Layer 1 (Commit 3): motor ran full stroke without triggering LSW_START */
    { ST_HOMING, iEV_TARGET_REACHED, ST_FAULT,
      act_fault_stop, NULL },

    /* --- ST_BRAKING_LSW_START: Frena sobre el inicio --- */
    /* motor coasted to stop, begin release move */
    { ST_BRAKING_LSW_START, iEV_TARGET_REACHED, ST_RELEASING_LSW_START,
      act_send_nsteps_release_start, NULL },

    /* --- ST_BRAKING_LSW_END: Frena sobre el fin --- */
    { ST_BRAKING_LSW_END, iEV_TARGET_REACHED, ST_RELEASING_LSW_END,
      act_send_nsteps_release_end, NULL },

    /* --- ST_RELEASING_LSW_START: Sale del switch de inicio --- */
    /* bifurcation on is_calibrating. Guard order: not_calibrating checked first (common path). */
    { ST_RELEASING_LSW_START, iEV_LSW_START_RELEASED, ST_READY_AT_HOME,
      act_stop_at_home, guard_not_calibrating },
    { ST_RELEASING_LSW_START, iEV_LSW_START_RELEASED, ST_CALIB_SEEK_END,
      act_seek_calib_end, guard_is_calibrating },
    /* Layer 1: 1M release steps without LSW_START_RELEASED */
    { ST_RELEASING_LSW_START, iEV_TARGET_REACHED, ST_FAULT,
      act_fault_stop, NULL },

    /* --- ST_READY_AT_HOME: En origen, listo --- */
    { ST_READY_AT_HOME, EV_CMD_SEARCH_SYRINGE, ST_SEARCHING_SYRINGE,
      act_search_syringe, NULL },
    /* Re-home from home: re-zeroes the encoder at the LSW_START hit. */
    { ST_READY_AT_HOME, EV_CMD_HOME, ST_HOMING,
      act_home_start, NULL },
    /* Calibrate from home: seek LSW_START first, same as from ST_UNHOMED. */
    { ST_READY_AT_HOME, EV_CMD_CALIBRATE, ST_CALIB_SEEK_START,
      act_calib_seek_start, NULL },

    /* --- ST_SEARCHING_SYRINGE: Avanza hasta tocar el émbolo --- */
    { ST_SEARCHING_SYRINGE, iEV_CONTACT_DETECTED, ST_SYRINGE_ENGAGED,
      act_stop_on_contact, NULL },
    /* Layer 1: motor ran the full search without touching the plunger */
    { ST_SEARCHING_SYRINGE, iEV_TARGET_REACHED, ST_FAULT,
      act_fault_stop, NULL },

    /* --- ST_SYRINGE_ENGAGED: Émbolo en contacto --- */
    { ST_SYRINGE_ENGAGED, EV_CMD_START_DISPENSE, ST_DISPENSING,
      act_start_dispense, NULL },
    { ST_SYRINGE_ENGAGED, EV_CMD_START_KVO, ST_KVO,
      act_start_kvo, NULL },

    /* --- ST_DISPENSING: Infundiendo --- */
    /* End of a segment: go on with the next one. The order of these three rows matters. */
    { ST_DISPENSING, iEV_TARGET_REACHED, ST_DISPENSING,
      act_next_segment, guard_has_next_segment },
    /* The flag is read here, so config_kvo can change it during the dose. */
    { ST_DISPENSING, iEV_TARGET_REACHED, ST_KVO,
      act_dose_to_kvo, guard_kvo_enabled },
    /* no CL correction needed (Commit 4 handles loop case) */
    { ST_DISPENSING, iEV_TARGET_REACHED, ST_DISPENSE_COMPLETED,
      act_dispense_target_reached, NULL },
    { ST_DISPENSING, iEV_OCCLUSION_DETECTED, ST_OCCLUSION_STOPPING,
      act_abort_occlusion, NULL },

    /* --- ST_DISPENSE_COMPLETED: Dosis terminada --- */
    { ST_DISPENSE_COMPLETED, EV_CMD_RESET, ST_UNHOMED,
      act_reset_to_unhomed, NULL },
    { ST_DISPENSE_COMPLETED, EV_CMD_CONTINUE_DISPENSE, ST_SET_NEW_DISPENSE,
      act_stub, NULL },
    { ST_DISPENSE_COMPLETED, EV_CMD_SEARCH_EOT, ST_SEARCHING_EOT,
      act_search_eot, NULL },
    { ST_DISPENSE_COMPLETED, EV_CMD_HOME, ST_HOMING,
      act_home_start, NULL },
    { ST_DISPENSE_COMPLETED, EV_CMD_START_KVO, ST_KVO,
      act_start_kvo, NULL },

    /* --- ST_SET_NEW_DISPENSE: Espera una dosis nueva --- */
    { ST_SET_NEW_DISPENSE, EV_CMD_START_DISPENSE, ST_DISPENSING,
      act_start_dispense, NULL },
    { ST_SET_NEW_DISPENSE, EV_CMD_START_KVO, ST_KVO,
      act_start_kvo, NULL },
    { ST_SET_NEW_DISPENSE, EV_CMD_RESET, ST_UNHOMED,
      act_reset_to_unhomed, NULL },

    /* --- ST_SEARCHING_EOT: Busca el switch de fin --- */
    /* Layer 1 (Commit 3): motor ran full stroke without triggering LSW_END */
    { ST_SEARCHING_EOT, iEV_TARGET_REACHED, ST_FAULT,
      act_fault_stop, NULL },

    /* --- ST_RELEASING_LSW_END: Sale del switch de fin --- */
    { ST_RELEASING_LSW_END, iEV_LSW_END_RELEASED, ST_END_OF_TRAVEL,
      act_stop_at_eot, NULL },
    /* Layer 1: 1M release steps without LSW_END_RELEASED */
    { ST_RELEASING_LSW_END, iEV_TARGET_REACHED, ST_FAULT,
      act_fault_stop, NULL },

    /* --- ST_CALIB_SEEK_START: Calibración: va al inicio --- */
    /* Layer 1 (Commit 3): motor ran full stroke without triggering LSW_START */
    { ST_CALIB_SEEK_START, iEV_TARGET_REACHED, ST_FAULT,
      act_fault_stop, NULL },

    /* --- ST_CALIB_SEEK_END: Calibración: va al fin --- */
    /* Layer 1 (Commit 3): motor ran full stroke without triggering LSW_END */
    { ST_CALIB_SEEK_END, iEV_TARGET_REACHED, ST_FAULT,
      act_fault_stop, NULL },

    /* --- ST_END_OF_TRAVEL: En fin de recorrido --- */
    { ST_END_OF_TRAVEL, EV_CMD_RESET, ST_UNHOMED,
      act_reset_to_unhomed, NULL },
    /* Post-calibration flow: carriage sits at end of travel; homing from here re-zeroes the
     * encoder at the LSW_START hit.  The gate already accepted HOME in this state — without
     * this row the command was silently ignored. */
    { ST_END_OF_TRAVEL, EV_CMD_HOME, ST_HOMING,
      act_home_start, NULL },

    /* --- ST_OCCLUSION_STOPPING: Frena por oclusión --- */
    { ST_OCCLUSION_STOPPING, EV_CMD_RESET, ST_UNHOMED,
      act_reset_to_unhomed, NULL },
    { ST_OCCLUSION_STOPPING, EV_CMD_OCC_RELEASE, ST_OCCLUSION_RELEASE,
      act_occ_release_move, NULL },
    { ST_OCCLUSION_STOPPING, iEV_TARGET_REACHED, ST_OCCLUSION_RELEASE,
      act_occ_release_move, guard_auto_antibolus_enabled },

    /* --- ST_OCCLUSION_RELEASE: Retrocede para aliviar --- */
    { ST_OCCLUSION_RELEASE, EV_CMD_RESET, ST_UNHOMED,
      act_reset_to_unhomed, NULL },
    { ST_OCCLUSION_RELEASE, iEV_OCC_RELEASED, ST_OCCLUSION_PAUSED,
      act_stop_occ_paused, NULL },
    { ST_OCCLUSION_RELEASE, iEV_TARGET_REACHED, ST_FAULT,
      act_fault_stop, NULL },

    /* --- ST_OCCLUSION_PAUSED: Aliviada, espera reanudar --- */
    { ST_OCCLUSION_PAUSED, EV_CMD_RESET, ST_UNHOMED,
      act_reset_to_unhomed, NULL },
    { ST_OCCLUSION_PAUSED, EV_CMD_RESUME_DISPENSE, ST_KVO,
      act_resume_kvo, guard_paused_in_kvo },
    { ST_OCCLUSION_PAUSED, EV_CMD_RESUME_DISPENSE, ST_DISPENSING,
      act_resume_dispense, guard_resume_has_remaining },
    { ST_OCCLUSION_PAUSED, EV_CMD_RESUME_DISPENSE, ST_DISPENSING,
      act_next_segment, guard_has_next_segment },
    { ST_OCCLUSION_PAUSED, EV_CMD_RESUME_DISPENSE, ST_KVO,
      act_dose_to_kvo, guard_kvo_enabled },
    { ST_OCCLUSION_PAUSED, EV_CMD_RESUME_DISPENSE, ST_DISPENSE_COMPLETED,
      act_resume_dispense_complete, guard_resume_is_completed },

    /* --- ST_MANUAL_OVERRIDE: Movimiento de banco --- */
    { ST_MANUAL_OVERRIDE, EV_CMD_RESET, ST_UNHOMED,
      act_manual_stop, NULL },
    { ST_MANUAL_OVERRIDE, iEV_TARGET_REACHED, ST_MANUAL_OVERRIDE,
      act_manual_cl_correction, NULL },

    /* --- ST_FAULT: Motor cortado --- */
    { ST_FAULT, EV_CMD_RESET, ST_UNHOMED,
      act_reset_to_unhomed, NULL },

    /* --- ST_KVO: Mantiene la vía abierta --- */
    /* New dose without homing: the carriage never left the plunger. */
    { ST_KVO, EV_CMD_START_DISPENSE, ST_DISPENSING,
      act_start_dispense, NULL },
    /* Changes the speed. */
    { ST_KVO, EV_CMD_START_KVO, ST_KVO,
      act_start_kvo, NULL },
    { ST_KVO, EV_CMD_RESET, ST_UNHOMED,
      act_reset_to_unhomed, NULL },
    { ST_KVO, iEV_OCCLUSION_DETECTED, ST_OCCLUSION_STOPPING,
      act_abort_occlusion, NULL },
    /* Layer 1: the motor ran the full stroke without triggering LSW_END */
    { ST_KVO, iEV_TARGET_REACHED, ST_FAULT,
      act_fault_stop, NULL },
};

#endif /* FSM_ROWS_H */
