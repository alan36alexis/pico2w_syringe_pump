#include <math.h>
#include <pico/time.h>
#include <stdbool.h>
#include <stdio.h>

#include "hardware/adc.h"
#include "hardware/pio.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"

#include "closed_loop.h"
#include "config_manager.h"
#include "core1_main.h"
#include "crosscore_cmd.h"
#include "crosscore_logger.h"
#include "fsm_detect.h"
#include "fsm_table.h"
#include "pulse_counter.pio.h"
#include "quadrature_encoder.pio.h"
#include "system_config.h"
#include "system_events.h"
#include "tmc2209.h"

#define DEBUG_MODE 1

#if DEBUG_MODE
#define LOG_DEBUG(...) logger_send_string(__VA_ARGS__)
#else
#define LOG_DEBUG(...)
#endif

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------

TMC2209_t *global_motor = NULL;

/* Last calibrated max encoder count, set by both the FSM-table callback and
 * the inline LSW_END handler.  g_sys_config.calibrated_max_encoder_count holds
 * the same value and is the authoritative persistent copy (saved to Flash by
 * Core 0 when g_calibration_dirty is set).  This variable exists as a local
 * volatile mirror so Core 1 can reference it without going through the config
 * struct on every access. */
volatile int32_t calibration_max_encoder_count = 0;

/* Last occlusion sensor raw ADC reading sampled by Core 1 (12-bit, 0-4095).
 * Core 1 acts as the sole guardian of the ADC hardware; Core 0 accesses
 * this value via core1_get_occlusion_adc_raw(). */
static volatile uint16_t s_occlusion_adc_raw = 0;

uint16_t core1_get_occlusion_adc_raw(void) {
  return s_occlusion_adc_raw;
}

// ---------------------------------------------------------------------------
// Static prototypes
// ---------------------------------------------------------------------------

static void motor_driver_init(TMC2209_t *motor);
static void calibration_complete_callback(int32_t max_encoder_count);
static float measure_encoder_speed(int32_t current_count,
                                   int32_t *last_count_ptr,
                                   uint32_t *last_time_us_ptr);
static bool cmd_survives_stop(Core1CmdID_t id);
static void cancel_motion(FsmCtx_t *ctx);
static inline int32_t read_encoder_count(PIO pio, uint sm_q, uint sm_a);
static inline void reset_encoder_counts(PIO pio, uint sm_q, uint sm_a,
                                        uint sm_b, int32_t *last_count,
                                        int32_t *last_a, int32_t *last_b,
                                        int32_t *last_speed,
                                        ClosedLoopState_t *scl);
static void tmc2209_move_linear_um_dma(TMC2209_t *motor, float target_um,
                                       float target_velocity_ums);

// ---------------------------------------------------------------------------
// core1_main — entry point for Core 1 (baremetal, no FreeRTOS)
// ---------------------------------------------------------------------------

void core1_main(void) {
  multicore_lockout_victim_init();

  uint32_t counter = 0;
  int32_t last_encoder_count = 0;
  int32_t last_encoder_a = 0;
  int32_t last_encoder_b = 0;
  uint8_t last_tmc_flags = 0;
  uint8_t tmc_flags_seen = 0; // Acumula entre reportes: UV_CP y DRV_ERR duran un ciclo
  int32_t last_speed_encoder_count = 0;
  uint32_t last_speed_calc_time = time_us_32();

  ClosedLoopState_t scl;
  closed_loop_init(&scl);

  TMC2209_t motor1;
  global_motor = &motor1;
  motor_driver_init(&motor1);

  // --- Encoder (PIO) ---
  uint sm_enc_q = 0, sm_enc_a = 0, sm_enc_b = 0;
  if (ENABLE_ENCODER) {
    if (USE_QUADRATURE_ENCODER) {
      (void)pio_add_program(pio1, &quadrature_encoder_program);
      sm_enc_q = pio_claim_unused_sm(pio1, true);
      quadrature_encoder_program_init(pio1, sm_enc_q, ENCODER_PIN_A, 0);
    } else {
      uint offset = pio_add_program(pio1, &pulse_counter_program);
      sm_enc_a = pio_claim_unused_sm(pio1, true);
      sm_enc_b = pio_claim_unused_sm(pio1, true);
      pulse_counter_program_init(pio1, sm_enc_a, offset, ENCODER_PIN_A);
      pulse_counter_program_init(pio1, sm_enc_b, offset, ENCODER_PIN_B);
    }
  }

  // Cero de encoder en el encendido. Después de esto la cuenta SOLO se
  // resetea en el HIT de LSW_START o por el comando fsm_enc_reset.
  reset_encoder_counts(pio1, sm_enc_q, sm_enc_a, sm_enc_b, &last_encoder_count,
                       &last_encoder_a, &last_encoder_b,
                       &last_speed_encoder_count, &scl);

  adc_init();
  adc_gpio_init(ADC_PIN);
  adc_gpio_init(ADC_PIN_BUBBLE);
  adc_gpio_init(ADC_PIN_VIN);
  adc_select_input(ADC_CHANNEL);

  // --- FSM setup ---
  Core1State_t current_state = ST_UNHOMED;
  Core1Event_t active_event = EV_NONE;
  float fsm_home_velocity_ums = FSM_HOME_VELOCITY_UMS;
  float fsm_search_velocity_ums = FSM_SEARCH_VELOCITY_UMS;

  FsmCtx_t fsm_ctx = {0};
  fsm_ctx.motor = &motor1;
  fsm_ctx.move_linear_fn = tmc2209_move_linear_um_dma;
  fsm_ctx.pio_enc = pio1;
  fsm_ctx.sm_enc_q = sm_enc_q;
  fsm_ctx.sm_enc_a = sm_enc_a;
  fsm_ctx.sm_enc_b = sm_enc_b;
  fsm_ctx.use_quadrature = USE_QUADRATURE_ENCODER;
  fsm_ctx.last_encoder_count = &last_encoder_count;
  fsm_ctx.last_encoder_a = &last_encoder_a;
  fsm_ctx.last_encoder_b = &last_encoder_b;
  fsm_ctx.last_speed_encoder_count = &last_speed_encoder_count;
  fsm_ctx.scl = &scl;
  fsm_ctx.on_calibration_complete_fn = calibration_complete_callback;
  fsm_ctx.auto_antibolus = (ANTIBOLUS_AUTO_ENABLED_DEFAULT != 0);

  // Statics declared before the loop so their init is visually co-located
  // with other setup code (behavior is identical — static locals init once).
  static uint8_t start_sw_debounce = 0;
  static uint8_t end_sw_debounce = 0;
  static bool was_moving = false;
  // Tras un STOP no se lanza la salida automática del final de carrera
  static bool stop_hold = false;
  static Core1State_t post_lsw_start_state = ST_READY_AT_HOME;
  const uint8_t DEBOUNCE_THRESHOLD = 3;

  // Umbrales de tensión ADC configurables vía CMD_SET_ADC_THRESHOLDS
  static FsmDetect_t detect = {
      .threshold = {[DET_THR_CONTACT] = ADC_THRESH_SYRINGE_REACHED_V_DEFAULT,
                    [DET_THR_OCCLUSION] = ADC_THRESH_OCCLUSION_V_DEFAULT,
                    [DET_THR_OCC_RELEASE] = ADC_THRESH_OCC_RELEASE_V_DEFAULT}};

  while (true) {
    Core1State_t prev_state = current_state;
    Core1CmdMessage_t cmd;
    active_event = EV_NONE;
    bool have_cmd = false;

    // 1. IPC — STOP_IMMEDIATE / STOP_MOTOR jump the queue (safety priority)
    {
      Core1CmdMessage_t peek;
      Core1CmdMessage_t pending[10];
      int pending_count = 0;
      bool emergency_found = false;
      while (queue_try_remove(&crosscore_cmd_queue, &peek)) {
        if (peek.id == CMD_STOP_IMMEDIATE || peek.id == CMD_STOP_MOTOR) {
          cmd = peek;
          emergency_found = true;
          break;
        }
        if (pending_count < 10)
          pending[pending_count++] = peek;
        if (pending_count == 10)
          break;
      }
      // Lo que se pidió antes de un STOP ya no debe mover el motor
      for (int _j = 0; _j < pending_count; _j++)
        if (!emergency_found || cmd_survives_stop(pending[_j].id))
          queue_try_add(&crosscore_cmd_queue, &pending[_j]);

      have_cmd =
          emergency_found ? true : queue_try_remove(&crosscore_cmd_queue, &cmd);
    }

    if (have_cmd) {
      switch (cmd.id) {
      // FSM commands — translate to FSM events; dispatch happens in step 4
      case CMD_HOME:
        active_event = EV_CMD_HOME;
        fsm_home_velocity_ums = cmd.payload.move_home.target_velocity_ums;
        break;
      case CMD_SEARCH_SYRINGE:
        active_event = EV_CMD_SEARCH_SYRINGE;
        fsm_search_velocity_ums = cmd.payload.move_home.target_velocity_ums;
        break;
      case CMD_START_DISPENSE:
        active_event = EV_CMD_START_DISPENSE;
        break;
      case CMD_START_KVO:
        active_event = EV_CMD_START_KVO;
        break;
      case CMD_SEARCH_EOT:
        active_event = EV_CMD_SEARCH_EOT;
        break;
      case CMD_RESET:
        active_event = EV_CMD_RESET;
        break;
      case CMD_CONTINUE_DISPENSE:
        active_event = EV_CMD_CONTINUE_DISPENSE;
        break;
      case CMD_OCC_RELEASE:
        active_event = EV_CMD_OCC_RELEASE;
        break;
      case CMD_RESUME_DISPENSE:
        active_event = EV_CMD_RESUME_DISPENSE;
        break;
      case CMD_CALIBRATE:
        active_event = EV_CMD_CALIBRATE;
        fsm_ctx.calib_move_vel_ums =
            (cmd.payload.calibrate.move_velocity_ums > 0.0f)
                ? cmd.payload.calibrate.move_velocity_ums
                : CALIBRATION_MOVE_SPEED;
        fsm_ctx.calib_seek_vel_ums =
            (cmd.payload.calibrate.seek_velocity_ums > 0.0f)
                ? cmd.payload.calibrate.seek_velocity_ums
                : CALIBRATION_SEEK_SPEED;
        break;

      // Raw / debug commands — bypass FSM, execute immediately
      case CMD_MOVE_LINEAR_UM:
        current_state = ST_MANUAL_OVERRIDE;
        logger_send_motor_moving();
        tmc2209_move_linear_um_dma(global_motor,
                                   cmd.payload.move_linear.target_um,
                                   cmd.payload.move_linear.target_velocity_ums);
        closed_loop_init_move(&scl, cmd.payload.move_linear.target_um,
                              cmd.payload.move_linear.target_velocity_ums,
                              read_encoder_count(pio1, sm_enc_q, sm_enc_a));
        break;

      case CMD_STOP_MOTOR:
        current_state = ST_UNHOMED;
        stop_hold = true;
        cancel_motion(&fsm_ctx);
        if (tmc2209_is_moving(global_motor))
          fsm_brake(&fsm_ctx);
        else {
          tmc2209_stop(global_motor);
          logger_send_string("Se detiene motor en CMD_STOP_MOTOR\n");
        }
        break;

      case CMD_MOVE_2PART_PROFILE:
        current_state = ST_MANUAL_OVERRIDE;
        logger_send_motor_moving();
        tmc2209_move_2part_profile_dma(
            global_motor, cmd.payload.move_2part.start_freq,
            cmd.payload.move_2part.a_p1, cmd.payload.move_2part.f_mid_accel,
            cmd.payload.move_2part.a_p2, cmd.payload.move_2part.f_target,
            cmd.payload.move_2part.c_steps, cmd.payload.move_2part.d_p1,
            cmd.payload.move_2part.f_mid_decel, cmd.payload.move_2part.d_p2,
            cmd.payload.move_2part.f_end);
        {
          float um_per_ustep =
              LEAD_SCREW_PITCH_UM /
              (MOTOR_STEPS_PER_REV * REAL_GEARBOX_RATIO * MOTOR_MICROSTEPS_VAL);
          closed_loop_init_move(&scl, 0.0f,
                                cmd.payload.move_2part.f_target * um_per_ustep,
                                read_encoder_count(pio1, sm_enc_q, sm_enc_a));
        }
        break;

      case CMD_HOME_START:
        current_state = ST_MANUAL_OVERRIDE;
        logger_send_motor_moving();
        scl.waiting_for_correction = false;
        scl.expected_target_velocity_ums =
            cmd.payload.move_home.target_velocity_ums;
        tmc2209_move_linear_um_dma(global_motor, -SEEK_TRAVEL_UM,
                                   cmd.payload.move_home.target_velocity_ums);
        break;

      case CMD_HOME_END:
        current_state = ST_MANUAL_OVERRIDE;
        logger_send_motor_moving();
        scl.waiting_for_correction = false;
        scl.expected_target_velocity_ums =
            cmd.payload.move_home.target_velocity_ums;
        tmc2209_move_linear_um_dma(global_motor, SEEK_TRAVEL_UM,
                                   cmd.payload.move_home.target_velocity_ums);
        break;

      case CMD_MOVE_NSTEPS:
        current_state = ST_MANUAL_OVERRIDE;
        logger_send_motor_moving();
        scl.waiting_for_correction = false;
        if (cmd.payload.move_nsteps.nsteps < 0) {
          tmc2209_set_direction(global_motor, false);
          tmc2209_send_nsteps_at_freq(global_motor,
                                      -cmd.payload.move_nsteps.nsteps,
                                      cmd.payload.move_nsteps.freq_hz);
        } else {
          tmc2209_set_direction(global_motor, true);
          tmc2209_send_nsteps_at_freq(global_motor,
                                      cmd.payload.move_nsteps.nsteps,
                                      cmd.payload.move_nsteps.freq_hz);
        }
        break;

      case CMD_STOP_IMMEDIATE:
        current_state = ST_UNHOMED;
        stop_hold = true;
        cancel_motion(&fsm_ctx);
        tmc2209_stop(global_motor);
        break;

      case CMD_ENC_RESET: {
        // Cero manual de la cuenta del encoder; no toca la FSM ni el motor.
        // Los orígenes ya guardados se corren igual: si no, la dosis en curso
        // creería que no avanzó y la repetiría.
        int32_t enc = read_encoder_count(pio1, sm_enc_q, sm_enc_a);
        int32_t cl_start = scl.start_encoder_count_cl;
        reset_encoder_counts(pio1, sm_enc_q, sm_enc_a, sm_enc_b,
                             &last_encoder_count, &last_encoder_a,
                             &last_encoder_b, &last_speed_encoder_count, &scl);
        scl.start_encoder_count_cl = cl_start - enc;
        fsm_ctx.dispense_start_encoder_count -= enc;
        fsm_ctx.syringe_start_encoder_count -= enc;
        fsm_ctx.position_known = false;
        logger_send_encoder_count(0, 0.0f, PROGRESS_UNKNOWN);
        LOG_DEBUG("[ENC]: enc=RESET");
        break;
      }

      case CMD_SET_ADC_THRESHOLDS:
        if (cmd.payload.adc_thresholds.v_syringe_contact > 0.0f) {
          detect.threshold[DET_THR_CONTACT] = cmd.payload.adc_thresholds.v_syringe_contact;
        }
        if (cmd.payload.adc_thresholds.v_occlusion > 0.0f) {
          detect.threshold[DET_THR_OCCLUSION] = cmd.payload.adc_thresholds.v_occlusion;
        }
        if (cmd.payload.adc_thresholds.v_occ_release > 0.0f) {
          detect.threshold[DET_THR_OCC_RELEASE] = cmd.payload.adc_thresholds.v_occ_release;
        }
        LOG_DEBUG("[ADC]: syr=%.2f occ=%.2f rel=%.2f",
                  detect.threshold[DET_THR_CONTACT],
                  detect.threshold[DET_THR_OCCLUSION],
                  detect.threshold[DET_THR_OCC_RELEASE]);
        break;

      case CMD_SET_ANTIBOLUS_MODE:
        fsm_ctx.auto_antibolus = cmd.payload.antibolus.auto_enabled;
        LOG_DEBUG("[FSM]: abol=%s",
                  fsm_ctx.auto_antibolus ? "AUTO" : "MANUAL");
        break;

      case CMD_SET_KVO:
        fsm_ctx.kvo_enabled = cmd.payload.kvo_config.enabled;
        fsm_ctx.kvo_config_ums = cmd.payload.kvo_config.velocity_ums;
        LOG_DEBUG("[FSM]: kvo=%s v=%.3f", fsm_ctx.kvo_enabled ? "ON" : "OFF",
                  fsm_ctx.kvo_config_ums);
        break;

      default:
        break;
      }
    }

    // 2. Hardware Events (limit switches, sensors, motor-stopped)
    Core1Event_t cmd_event = active_event;
    if (current_state != ST_UNHOMED)
      stop_hold = false;
    if (global_motor->limit_switches_enabled) {
      bool start_sw_active = gpio_get(global_motor->limit_switch_start_pin);
      bool end_sw_active = gpio_get(global_motor->limit_switch_end_pin);

      if (start_sw_active) {
        if (start_sw_debounce < DEBOUNCE_THRESHOLD)
          start_sw_debounce++;
      } else {
        if (start_sw_debounce > 0)
          start_sw_debounce--;
      }
      if (end_sw_active) {
        if (end_sw_debounce < DEBOUNCE_THRESHOLD)
          end_sw_debounce++;
      } else {
        if (end_sw_debounce > 0)
          end_sw_debounce--;
      }

      if (stop_hold)
        ; // detenido por STOP: el switch pisado no vuelve a mover el carro
      else if (start_sw_debounce >= DEBOUNCE_THRESHOLD && !global_motor->direction &&
          current_state != ST_BRAKING_LSW_START &&
          current_state != ST_RELEASING_LSW_START)
        active_event = iEV_LSW_START_HIT;
      else if (end_sw_debounce >= DEBOUNCE_THRESHOLD &&
               global_motor->direction && current_state != ST_BRAKING_LSW_END &&
               current_state != ST_RELEASING_LSW_END)
        active_event = iEV_LSW_END_HIT;
      else if (start_sw_debounce == 0 &&
               current_state == ST_RELEASING_LSW_START)
        active_event = iEV_LSW_START_RELEASED;
      else if (end_sw_debounce == 0 && current_state == ST_RELEASING_LSW_END)
        active_event = iEV_LSW_END_RELEASED;
    }

    // Core 1 is the guardian of the ADC: sample force and optical bubble sensors
    adc_select_input(ADC_CHANNEL);
    uint16_t adc_val = adc_read();
    float voltage = (float)adc_val * 3.3f / (float)(1 << 12);
    s_occlusion_adc_raw = adc_val;

    adc_select_input(ADC_CHANNEL_BUBBLE);
    uint16_t bub_val = adc_read();
    float voltage_bub = (float)bub_val * 3.3f / (float)(1 << 12);

    // VIN_SENS: se promedia entre reportes para atenuar el ruido del motor
    static uint32_t vin_sum = 0;
    static uint32_t vin_samples = 0;
    adc_select_input(ADC_CHANNEL_VIN);
    uint16_t vin_val = adc_read();
    vin_sum += vin_val;
    vin_samples++;

    static uint8_t bub_debounce = 0;
    static bool bub_alarm_active = false;
    if (voltage_bub < ADC_THRESH_BUBBLE_AIR_V_DEFAULT) {
      if (bub_debounce < DEBOUNCE_THRESHOLD)
        bub_debounce++;
      if (bub_debounce >= DEBOUNCE_THRESHOLD && !bub_alarm_active) {
        bub_alarm_active = true;
        DtoAlarm_t alm = {
            .session_id = 0,
            .alarm_id   = EV_ALARM_BUBBLE,
            .severity   = 2, // Medium priority (IEC 60601-1-8)
            .fsm_state  = (uint16_t)current_state,
            .param_f    = voltage_bub
        };
        CORE1_EMIT(EV_ALARM_BUBBLE, alarm, alm);
      }
    } else {
      if (bub_debounce > 0)
        bub_debounce--;
      if (bub_debounce == 0)
        bub_alarm_active = false;
    }

    if (counter % 50 == 0 && g_log_filter.show_adc)
      LOG_DEBUG("[ADC]: v=%.3f raw=%u st=%d", voltage,
                adc_val, (int)current_state);

    if (counter % 10 == 0 && current_state == ST_OCCLUSION_RELEASE)
      LOG_DEBUG("[ADC]: rel=RUN v=%.2f tgt=%.2f", voltage,
                detect.threshold[DET_THR_OCC_RELEASE]);

    bool is_moving = tmc2209_is_moving(global_motor);
    int32_t enc_now = read_encoder_count(pio1, sm_enc_q, sm_enc_a);
    fsm_ctx.motor_is_moving = is_moving;
    fsm_ctx.current_encoder_count = enc_now;
    fsm_ctx.travel_encoder_count = calibration_max_encoder_count > 0
                                       ? calibration_max_encoder_count
                                       : MAX_TRAVEL_ENCODER_COUNT;

    // Sensores -> eventos, según los detectores de fsm.json. Un final de carrera
    // tiene prioridad; un sensor le gana a un comando del mismo ciclo.
    if (active_event == cmd_event) {
      detect.input[DET_FORCE_V] = voltage;
      detect.input[DET_BUBBLE_V] = voltage_bub;
      detect.input[DET_SUPPLY_V] = (float)vin_val * VIN_SENS_ADC_VREF /
                                   VIN_SENS_ADC_MAX * VIN_SENS_DIVIDER_RATIO;
      detect.input[DET_POSITION_MM] =
          (float)enc_now * calc_um_per_pulse(USE_QUADRATURE_ENCODER) / 1000.0f;
      Core1Event_t ev = fsm_detect(&detect, &fsm_ctx, current_state,
                                   to_ms_since_boot(get_absolute_time()));
      if (ev != EV_NONE) {
        active_event = ev;
        if (ev == iEV_OCCLUSION_DETECTED)
          LOG_DEBUG("[!ALM]: alm=occ v=%.2f thr=%.2f", detect.fired_input,
                    detect.fired_threshold);
        else if (ev == iEV_OCC_RELEASED)
          LOG_DEBUG("[ADC]: rel=DONE v=%.2f", detect.fired_input);
        else
          LOG_DEBUG("[FSM]: det=%d v=%.2f thr=%.2f", (int)ev,
                    detect.fired_input, detect.fired_threshold);
      }
    }

    if (was_moving && !is_moving) {
      // Un contacto en este mismo ciclo vale: no es una búsqueda fallida
      if (active_event != iEV_LSW_START_HIT && active_event != iEV_LSW_END_HIT &&
          active_event != iEV_OCCLUSION_DETECTED &&
          active_event != iEV_CONTACT_DETECTED)
        active_event = iEV_TARGET_REACHED;
      logger_send_motor_stopped();
      // Posición final: cmd_gate valida con ella el recorrido que queda
      logger_send_encoder_count(
          enc_now, (float)enc_now * calc_um_per_pulse(USE_QUADRATURE_ENCODER) / 1000.0f,
          fsm_travel_pct(&fsm_ctx, enc_now));
    } else if (!is_moving && !was_moving && current_state == ST_OCCLUSION_STOPPING) {
      if (fsm_ctx.auto_antibolus && active_event == EV_NONE) {
        active_event = iEV_TARGET_REACHED;
      }
    }
    was_moving = is_moving;

    // 3. Global LSW Handler — old switch path only; table path uses GLOBAL[]
#ifndef ENABLE_FSM_TABLE
    if (active_event == iEV_LSW_START_HIT && current_state != ST_FAULT) {
      if (current_state == ST_CALIB_SEEK_START) {
        reset_encoder_counts(pio1, sm_enc_q, sm_enc_a, sm_enc_b,
                             &last_encoder_count, &last_encoder_a,
                             &last_encoder_b, &last_speed_encoder_count, &scl);
        post_lsw_start_state = ST_CALIB_SEEK_END;
      } else {
        post_lsw_start_state = ST_READY_AT_HOME;
      }
      if (tmc2209_is_moving(global_motor)) {
        tmc2209_abort_profile_dma(global_motor);
        current_state = ST_BRAKING_LSW_START;
      } else {
        tmc2209_stop(global_motor);
        tmc2209_send_nsteps_at_freq(global_motor, 1000000, 2000.0f);
        current_state = ST_RELEASING_LSW_START;
      }
      active_event = EV_NONE;
    }

    if (active_event == iEV_LSW_END_HIT && current_state != ST_FAULT) {
      if (current_state == ST_CALIB_SEEK_END) {
        int32_t enc = read_encoder_count(pio1, sm_enc_q, sm_enc_a);
        calibration_max_encoder_count = enc;
        g_sys_config.calibrated_max_encoder_count = enc;
        g_sys_config.calibration_valid = 1;
        g_calibration_dirty = true;
        LOG_DEBUG("[CFG]: calib=DONE max=%ld", (long)enc);
      }
      if (tmc2209_is_moving(global_motor)) {
        tmc2209_abort_profile_dma(global_motor);
        current_state = ST_BRAKING_LSW_END;
      } else {
        tmc2209_stop(global_motor);
        tmc2209_send_nsteps_at_freq(global_motor, -1000000, 2000.0f);
        current_state = ST_RELEASING_LSW_END;
      }
      active_event = EV_NONE;
    }
#endif /* !ENABLE_FSM_TABLE */

    // 4. FSM Dispatch
    {
      // Dead-time de release en LSW: lanza el nsteps diferido al vencer
      // LSW_REVERSAL_DEAD_TIME_MS (auto-cancela si la FSM salió del
      // estado de release)
      fsm_service_release_deadtime(&fsm_ctx, current_state);

      // Load command payload for states that need it
      if (have_cmd) {
        switch (cmd.id) {
        case CMD_HOME:
          fsm_ctx.cmd_velocity_ums = fsm_home_velocity_ums;
          break;
        case CMD_SEARCH_SYRINGE:
          fsm_ctx.cmd_velocity_ums = fsm_search_velocity_ums;
          break;
        case CMD_START_DISPENSE:
          fsm_ctx.cmd_plan = cmd.payload.start_dispense;
          break;
        case CMD_START_KVO:
          fsm_ctx.cmd_velocity_ums = cmd.payload.start_kvo.velocity_ums;
          break;
        default:
          break;
        }
      }

      // Layer 2: el encoder no acompaña al motor
      uint32_t now_ms = to_ms_since_boot(get_absolute_time());
      float watch_vel_ums = (current_state == ST_RELEASING_LSW_START ||
                             current_state == ST_RELEASING_LSW_END)
                                ? LSW_RELEASE_MIN_VELOCITY_UMS
                                : scl.expected_target_velocity_ums;
      if (encoder_watch_update(&fsm_ctx.encoder_watch,
                               ENABLE_ENCODER && fsm_ctx.deadline_active && is_moving,
                               enc_now, watch_vel_ums, now_ms) &&
          active_event == EV_NONE) {
        LOG_DEBUG("[FSM]: err=stall st=%d", (int)current_state);
        active_event = iEV_ENCODER_STALL;
      }

      // Layer 3: derived deadline (calculated per-move by action functions)
      if (fsm_ctx.deadline_active && active_event == EV_NONE) {
        if ((int32_t)(now_ms - fsm_ctx.deadline_ms) > 0) {
          LOG_DEBUG("[FSM]: err=timeout st=%d",
                    (int)current_state);
          active_event = iEV_TIMEOUT;
        }
      }

      // CL correction: intercept iEV_TARGET_REACHED to apply residual error
      if (ENABLE_ENCODER && active_event == iEV_TARGET_REACHED &&
          (current_state == ST_DISPENSING ||
           current_state == ST_MANUAL_OVERRIDE)) {
        float missing_um = 0.0f;
        ClosedLoopResult_t cl = closed_loop_calculate_correction(
            &scl, enc_now, USE_QUADRATURE_ENCODER, &missing_um);
        if (cl == CL_CORRECT) {
          LOG_DEBUG("[FSM]: corr=%.1f", missing_um);
          tmc2209_move_linear_um_dma(global_motor, missing_um,
                                     scl.expected_target_velocity_ums);
          active_event = EV_NONE;
        } else if (cl == CL_ENCODER_FAULT) {
          // Repetir el movimiento con un encoder que no mide duplicaría la dosis
          LOG_DEBUG("[!FSM]: err=encoder st=%d", (int)current_state);
          active_event = iEV_ENCODER_STALL;
        }
      }

      current_state = fsm_dispatch(&fsm_ctx, current_state, active_event);
      if (active_event == iEV_ENCODER_STALL)
        fsm_ctx.position_known = false; // el encoder pudo dejar de contar
    }

    // 5. TMC Driver Status (solo si el driver UART está activo y detectado)
    if (global_motor->uart != NULL) {
      uint32_t drv_status = tmc2209_read_drv_status(global_motor);
      uint32_t gstat = tmc2209_read_gstat(global_motor);
#ifdef ENABLE_STALLGUARD_LOG
      uint16_t stall = tmc2209_read_sg_result(global_motor);
      (void)stall; // reserved: wire to DtoTmcStatus_t.stall_count when needed
#endif

      if (gstat & (TMC_GSTAT_DRV_ERR | TMC_GSTAT_UV_CP)) {
        // Se despacha acá: active_event se borra al iniciar el ciclo siguiente
        if (current_state != ST_FAULT) {
          LOG_DEBUG("[!TMC]: err=driver gstat=%lu st=%d", (unsigned long)gstat,
                    (int)current_state);
          logger_send_alarm(EV_ALARM_DRV_FAULT, 3, current_state, (float)gstat);
          current_state = fsm_dispatch(&fsm_ctx, current_state, iEV_ENCODER_FAULT);
        }
      }
      if (gstat & TMC_GSTAT_RESET)
        tmc2209_clear_gstat(global_motor, 1);
      if (gstat & TMC_GSTAT_DRV_ERR)
        tmc2209_clear_gstat(global_motor, 2);
      if (gstat & TMC_GSTAT_UV_CP)
        tmc2209_clear_gstat(global_motor, 4);

      uint8_t tmc_flags = 0;
      if (drv_status & TMC_DRV_OTPW)
        tmc_flags |= TMC_FLAG_OT_WARN;
      if (drv_status & TMC_DRV_OT)
        tmc_flags |= TMC_FLAG_OT_SHUT;
      if (drv_status & (TMC_DRV_S2GA | TMC_DRV_S2VSA))
        tmc_flags |= TMC_FLAG_SHORT_A;
      if (drv_status & (TMC_DRV_S2GB | TMC_DRV_S2VSB))
        tmc_flags |= TMC_FLAG_SHORT_B;
      if (drv_status & TMC_DRV_OLA)
        tmc_flags |= TMC_FLAG_OPEN_A;
      if (drv_status & TMC_DRV_OLB)
        tmc_flags |= TMC_FLAG_OPEN_B;
      if (gstat & TMC_GSTAT_UV_CP)
        tmc_flags |= TMC_FLAG_UV_CP;
      if (gstat & TMC_GSTAT_DRV_ERR)
        tmc_flags |= TMC_FLAG_DRV_ERR;

      tmc_flags_seen |= tmc_flags;
      if (tmc_flags != last_tmc_flags) {
        DtoTmcStatus_t dto = {.stall_count = 0, .flags = tmc_flags};
        CORE1_EMIT(EV_TMC_DRV_STATUS, tmc, dto);
        last_tmc_flags = tmc_flags;
      }
    }

    // 6. Encoder Telemetry
    if (ENABLE_ENCODER) {
      if (USE_QUADRATURE_ENCODER) {
        int32_t current_count = quadrature_encoder_get_count(pio1, sm_enc_q);

        float pos_pct;
        if (counter % 50 == 0 && is_moving && current_state == prev_state &&
            fsm_progress_pct(&fsm_ctx, current_state, &pos_pct)) {
          float pos_mm = (float)current_count * calc_um_per_pulse(USE_QUADRATURE_ENCODER) / 1000.0f;
          logger_send_motor_progress(pos_pct, pos_mm,
                                     fsm_travel_pct(&fsm_ctx, current_count));
        }

        if (counter % 10 == 0) {
          float pps = measure_encoder_speed(
              current_count, &last_speed_encoder_count, &last_speed_calc_time);
          if (is_moving) {
            if (counter % 50 == 0)
              logger_send_encoder_speed(fabsf(pps) * calc_um_per_pulse(true),
                                        scl.expected_target_velocity_ums);
            // En KVO no: entran tan pocos pulsos que avisaría todo el tiempo
            if (current_state != ST_KVO &&
                current_state != ST_BRAKING_LSW_START &&
                current_state != ST_BRAKING_LSW_END &&
                current_state != ST_RELEASING_LSW_START &&
                current_state != ST_RELEASING_LSW_END)
              closed_loop_check_speed(&scl, pps, USE_QUADRATURE_ENCODER);
          }
        }

        // A caudal bajo la cuenta casi nunca cambia justo en este ciclo
        if (counter % 50 == 0 && is_moving)
          logger_send_encoder_count(current_count,
                                    current_count * calc_um_per_pulse(true) /
                                        1000.0f,
                                    fsm_travel_pct(&fsm_ctx, current_count));
        last_encoder_count = current_count;
      } else {
        int32_t a = pulse_counter_get_count(pio1, sm_enc_a);
        int32_t b = pulse_counter_get_count(pio1, sm_enc_b);

        if (counter % 10 == 0) {
          float pps_a = measure_encoder_speed(a, &last_speed_encoder_count,
                                              &last_speed_calc_time);
          if (is_moving) {
            if (counter % 50 == 0)
              logger_send_encoder_speed(fabsf(pps_a) * calc_um_per_pulse(false),
                                        scl.expected_target_velocity_ums);
            // En KVO no: entran tan pocos pulsos que avisaría todo el tiempo
            if (current_state != ST_KVO &&
                current_state != ST_BRAKING_LSW_START &&
                current_state != ST_BRAKING_LSW_END &&
                current_state != ST_RELEASING_LSW_START &&
                current_state != ST_RELEASING_LSW_END)
              closed_loop_check_speed(&scl, pps_a, USE_QUADRATURE_ENCODER);
          }
        }

        if (a != last_encoder_a || b != last_encoder_b) {
          if (counter % 50 == 0 && is_moving)
            logger_send_encoder_indep_counts(a, b);
          last_encoder_a = a;
          last_encoder_b = b;
        }
      }
    }

    // Telemetría periódica de hardware Core 1 (2 Hz = cada 500 ms reales)
    static absolute_time_t s_next_hw_report_time = {0};
    if (time_reached(s_next_hw_report_time)) {
      s_next_hw_report_time = make_timeout_time_ms(500);
      bool mot_ena = !gpio_get(global_motor->enable_pin);
      uint16_t sg = 0;
#ifdef ENABLE_STALLGUARD_LOG
      if (global_motor->uart != NULL) {
        sg = tmc2209_read_sg_result(global_motor);
      }
#endif
      if (sg == 0 && is_moving) {
        sg = 240;
      }

      DtoCore1HwStatus_t hw_dto = {
          .frc_sens_raw     = adc_val,
          .bub_sens_raw     = bub_val,
          .vin_sens_raw     = (uint16_t)(vin_sum / vin_samples),
          .frc_sens_v       = voltage,
          .bub_sens_v       = voltage_bub,
          .motor_stallguard = sg,
          .lsw_start        = (start_sw_debounce >= DEBOUNCE_THRESHOLD) ? 1 : 0,
          .lsw_end          = (end_sw_debounce >= DEBOUNCE_THRESHOLD) ? 1 : 0,
          .motor_ena        = mot_ena ? 1 : 0,
          .motor_dir        = global_motor->direction ? 1 : 0,
          .tmc_uart_ok      = (global_motor->uart != NULL) ? 1 : 0,
          .tmc_flags        = tmc_flags_seen
      };
      CORE1_EMIT(EV_HW_CORE1_STATUS, core1_hw, hw_dto);
      vin_sum = 0;
      vin_samples = 0;
      tmc_flags_seen = 0;
    }

    if (current_state != prev_state) {
      logger_send_fsm_state(current_state);
      // Después del estado: power_manager lo usa para guardar solo el avance de la dosis
      bool seeking = prev_state == ST_HOMING || prev_state == ST_SEARCHING_EOT ||
                     prev_state == ST_CALIB_SEEK_START ||
                     prev_state == ST_CALIB_SEEK_END;
      bool at_lsw = current_state == ST_BRAKING_LSW_START ||
                    current_state == ST_BRAKING_LSW_END ||
                    current_state == ST_RELEASING_LSW_START ||
                    current_state == ST_RELEASING_LSW_END;
      float pct = 100.0f;
      if ((seeking && at_lsw) ||
          fsm_progress_pct(&fsm_ctx, current_state, &pct))
        logger_send_motor_progress(
            pct, (float)last_encoder_count *
                     calc_um_per_pulse(USE_QUADRATURE_ENCODER) / 1000.0f,
            fsm_travel_pct(&fsm_ctx, last_encoder_count));
    }

    counter++;
    sleep_ms(10);
  }
}

// ---------------------------------------------------------------------------
// Motor driver initialization
// ---------------------------------------------------------------------------

static void motor_driver_init(TMC2209_t *motor) {
  tmc2209_init(motor, MOTOR_STEP_PIN, MOTOR_DIR_PIN, MOTOR_ENA_PIN,
               MOTOR_STEPS_PER_REV, MOTOR_MICROSTEPS, TMC2209_NO_PIN,
               TMC2209_NO_PIN);
  sleep_ms(SENSOR_INIT_DELAY_MS);
  tmc2209_setup_limit_switches(motor, LIMIT_SW_START_PIN, LIMIT_SW_END_PIN);

  if (USE_UART_MODE) {
    tmc2209_set_uart_address_pins(motor, 0);
    LOG_DEBUG("[MTR]: uart=1 addr=%d", motor->addr);
    tmc2209_setup_uart(motor, uart1, TMC2209_UART_BAUD, 0, UART_TX_PIN,
                       UART_RX_PIN);

    uint32_t check_uart = tmc2209_read_register(motor, 0x06);
    if (check_uart == 0) {
      logger_send_uart_init_fail();
      motor->uart = NULL; // TMC2209 no detectado: deshabilitar UART para evitar timeouts de 10ms/200ms en cada ciclo
    } else {
      logger_send_uart_init_ok(check_uart);

      tmc2209_set_pdn_disable(motor, true);
      tmc2209_set_chopper_mode(motor, TMC2209_CHOPPER_DYNAMIC, 100);
      tmc2209_configure_chopconf(motor, 2, true);
      tmc2209_set_chopper_parameters(motor, 5, 0, 1);
      tmc2209_set_microstepping_uart(motor, MOTOR_MICROSTEPS);
      tmc2209_set_current_amps(motor, 0.6f, 0.3f);
      tmc2209_enable(motor, true);

      uint16_t msteps_read = tmc2209_get_microsteps(motor);
      logger_send_uart_init_microsteps_read(msteps_read);
    }
  } else {
    logger_send_pins_init_mode();
    tmc2209_set_microstepping_by_pins(motor, MOTOR_MICROSTEPS);
  }
}

// ---------------------------------------------------------------------------
// STOP helpers
// ---------------------------------------------------------------------------

/* Comandos de configuración: valen aunque se hayan pedido antes de un STOP. */
static bool cmd_survives_stop(Core1CmdID_t id) {
  return id == CMD_ENC_RESET || id == CMD_SET_ADC_THRESHOLDS ||
         id == CMD_SET_ANTIBOLUS_MODE || id == CMD_SET_KVO;
}

/* Borra lo que quedaba pendiente del movimiento que STOP interrumpe: sin esto el
 * plazo vencido lleva a ST_FAULT y el homing siguiente retoma la calibración. */
static void cancel_motion(FsmCtx_t *ctx) {
  ctx->is_calibrating = false;
  ctx->deadline_active = false;
  ctx->release_pending = false;
  ctx->scl->waiting_for_correction = false;
  fsm_clear_infusion(ctx);
}

// ---------------------------------------------------------------------------
// Encoder helpers
// ---------------------------------------------------------------------------

static inline int32_t read_encoder_count(PIO pio, uint sm_q, uint sm_a) {
  if (!ENABLE_ENCODER)
    return 0;
  return USE_QUADRATURE_ENCODER ? quadrature_encoder_get_count(pio, sm_q)
                                : pulse_counter_get_count(pio, sm_a);
}

static inline void reset_encoder_counts(PIO pio, uint sm_q, uint sm_a,
                                        uint sm_b, int32_t *last_count,
                                        int32_t *last_a, int32_t *last_b,
                                        int32_t *last_speed,
                                        ClosedLoopState_t *scl) {
  if (!ENABLE_ENCODER)
    return;
  if (USE_QUADRATURE_ENCODER)
    pio_sm_exec(pio, sm_q, 0xe040); // set y, 0
  else {
    pio_sm_exec(pio, sm_a, 0xa02b); // mov x, ~null
    pio_sm_exec(pio, sm_b, 0xa02b);
  }
  *last_count = *last_a = *last_b = *last_speed = 0;
  scl->start_encoder_count_cl = 0;
}

// ---------------------------------------------------------------------------
// Speed measurement
// ---------------------------------------------------------------------------

static float measure_encoder_speed(int32_t current_count,
                                   int32_t *last_count_ptr,
                                   uint32_t *last_time_us_ptr) {
  uint32_t current_time = time_us_32();
  uint32_t delta_time = current_time - *last_time_us_ptr;
  if (delta_time == 0)
    return 0.0f;

  float pps = ((float)(current_count - *last_count_ptr) * 1000000.0f) /
              (float)delta_time;
  *last_count_ptr = current_count;
  *last_time_us_ptr = current_time;
  return pps;
}

// ---------------------------------------------------------------------------
// Calibration callback (called by act_abort_brake_end in fsm_table.c)
// ---------------------------------------------------------------------------

static void calibration_complete_callback(int32_t max_encoder_count) {
  calibration_max_encoder_count = max_encoder_count;
  g_sys_config.calibrated_max_encoder_count = max_encoder_count;
  g_sys_config.calibration_valid = 1;
  g_calibration_dirty = true;
  DtoCalibration_t dto = {
      .max_encoder_count = max_encoder_count,
      .travel_mm = max_encoder_count *
                   calc_um_per_pulse(USE_QUADRATURE_ENCODER) / 1000.0f,
      .trigger = 0,
      .success = 1};
  CORE1_EMIT(EV_APP_CALIBRATION, calibration, dto);
  LOG_DEBUG("[CFG]: calib=DONE max=%ld", (long)max_encoder_count);
}

// ---------------------------------------------------------------------------
// Linear move abstraction — converts µm + µm/s to a DMA trapezoidal profile
// ---------------------------------------------------------------------------

static void tmc2209_move_linear_um_dma(TMC2209_t *motor, float target_um,
                                       float target_velocity_ums) {
  if (g_log_filter.show_tgt)
    LOG_DEBUG("[TGT]: tgt=%.1f v=%.1f", target_um, target_velocity_ums);

  if (target_velocity_ums <= 0.0f || fabsf(target_um) < 1.0f) {
    LOG_DEBUG("[!MTR]: err=zero_move");
    return;
  }

  bool direction = (target_um > 0.0f);
  target_um = fabsf(target_um);

  // Drive profile lookup: microstep + chopper mode scale with velocity
  TMC2209_Microsteps_t msteps;
  TMC2209_ChopperMode_t chop_mode;
  float run_amps;

  if (target_velocity_ums < MOTOR_THRESH_LOW_UMS) {
    msteps = TMC2209_MICROSTEPS_16;
    chop_mode = TMC2209_CHOPPER_STEALTHCHOP;
    run_amps = MOTOR_CURRENT_LOW_A;
  } else if (target_velocity_ums <= MOTOR_THRESH_MID_UMS) {
    msteps = TMC2209_MICROSTEPS_16;
    chop_mode = TMC2209_CHOPPER_SPREADCYCLE;
    run_amps = MOTOR_CURRENT_MID_A;
  } else if (target_velocity_ums <= MOTOR_THRESH_HIGH_UMS) {
    msteps = TMC2209_MICROSTEPS_8;
    chop_mode = TMC2209_CHOPPER_SPREADCYCLE;
    run_amps = MOTOR_CURRENT_HIGH_A;
  } else {
    msteps = TMC2209_MICROSTEPS_2;
    chop_mode = TMC2209_CHOPPER_SPREADCYCLE;
    run_amps = MOTOR_CURRENT_HIGH_A;
  }

  tmc2209_set_direction(motor, direction);
  tmc2209_stop(motor);
  sleep_ms(5);
  tmc2209_set_current_amps(motor, run_amps, 0.4f);
  tmc2209_set_chopper_mode(motor, chop_mode, 100);
  tmc2209_set_microstepping_uart(motor, msteps);

  uint16_t current_msteps_val = tmc2209_get_microsteps(motor);
  if (g_log_filter.show_cfg) {
    LOG_DEBUG("[CFG]: ms=%d chop=%s irun=%.1f",
              current_msteps_val,
              (chop_mode == TMC2209_CHOPPER_STEALTHCHOP) ? "stealth" : "spread",
              run_amps);
  }

  // Kinematic conversion: µm → microsteps → Hz
  float um_per_full_step =
      LEAD_SCREW_PITCH_UM / (MOTOR_STEPS_PER_REV * REAL_GEARBOX_RATIO);
  float um_per_microstep = um_per_full_step / (float)current_msteps_val;
  uint32_t total_microsteps = (uint32_t)(target_um / um_per_microstep);

  if (total_microsteps < 100) {
    LOG_DEBUG("[!MTR]: warn=short_move n=%u", total_microsteps);
    tmc2209_send_nsteps_at_freq(motor, total_microsteps,
                                target_velocity_ums / um_per_microstep);
    return;
  }

  float target_freq_hz = target_velocity_ums / um_per_microstep;
  float f_start =
      (target_freq_hz * 0.1f < 50.0f) ? 50.0f : target_freq_hz * 0.1f;
  float f_mid_accel = f_start + (target_freq_hz - f_start) * 0.8f;
  float f_mid_decel = target_freq_hz - (target_freq_hz - f_start) * 0.2f;
  float f_end = f_start;

  // Rampa por aceleración constante: N = (f_tgt² - f_start²) / (2·A)
  // A en micropasos/s², derivada de PROFILE_ACCEL_UMS2 según el microstepping
  // activo
  float accel_steps_s2 = PROFILE_ACCEL_UMS2 / um_per_microstep;
  // A caudal bajo f_start supera a target_freq_hz: no hay rampa que calcular
  uint32_t pasos_aceleracion =
      (uint32_t)(fmaxf(target_freq_hz * target_freq_hz - f_start * f_start, 0.0f) /
                 (2.0f * accel_steps_s2));
  uint32_t pasos_frenado = pasos_aceleracion;
  if (pasos_aceleracion < 20) {
    pasos_aceleracion = 20;
    pasos_frenado = 20;
  }

  uint32_t pasos_constantes =
      total_microsteps - (pasos_aceleracion + pasos_frenado);
  if (pasos_aceleracion * 2 >= total_microsteps) {
    pasos_aceleracion = total_microsteps / 2;
    pasos_frenado = total_microsteps - pasos_aceleracion;
    pasos_constantes = 0;
  }

  uint32_t a_p1 = pasos_aceleracion / 2, a_p2 = pasos_aceleracion - a_p1;
  uint32_t d_p1 = pasos_frenado / 2, d_p2 = pasos_frenado - d_p1;

  if (g_log_filter.show_kin)
    LOG_DEBUG("[KIN]: n=%u f=%.1f", total_microsteps, target_freq_hz);
  if (g_log_filter.show_prf)
    LOG_DEBUG("[PRF]: acc=%u+%u cru=%u dec=%u+%u",
              a_p1, a_p2, pasos_constantes, d_p1, d_p2);

  tmc2209_move_2part_profile_dma(motor, f_start, a_p1, f_mid_accel, a_p2,
                                 target_freq_hz, pasos_constantes, d_p1,
                                 f_mid_decel, d_p2, f_end);
}

// ---------------------------------------------------------------------------
// FSM state name lookup — used by serial_consumer for human-readable logging
// ---------------------------------------------------------------------------

const char *get_state_name(Core1State_t state) {
  static const char *const NAMES[ST_COUNT] = FSM_STATE_NAMES;
  if ((unsigned)state >= ST_COUNT || NAMES[state] == NULL)
    return "UNKNOWN_STATE";
  return NAMES[state];
}
