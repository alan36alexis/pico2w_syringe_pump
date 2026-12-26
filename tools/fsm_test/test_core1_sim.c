/**
 * @file test_core1_sim.c
 * @brief Ejecuta en la PC el core1_main() real con un motor, un encoder y sensores simulados.
 *
 *   cd tools/fsm_test
 *   gcc -Wall -Wextra -DENABLE_FSM_TABLE -Istubs -I../../headers -I../../lib/tmc2209 -o test_sim \
 *     test_core1_sim.c ../../src/core1_main.c ../../src/fsm_table.c ../../src/fsm_detect.c \
 *     ../../src/closed_loop.c ../../src/encoder_watch.c ../../src/crosscore_logger.c -lm && ./test_sim
 *
 * El tiempo es simulado: solo avanza en sleep_ms(). Cada escenario corre en un proceso propio
 * porque core1_main() no retorna y guarda estado en variables static.
 *
 *   ./test_sim <n>        corre un solo escenario
 *   ./test_sim <n> -v     y muestra lo que emite Core 1
 *   ./test_sim <n> -i     usa CMD_STOP_IMMEDIATE en lugar de CMD_STOP_MOTOR
 *
 * No reemplaza al ensayo en el equipo: la mecánica, el DMA y el TMC2209 están simplificados.
 * Código de salida: 0 = pasa, 1 = falla.
 */

#include "core1_plant.h"

/* =========================================================================
 * Pasos de cada escenario
 * ========================================================================= */
typedef enum { S_END, S_CMD, S_SEND, S_PLAN, S_WAIT, S_RUN, S_DO } StepKind_t;
typedef struct {
    StepKind_t kind;
    int        id;          /* S_CMD / S_SEND: comando. S_WAIT: estado */
    float      a, b;        /* S_CMD / S_SEND: parámetros. S_WAIT / S_RUN: ms */
    void     (*fn)(void);
    int        line;
    DispensePlan_t plan;    /* S_PLAN: dosis en tramos */
} Step_t;
#define CMD(id_, a_, b_)  { .kind = S_CMD, .id = id_, .a = a_, .b = b_, .line = __LINE__ }
#define SEND(id_, a_, b_) { .kind = S_SEND, .id = id_, .a = a_, .b = b_, .line = __LINE__ }  /* llega junto con el comando siguiente */
#define PLAN(n, ...)   { .kind = S_PLAN, .line = __LINE__, .plan = { .count = n, .seg = { __VA_ARGS__ } } }
#define WAIT(st, ms)   { .kind = S_WAIT, .id = st, .a = ms, .line = __LINE__ }
#define RUN(ms)        { .kind = S_RUN, .a = ms, .line = __LINE__ }
#define DO(f)          { .kind = S_DO, .fn = f, .line = __LINE__ }
#define END            { .kind = S_END, .line = __LINE__ }

static const Step_t *s_step;
static uint64_t      s_step_start_us;
static bool          s_verbose;
static bool          s_stop_imm;   /* repite el escenario con el STOP que mandan CLI, MQTT y TFT */
static int           s_errors;

static Core1State_t  s_state = ST_UNHOMED;
static int           s_visits[ST_COUNT];
static int           s_alarms;
static DtoAlarm_t    s_last_alarm;
static double        s_dose_start_um;
static int           s_pct_events;
static double        s_pct = -99, s_pct_max_err;  /* último avance; error contra la posición real */
static double        s_seek_from;
static double        s_travel_pct = -99, s_travel_max_err;  /* ídem, ubicación del carro */
static double dose(void) { return P.car_um - s_dose_start_um; }

static void fail(const char *what, double got) {
    printf("    línea %d: %s (obtenido %.1f, estado %s)\n", s_step->line, what, got, get_state_name(s_state));
    s_errors++;
}
#define EXPECT(cond, got) do { if (!(cond)) fail(#cond, (double)(got)); } while (0)

static bool s_contact_at_stop;  /* el émbolo aparece justo cuando el motor se detiene */

static void on_cycle(void) {
    if (s_contact_at_stop && !P.moving) P.extra_force_v = 0.5;
    for (;;) {
        uint64_t waited = (P.us - s_step_start_us) / 1000;
        switch (s_step->kind) {
        case S_WAIT:
            if ((int)s_state == s_step->id) break;
            if (waited < (uint64_t)s_step->a) return;
            fail("no llegó al estado esperado", s_step->id);
            exit(1);
        case S_RUN:
            if (waited < (uint64_t)s_step->a) return;
            break;
        case S_PLAN: {
            Core1CmdMessage_t m = { .id = CMD_START_DISPENSE, .payload.start_dispense = s_step->plan };
            queue_try_add(&crosscore_cmd_queue, &m);
            s_step++;
            s_step_start_us = P.us;
            return;
        }
        case S_CMD:
        case S_SEND: {
            Core1CmdMessage_t m = {0};
            m.id = (Core1CmdID_t)s_step->id;
            if (m.id == CMD_STOP_MOTOR && s_stop_imm) m.id = CMD_STOP_IMMEDIATE;
            /* move_linear, home, start_kvo y calibrate comparten disposición: uno o dos floats */
            m.payload.move_linear.target_um = s_step->a;
            m.payload.move_linear.target_velocity_ums = s_step->b;
            if (m.id == CMD_START_DISPENSE) {
                m.payload.start_dispense = (DispensePlan_t){ .count = 1, .seg = {{ s_step->a, s_step->b }} };
            } else if (m.id == CMD_SET_KVO) {
                m.payload.kvo_config.enabled = s_step->a != 0;
                m.payload.kvo_config.velocity_ums = s_step->b;
            } else if (m.id == CMD_MOVE_NSTEPS) {
                m.payload.move_nsteps.nsteps = (int32_t)s_step->a;
                m.payload.move_nsteps.freq_hz = s_step->b;
            }
            queue_try_add(&crosscore_cmd_queue, &m);
            if (s_step->kind == S_SEND) break;
            s_step++;
            s_step_start_us = P.us;
            return;             /* Core 1 lo ve en el ciclo siguiente */
        }
        case S_DO:
            s_step->fn();
            break;
        case S_END:
            exit(s_errors ? 1 : 0);
        }
        s_step++;
        s_step_start_us = P.us;
    }
}

/* =========================================================================
 * Colas entre cores
 * ========================================================================= */
queue_t crosscore_cmd_queue, g_crosscore_event_q;
SystemConfig_t g_sys_config;
volatile bool g_calibration_dirty;
static Core1CmdMessage_t s_cmds[10];
static int s_ncmds;

static void on_event(const SystemEvent_t *e) {
    if (e->id == EV_APP_FSM_STATE) {
        s_state = (Core1State_t)e->payload.fsm.state_to;
        s_visits[s_state]++;
        if (s_state == ST_HOMING || s_state == ST_SEARCHING_EOT || s_state == ST_CALIB_SEEK_START || s_state == ST_CALIB_SEEK_END)
            s_seek_from = P.car_um;
        if (s_state == ST_DISPENSING && (e->payload.fsm.state_from == ST_SYRINGE_ENGAGED ||
                                         e->payload.fsm.state_from == ST_SET_NEW_DISPENSE ||
                                         e->payload.fsm.state_from == ST_KVO))
            s_dose_start_um = P.car_um;
        if (s_verbose) printf("%8.2f s  %s  x=%.1f dosis=%.1f\n", P.us / 1e6, get_state_name(s_state), P.car_um, dose());
    }
    if (e->id == EV_MOT_PROGRESS || e->id == EV_MOT_ENCODER) {
        s_travel_pct = e->payload.motion.travel_pct;
        if (s_travel_pct >= 0)
            s_travel_max_err = fmax(s_travel_max_err, fabs(s_travel_pct - fmin(fmax(P.car_um / TRAVEL_UM, 0), 1) * 100));
    }
    if (e->id == EV_MOT_PROGRESS) {
        s_pct = e->payload.motion.progress_pct;
        s_pct_events++;
        bool fwd = s_state == ST_SEARCHING_EOT || s_state == ST_CALIB_SEEK_END;
        if ((fwd || s_state == ST_HOMING || s_state == ST_CALIB_SEEK_START) && s_pct >= 0) {
            double real = (P.car_um - s_seek_from) / ((fwd ? TRAVEL_UM : 0) - s_seek_from) * 100;
            s_pct_max_err = fmax(s_pct_max_err, fabs(s_pct - real));
        }
        if (s_verbose) printf("%8.2f s  avance %.1f\n", P.us / 1e6, s_pct);
    } else if (EV_IS_ALARM(e->id)) {
        s_alarms++;
        s_last_alarm = e->payload.alarm;
        if (s_verbose) printf("%8.2f s  alarma 0x%04x\n", P.us / 1e6, e->id);
    } else if (e->id == EV_DBG_STRING && s_verbose) {
        printf("%8.2f s  %s\n", P.us / 1e6, e->payload.dbg_str.buf);
    }
}
bool queue_try_add(queue_t *q, const void *data) {
    if (q == &g_crosscore_event_q) { on_event(data); return true; }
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

/* =========================================================================
 * Escenarios
 * ========================================================================= */
static void near_end(void);
static void past_end(void)        { P.motor_um = P.car_um = TRAVEL_UM + 800; P.enc_true = (long)floor(P.car_um / calc_um_per_pulse(true)); }
static void enc_dead(void)        { P.enc_fault = ENC_DEAD; }
static void enc_one_channel(void) { P.enc_fault = ENC_ONE_CHANNEL; }
static void jam(void)             { P.jam = true; }
static void occlude(void)         { P.occlusion_um = P.car_um + 200; }
static void clear_line(void)      { P.occlusion_um = 1e9; }
static void drv_err_once(void)    { P.gstat = TMC_GSTAT_DRV_ERR; }
static void uv_cp_hold(void)      { P.gstat_hold = TMC_GSTAT_UV_CP; }
static void uv_cp_clear(void)     { P.gstat_hold = 0; }

static void no_plunger(void)      { P.extra_force_v = -0.5; }
static void contact_at_stop(void) { s_contact_at_stop = true; }
/* Con 84 mm de recorrido el switch de fin corta antes que los 90 mm de búsqueda: alarga el riel */
static void longer_rail(void) {
    P.motor_um -= 15000; P.car_um -= 15000;
    P.enc_true = (long)floor(P.car_um / calc_um_per_pulse(true));
}

/* Lleva el carro junto al switch de fin sin que el encoder lo cuente */
static void near_end_keep_dose(void) { near_end(); P.enc_true = (long)floor(P.car_um / calc_um_per_pulse(true)); }

static void expect_dose_1000(void)  { EXPECT(fabs(dose() - 1000) < 12, dose()); }
static void expect_dose_1500(void)  { EXPECT(fabs(dose() - 1500) < 12, dose()); }
static void expect_dose_500(void)   { EXPECT(fabs(dose() - 500) < 12, dose()); }
static void expect_dose_30(void)    { EXPECT(fabs(dose() - 30) < 12, dose()); }
static void expect_no_overdose(void){ EXPECT(dose() < 1012, dose()); }
static void expect_dose_max_60(void){ EXPECT(dose() < 60, dose()); }
static void expect_stopped(void)    { EXPECT(!P.moving, P.v); }
static void expect_moving(void)     { EXPECT(P.moving, P.v); }
static void expect_no_alarm(void)   { EXPECT(s_alarms == 0, s_alarms); }
static void expect_one_drv(void)    { EXPECT(s_alarms == 1, s_alarms); EXPECT(s_last_alarm.alarm_id == EV_ALARM_DRV_FAULT, s_last_alarm.alarm_id); }
static void expect_no_fault(void)   { EXPECT(s_visits[ST_FAULT] == 0, s_visits[ST_FAULT]); }
static double s_mark;
static void mark(void)              { s_mark = P.car_um; }
static void expect_moved_max_60(void){ EXPECT(P.car_um - s_mark < 60, P.car_um - s_mark); }
static void expect_still(void)      { EXPECT(!P.moving, P.v); EXPECT(fabs(P.car_um - s_mark) < 1, P.car_um - s_mark); }
static void expect_unhomed(void)    { EXPECT(s_state == ST_UNHOMED, s_state); }
static void near_end(void)          { P.motor_um += TRAVEL_UM - 20 - P.car_um; P.car_um = TRAVEL_UM - 20; }
static void expect_eot(void)        { EXPECT(s_alarms == 1, s_alarms); EXPECT(s_last_alarm.alarm_id == EV_ALARM_EOT, s_last_alarm.alarm_id); }
static void expect_v200(void)       { EXPECT(fabs(P.v - 200) < 1, P.v); }
static void expect_v50(void)        { EXPECT(fabs(P.v - 50) < 1, P.v); }
static void expect_back_500(void)  { EXPECT(P.moving && P.dir < 0 && fabs(P.v - 500) < 1, P.v); }
static void expect_fwd_800(void)   { EXPECT(P.moving && P.dir > 0 && fabs(P.v - 800) < 1, P.v); }
static void pct_clear(void)         { s_pct_events = 0; }
static void expect_pct_na(void)     { EXPECT(s_pct == PROGRESS_UNKNOWN, s_pct); }
static void expect_pct_mid(void)    { EXPECT(s_pct > 5 && s_pct < 95, s_pct); }
static void expect_pct_100(void)    { EXPECT(s_pct == 100, s_pct); EXPECT(s_pct_max_err < 1, s_pct_max_err); }
static void expect_pct_held(void)   { EXPECT(s_pct_events == 0, s_pct_events); expect_pct_mid(); }
static void expect_travel_na(void)  { EXPECT(s_travel_pct == PROGRESS_UNKNOWN, s_travel_pct); }
static void expect_at_home(void)    { EXPECT(s_travel_pct >= 0 && s_travel_pct < 1, s_travel_pct); EXPECT(s_travel_max_err < 1, s_travel_max_err); }
static void expect_at_13(void)      { EXPECT(fabs(s_travel_pct - 13) < 0.5, s_travel_pct); EXPECT(s_travel_max_err < 1, s_travel_max_err); }
static void expect_at_end(void)     { EXPECT(s_travel_pct > 99, s_travel_pct); EXPECT(s_travel_max_err < 1, s_travel_max_err); }
static void enc_reset(void)         { queue_try_add(&crosscore_cmd_queue, &(Core1CmdMessage_t){ .id = CMD_ENC_RESET }); }
static void expect_kvo_1(void)      { EXPECT(P.moving && fabs(P.v - 1) < 0.01, P.v); }
static void expect_kvo_3(void)      { EXPECT(P.moving && fabs(P.v - 3) < 0.01, P.v); }
static void expect_moved_60(void)   { EXPECT(fabs(P.car_um - s_mark - 60) < 3, P.car_um - s_mark); }
static void expect_one_dispensing(void) { EXPECT(s_visits[ST_DISPENSING] == 1, s_visits[ST_DISPENSING]); }
static void expect_no_kvo(void)     { EXPECT(s_visits[ST_KVO] == 0, s_visits[ST_KVO]); }
static void expect_not_engaged(void) { EXPECT(s_visits[ST_SYRINGE_ENGAGED] == 0, s_visits[ST_SYRINGE_ENGAGED]); }
static void expect_calib_cut(void)  { EXPECT(s_visits[ST_CALIB_SEEK_END] == 0, s_visits[ST_CALIB_SEEK_END]); }

/* Del encendido al émbolo en contacto. Los RUN(50) evitan que el comando caiga en el mismo ciclo
 * que la detención del motor: ahí gana iEV_TARGET_REACHED y Core 1 descarta el comando. */
#define READY                                                       \
    CMD(CMD_HOME, 1500, 0), WAIT(ST_READY_AT_HOME, 20000), RUN(50), \
    CMD(CMD_SEARCH_SYRINGE, 1200, 0), WAIT(ST_SYRINGE_ENGAGED, 20000), RUN(50)

static const struct { const char *name; Step_t steps[32]; } SCENARIOS[] = {
    { "dosis normal", { READY,
        CMD(CMD_START_DISPENSE, 1000, 100), WAIT(ST_DISPENSE_COMPLETED, 15000),
        DO(expect_dose_1000), DO(expect_stopped), DO(expect_no_alarm), DO(expect_no_fault), END } },
    { "encoder sin señal desde el inicio", { READY, DO(enc_dead),
        CMD(CMD_START_DISPENSE, 1000, 100), WAIT(ST_FAULT, 25000),
        DO(expect_stopped), DO(expect_dose_max_60), END } },
    { "encoder con un solo canal", { READY, DO(enc_one_channel),
        CMD(CMD_START_DISPENSE, 1000, 100), WAIT(ST_FAULT, 25000),
        DO(expect_stopped), DO(expect_dose_max_60), END } },
    { "encoder se corta durante la dosis", { READY,
        CMD(CMD_START_DISPENSE, 1000, 100), RUN(8000), DO(enc_dead), WAIT(ST_FAULT, 15000),
        DO(expect_stopped), DO(expect_no_overdose), END } },
    { "encoder sin señal en una dosis corta", { READY, DO(enc_dead),
        CMD(CMD_START_DISPENSE, 40, 200), WAIT(ST_FAULT, 5000),
        DO(expect_stopped), DO(expect_dose_max_60), END } },
    { "encoder sin señal en un movimiento de banco", { READY, DO(enc_dead), DO(mark),
        CMD(CMD_MOVE_LINEAR_UM, 40, 100), RUN(3000), DO(expect_stopped), DO(expect_moved_max_60), END } },
    { "caudal muy bajo (1 um/s)", { READY,
        CMD(CMD_START_DISPENSE, 30, 1), WAIT(ST_DISPENSE_COMPLETED, 60000),
        DO(expect_dose_30), DO(expect_no_fault), END } },
    { "caudal muy bajo (0,2 um/s)", { READY,
        CMD(CMD_START_DISPENSE, 30, 0.2f), WAIT(ST_DISPENSE_COMPLETED, 300000),
        DO(expect_dose_30), DO(expect_no_fault), END } },
    { "encoder sin señal a 1 um/s", { READY, DO(enc_dead),
        CMD(CMD_START_DISPENSE, 1000, 1), WAIT(ST_FAULT, 90000),
        DO(expect_stopped), DO(expect_dose_max_60), END } },
    { "carro trabado durante la dosis", { READY,
        CMD(CMD_START_DISPENSE, 1000, 100), RUN(3000), DO(jam), WAIT(ST_FAULT, 1000),
        DO(expect_stopped), END } },
    { "error DRV_ERR del TMC2209", { READY,
        CMD(CMD_START_DISPENSE, 1000, 100), RUN(3000), DO(expect_moving), DO(drv_err_once),
        RUN(30), DO(expect_stopped), WAIT(ST_FAULT, 0), RUN(2000), DO(expect_one_drv),
        CMD(CMD_RESET, 0, 0), WAIT(ST_UNHOMED, 100), RUN(500), WAIT(ST_UNHOMED, 0), END } },
    { "UV_CP sostenido", { READY,
        CMD(CMD_START_DISPENSE, 1000, 100), RUN(3000), DO(uv_cp_hold),
        RUN(30), DO(expect_stopped), WAIT(ST_FAULT, 0), RUN(2000), DO(expect_one_drv),
        CMD(CMD_RESET, 0, 0), RUN(100), WAIT(ST_FAULT, 0),
        DO(uv_cp_clear), CMD(CMD_RESET, 0, 0), RUN(500), WAIT(ST_UNHOMED, 0), END } },
    { "oclusión, alivio y reanudación", { READY,
        CMD(CMD_START_DISPENSE, 1000, 100), RUN(3000), DO(occlude),
        WAIT(ST_OCCLUSION_STOPPING, 10000), WAIT(ST_OCCLUSION_RELEASE, 2000), DO(clear_line),
        WAIT(ST_OCCLUSION_PAUSED, 10000), RUN(1000), DO(expect_stopped),
        CMD(CMD_RESUME_DISPENSE, 0, 0), WAIT(ST_DISPENSE_COMPLETED, 20000), DO(expect_dose_1000), END } },
    { "calibración y homing", {
        CMD(CMD_CALIBRATE, 800, 800), WAIT(ST_CALIB_SEEK_END, 20000), WAIT(ST_END_OF_TRAVEL, 200000), RUN(50),
        CMD(CMD_HOME, 1500, 0), WAIT(ST_READY_AT_HOME, 120000), DO(expect_no_fault), END } },
    { "STOP y después nsteps: sin corrección pendiente", { READY,
        CMD(CMD_START_DISPENSE, 5000, 100), RUN(3000), CMD(CMD_STOP_MOTOR, 0, 0), RUN(500),
        DO(expect_stopped), DO(mark), CMD(CMD_MOVE_NSTEPS, 1000, 2000), RUN(8000),
        DO(expect_stopped), DO(expect_moved_max_60), DO(expect_no_fault), END } },
    { "homing sin señal de encoder", { DO(enc_dead),
        CMD(CMD_HOME, 1500, 0), WAIT(ST_FAULT, 2000), DO(expect_stopped), END } },
    { "avance lento después de invertir el sentido", { READY,
        CMD(CMD_MOVE_LINEAR_UM, -500, 500), RUN(4000), DO(mark),
        CMD(CMD_MOVE_LINEAR_UM, 50, 2), RUN(60000),
        DO(expect_stopped), DO(expect_no_fault), DO(expect_moved_max_60), END } },
    /* STOP: el motor queda detenido y nada lo vuelve a mover. Los 70 s superan el plazo del movimiento. */
    { "STOP al salir del switch de inicio", {
        CMD(CMD_HOME, 1500, 0), WAIT(ST_RELEASING_LSW_START, 20000), RUN(260), DO(expect_moving),
        CMD(CMD_STOP_MOTOR, 0, 0), RUN(30), DO(expect_stopped), DO(mark),
        RUN(70000), DO(expect_still), DO(expect_unhomed), DO(expect_no_fault),
        CMD(CMD_HOME, 1500, 0), WAIT(ST_READY_AT_HOME, 20000), END } },
    { "STOP durante nsteps", { READY,
        CMD(CMD_MOVE_NSTEPS, 100000, 2000), RUN(1000), DO(expect_moving),
        CMD(CMD_STOP_MOTOR, 0, 0), RUN(30), DO(expect_stopped), DO(mark),
        RUN(5000), DO(expect_still), DO(expect_unhomed), END } },
    { "STOP mientras espera para salir del switch", {
        CMD(CMD_HOME, 1500, 0), WAIT(ST_RELEASING_LSW_START, 20000), RUN(50),
        CMD(CMD_STOP_MOTOR, 0, 0), RUN(30), DO(mark),
        RUN(5000), DO(expect_still), DO(expect_unhomed),
        CMD(CMD_HOME, 1500, 0), WAIT(ST_READY_AT_HOME, 20000), END } },
    { "STOP mientras frena contra el switch", {
        CMD(CMD_HOME, 1500, 0), WAIT(ST_BRAKING_LSW_START, 20000),
        CMD(CMD_STOP_MOTOR, 0, 0), RUN(200), DO(expect_stopped), DO(mark),
        RUN(5000), DO(expect_still), DO(expect_unhomed), END } },
    { "STOP durante la calibración y después homing", {
        CMD(CMD_CALIBRATE, 800, 800), RUN(1000), CMD(CMD_STOP_MOTOR, 0, 0), RUN(1000), DO(expect_stopped),
        CMD(CMD_HOME, 1500, 0), WAIT(ST_READY_AT_HOME, 20000), DO(expect_calib_cut), END } },
    { "STOP durante la dosis: no falla al vencer el plazo", { READY,
        CMD(CMD_START_DISPENSE, 1000, 100), RUN(3000), CMD(CMD_STOP_MOTOR, 0, 0), RUN(1000), DO(mark),
        RUN(70000), DO(expect_still), DO(expect_unhomed), DO(expect_no_fault), END } },
    { "un movimiento pedido justo antes de STOP no se ejecuta", { READY, DO(mark),
        SEND(CMD_MOVE_LINEAR_UM, 5000, 500), CMD(CMD_STOP_MOTOR, 0, 0),
        RUN(2000), DO(expect_still), DO(expect_unhomed), END } },
    /* Dosis en tramos */
    { "dosis de dos tramos", { READY,
        PLAN(2, { 1000, 200 }, { 500, 50 }), RUN(3000), DO(expect_v200), RUN(5000), DO(expect_v50),
        WAIT(ST_DISPENSE_COMPLETED, 20000),
        DO(expect_dose_1500), DO(expect_one_dispensing), DO(expect_no_alarm), DO(expect_no_fault), END } },
    { "dosis de cinco tramos: el error no se acumula", { READY,
        PLAN(5, { 300, 100 }, { 300, 400 }, { 300, 20 }, { 300, 200 }, { 300, 50 }),
        WAIT(ST_DISPENSE_COMPLETED, 60000), DO(expect_dose_1500), DO(expect_no_fault), END } },
    { "oclusión en el primer tramo: al reanudar completa los dos", { READY,
        PLAN(2, { 1000, 100 }, { 500, 50 }), RUN(3000), DO(occlude),
        WAIT(ST_OCCLUSION_RELEASE, 12000), DO(clear_line), WAIT(ST_OCCLUSION_PAUSED, 10000), RUN(1000),
        CMD(CMD_RESUME_DISPENSE, 0, 0), WAIT(ST_DISPENSE_COMPLETED, 60000), DO(expect_dose_1500), END } },
    { "STOP borra los tramos que faltaban", { READY,
        PLAN(2, { 1000, 200 }, { 500, 50 }), RUN(3000), CMD(CMD_STOP_MOTOR, 0, 0), RUN(1000), DO(mark),
        RUN(70000), DO(expect_still), DO(expect_unhomed),
        READY, CMD(CMD_START_DISPENSE, 1000, 100), WAIT(ST_DISPENSE_COMPLETED, 15000), RUN(2000),
        DO(expect_dose_1000), DO(expect_stopped), DO(expect_no_fault), END } },
    { "fsm_enc_reset durante la dosis no la repite", { READY,
        PLAN(2, { 1000, 200 }, { 500, 50 }), RUN(2000), CMD(CMD_ENC_RESET, 0, 0),
        WAIT(ST_DISPENSE_COMPLETED, 30000), DO(expect_dose_1500), DO(expect_no_fault), END } },
    { "encoder sin señal en el segundo tramo", { READY,
        PLAN(2, { 500, 200 }, { 1000, 100 }), RUN(4000), DO(enc_dead), WAIT(ST_FAULT, 20000),
        DO(expect_stopped), DO(expect_no_overdose), END } },
    { "nueva dosis después de la primera", { READY,
        CMD(CMD_START_DISPENSE, 1000, 200), WAIT(ST_DISPENSE_COMPLETED, 10000), RUN(50),
        CMD(CMD_CONTINUE_DISPENSE, 0, 0), WAIT(ST_SET_NEW_DISPENSE, 100),
        CMD(CMD_START_DISPENSE, 500, 100), WAIT(ST_DISPENSE_COMPLETED, 10000), DO(expect_dose_500), END } },
    /* KVO */
    { "KVO al terminar la dosis, y dosis nueva desde ahí", { READY,
        CMD(CMD_SET_KVO, 1, 1), CMD(CMD_START_DISPENSE, 1000, 200), WAIT(ST_KVO, 10000),
        DO(expect_dose_1000), RUN(5000), DO(expect_kvo_1), DO(mark), RUN(60000), DO(expect_moved_60),
        PLAN(1, { 500, 100 }), RUN(1000), CMD(CMD_SET_KVO, 0, 1),
        WAIT(ST_DISPENSE_COMPLETED, 10000), DO(expect_dose_500), DO(expect_stopped),
        DO(expect_no_alarm), DO(expect_no_fault), END } },
    { "KVO desactivado: la dosis termina detenida", { READY,
        CMD(CMD_SET_KVO, 0, 1), CMD(CMD_START_DISPENSE, 1000, 200), WAIT(ST_DISPENSE_COMPLETED, 10000),
        RUN(5000), DO(expect_stopped), DO(expect_no_kvo), END } },
    { "KVO sin jeringa seleccionada: no arranca", { READY,
        CMD(CMD_SET_KVO, 1, 0), CMD(CMD_START_DISPENSE, 1000, 200), WAIT(ST_DISPENSE_COMPLETED, 10000),
        DO(expect_no_kvo), DO(expect_no_fault), END } },
    { "fsm_kvo: arranca, cambia de velocidad y STOP lo detiene", { READY,
        CMD(CMD_START_KVO, 1, 0), WAIT(ST_KVO, 100), RUN(2000), DO(expect_kvo_1),
        CMD(CMD_START_KVO, 3, 0), RUN(2000), DO(expect_kvo_3), WAIT(ST_KVO, 0),
        CMD(CMD_STOP_MOTOR, 0, 0), RUN(30), DO(expect_stopped), DO(mark),
        RUN(5000), DO(expect_still), DO(expect_unhomed), DO(expect_no_fault), END } },
    { "STOP durante la dosis no pasa a KVO", { READY,
        CMD(CMD_SET_KVO, 1, 1), CMD(CMD_START_DISPENSE, 1000, 200), RUN(2000),
        CMD(CMD_STOP_MOTOR, 0, 0), RUN(2000), DO(expect_stopped), DO(expect_no_kvo), DO(expect_unhomed), END } },
    { "oclusión en KVO: al reanudar vuelve a KVO", { READY,
        CMD(CMD_START_DISPENSE, 1000, 200), WAIT(ST_DISPENSE_COMPLETED, 10000), RUN(50),
        CMD(CMD_START_KVO, 3, 0), RUN(2000), DO(occlude), WAIT(ST_OCCLUSION_RELEASE, 400000), DO(clear_line),
        WAIT(ST_OCCLUSION_PAUSED, 10000), RUN(1000), DO(expect_stopped),
        CMD(CMD_RESUME_DISPENSE, 0, 0), WAIT(ST_KVO, 100), RUN(10000), DO(expect_kvo_3), DO(expect_no_fault), END } },
    { "KVO llega al final del recorrido: frena y avisa", { READY,
        CMD(CMD_START_KVO, 1, 0), RUN(2000), DO(near_end), WAIT(ST_END_OF_TRAVEL, 90000), RUN(2000),
        DO(expect_stopped), DO(expect_eot), DO(expect_no_fault), END } },
    { "KVO muy lento (0,05 um/s) contra el final del recorrido", { READY,
        CMD(CMD_START_KVO, 0.05f, 0), RUN(2000), DO(near_end), WAIT(ST_END_OF_TRAVEL, 900000), RUN(2000),
        DO(expect_stopped), DO(expect_eot), DO(expect_no_fault), END } },
    /* A esta velocidad, un plazo de 32 bits sin límite daría la vuelta y vencería enseguida */
    { "KVO lento: el plazo no se desborda", { READY,
        CMD(CMD_START_KVO, DEADLINE_K * SEEK_TRAVEL_UM / 4295060.0f, 0), RUN(300000), WAIT(ST_KVO, 0), DO(expect_moving), DO(expect_no_fault), END } },
    { "encoder sin señal en KVO", { READY,
        CMD(CMD_START_KVO, 1, 0), RUN(60000), DO(enc_dead), DO(mark), WAIT(ST_FAULT, 60000),
        DO(expect_stopped), DO(expect_moved_max_60), END } },
    /* Final de carrera */
    { "la dosis llega al final del recorrido: frena y avisa", { READY,
        PLAN(2, { 1000, 200 }, { 500, 50 }), RUN(1000), DO(near_end), WAIT(ST_END_OF_TRAVEL, 90000), RUN(2000),
        DO(expect_stopped), DO(expect_eot), DO(expect_no_fault), END } },
    { "nsteps contra el final del recorrido: se detiene", { READY,
        CMD(CMD_MOVE_NSTEPS, 100000, 2000), RUN(200), DO(near_end), WAIT(ST_END_OF_TRAVEL, 90000), RUN(2000),
        DO(expect_stopped), DO(expect_no_alarm), DO(expect_no_fault), END } },
    { "home_start y home_end usan la velocidad pedida", {
        CMD(CMD_HOME_START, 500, 0), RUN(1000), DO(expect_back_500), CMD(CMD_STOP_MOTOR, 0, 0), RUN(500),
        CMD(CMD_HOME_END, 800, 0), RUN(1000), DO(expect_fwd_800), DO(expect_no_fault), END } },
    /* Porcentaje de avance */
    { "avance: sin dato en el primer homing y al buscar la jeringa", {
        CMD(CMD_HOME, 1500, 0), RUN(1000), DO(expect_pct_na), DO(expect_travel_na), WAIT(ST_READY_AT_HOME, 20000), DO(expect_pct_100), RUN(50), DO(expect_at_home),
        CMD(CMD_SEARCH_SYRINGE, 1200, 0), RUN(3000), DO(expect_pct_na), WAIT(ST_SYRINGE_ENGAGED, 20000), DO(expect_pct_na), END } },
    { "avance y ubicación: fin de recorrido y homing, contra la posición real", { READY,
        CMD(CMD_START_DISPENSE, 1000, 100), WAIT(ST_DISPENSE_COMPLETED, 15000), RUN(50),
        DO(expect_pct_100), DO(expect_at_13),   /* dosis completa con el carro a 11 de 84 mm */
        CMD(CMD_SEARCH_EOT, 0, 0), RUN(30000), DO(expect_pct_mid), WAIT(ST_END_OF_TRAVEL, 90000), DO(expect_pct_100), RUN(50), DO(expect_at_end),
        CMD(CMD_HOME, 1500, 0), RUN(20000), DO(expect_pct_mid), WAIT(ST_READY_AT_HOME, 90000), DO(expect_pct_100),
        DO(expect_no_fault), END } },
    { "avance: calibración", {
        CMD(CMD_HOME, 1500, 0), WAIT(ST_READY_AT_HOME, 20000), RUN(50),
        CMD(CMD_CALIBRATE, 1500, 1500), WAIT(ST_CALIB_SEEK_END, 30000), RUN(20000), DO(expect_pct_mid),
        WAIT(ST_END_OF_TRAVEL, 90000), DO(expect_pct_100), DO(expect_no_fault), END } },
    { "avance: una oclusión conserva el de la dosis", { READY,
        CMD(CMD_START_DISPENSE, 6000, 200), RUN(12000), DO(expect_pct_mid), DO(occlude), WAIT(ST_OCCLUSION_STOPPING, 20000), DO(pct_clear),
        WAIT(ST_OCCLUSION_PAUSED, 60000), RUN(1000), DO(expect_pct_held), END } },
    { "avance: una dosis cortada por el final del recorrido no llega a 100", { READY,
        CMD(CMD_START_DISPENSE, 6000, 200), RUN(10000), DO(expect_pct_mid), DO(near_end_keep_dose), WAIT(ST_BRAKING_LSW_END, 60000), DO(pct_clear),
        WAIT(ST_END_OF_TRAVEL, 60000), RUN(1000), DO(expect_pct_held), END } },
    { "avance: sin dato si se borró la referencia", { READY,
        CMD(CMD_START_DISPENSE, 1000, 100), WAIT(ST_DISPENSE_COMPLETED, 15000), DO(enc_reset), RUN(50),
        CMD(CMD_HOME, 1500, 0), RUN(3000), DO(expect_pct_na), DO(expect_travel_na), WAIT(ST_READY_AT_HOME, 90000), DO(expect_pct_100), END } },
    { "homing desde el fondo, pasado del switch de fin: alcanza el tope de recorrido", { DO(past_end),
        CMD(CMD_HOME, 1500, 0), WAIT(ST_READY_AT_HOME, 90000), DO(expect_no_fault), END } },
    /* Búsqueda de la jeringa */
    { "sin jeringa: la búsqueda termina en el switch de fin", {
        CMD(CMD_HOME, 1500, 0), WAIT(ST_READY_AT_HOME, 20000), RUN(50), DO(no_plunger),
        CMD(CMD_SEARCH_SYRINGE, 1200, 0), WAIT(ST_END_OF_TRAVEL, 90000), RUN(2000),
        DO(expect_stopped), DO(expect_not_engaged), DO(expect_no_fault), END } },
    { "sin jeringa y sin llegar al switch de fin: FAULT", {
        CMD(CMD_HOME, 1500, 0), WAIT(ST_READY_AT_HOME, 20000), RUN(50), DO(no_plunger),
        CMD(CMD_SEARCH_SYRINGE, 1200, 0), RUN(30000), DO(longer_rail), WAIT(ST_FAULT, 60000), RUN(2000),
        DO(expect_stopped), DO(expect_not_engaged), END } },
    { "contacto en el último ciclo de la búsqueda: no es una falla", {
        CMD(CMD_HOME, 1500, 0), WAIT(ST_READY_AT_HOME, 20000), RUN(50), DO(no_plunger),
        CMD(CMD_SEARCH_SYRINGE, 1200, 0), RUN(30000), DO(longer_rail), DO(contact_at_stop),
        WAIT(ST_SYRINGE_ENGAGED, 60000), DO(expect_stopped), DO(expect_no_fault), END } },
};
#define SCENARIO_COUNT ((int)(sizeof(SCENARIOS) / sizeof(SCENARIOS[0])))

static bool uses_stop(int n) {
    for (const Step_t *s = SCENARIOS[n].steps; s->kind != S_END; s++)
        if (s->id == CMD_STOP_MOTOR && (s->kind == S_CMD || s->kind == S_SEND)) return true;
    return false;
}

int main(int argc, char **argv) {
    if (argc > 1) {
        int n = atoi(argv[1]);
        if (n < 1 || n > SCENARIO_COUNT) return 2;
        s_step = SCENARIOS[n - 1].steps;
        for (int i = 2; i < argc; i++) {
            if (strcmp(argv[i], "-v") == 0) s_verbose = true;
            if (strcmp(argv[i], "-i") == 0) s_stop_imm = true;
        }
        P.enc_true = (long)floor(P.car_um / calc_um_per_pulse(true));
        core1_main();
    }
    int failed = 0;
    for (int i = 0; i < SCENARIO_COUNT; i++) {
        printf("%2d  %s\n", i + 1, SCENARIOS[i].name);
        bool ok = true;
        for (int imm = 0; imm <= uses_stop(i); imm++) {
            char cmd[512];
            fflush(stdout);
            snprintf(cmd, sizeof(cmd), "\"%s\" %d%s", argv[0], i + 1, imm ? " -i" : "");
            if (system(cmd) != 0) {
                printf("    FALLA%s\n", !uses_stop(i) ? "" : imm ? " con CMD_STOP_IMMEDIATE" : " con CMD_STOP_MOTOR");
                ok = false;
            }
        }
        if (!ok) failed++;
    }
    printf("%s: %d de %d escenarios correctos\n", failed ? "FALLA" : "OK", SCENARIO_COUNT - failed, SCENARIO_COUNT);
    return failed ? 1 : 0;
}
