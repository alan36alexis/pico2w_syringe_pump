/**
 * @file core1_plant.h
 * @brief Motor, encoder, sensores y TMC2209 simulados para ejecutar core1_main() en la PC.
 *
 * Lo incluye un solo .c por programa: test_core1_sim.c o core1_live.c. El que lo incluye define
 * on_cycle() y las colas. El tiempo es simulado: solo avanza en sleep_ms().
 */
#ifndef CORE1_PLANT_H
#define CORE1_PLANT_H

#include "config_manager.h"
#include "core1_main.h"
#include "crosscore_cmd.h"
#include "crosscore_logger.h"
#include "hardware/adc.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "pulse_counter.pio.h"
#include "quadrature_encoder.pio.h"
#include "system_config.h"
#include "system_events.h"
#include "tmc2209.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/** Final de cada ciclo de Core 1 (~10 ms). Puede retornar o terminar el programa. */
static void on_cycle(void);

/* =========================================================================
 * Planta simulada
 * ========================================================================= */
#define TRAVEL_UM     84000.0   /* LSW_START en 0, LSW_END acá */
#define HARD_STOP_UM  1500.0    /* tope mecánico, después de cada switch */
#define LSW_HYST_UM   100.0
#define PLUNGER_UM    10000.0   /* donde el carro toca el émbolo */
#define UM_PER_STEP   (LEAD_SCREW_PITCH_UM / (MOTOR_STEPS_PER_REV * REAL_GEARBOX_RATIO))

typedef enum { ENC_OK, ENC_DEAD, ENC_ONE_CHANNEL } EncoderFault_t;

static struct {
    uint64_t us;
    /* generador de pasos */
    bool     moving;
    bool     profile;       /* perfil DMA: acelera y frena; si no, frecuencia fija */
    int      dir;
    double   v, v_target, v_min, left_um;
    /* mecánica */
    double   motor_um, car_um, backlash_um;
    bool     jam;
    bool     lsw_start, lsw_end;
    bool     lsw_start_broken, lsw_end_broken;  /* el switch no actúa */
    /* encoder */
    EncoderFault_t enc_fault;
    long     enc_true;
    int32_t  enc_count;
    /* sensores y driver */
    double   occlusion_um;  /* la línea se tapa a partir de acá */
    double   extra_force_v;
    double   bubble_v;
    double   vin_v;
    uint32_t gstat, gstat_hold;
    uint     adc_ch;
} P = { .car_um = 3000, .motor_um = 3000, .backlash_um = 15, .occlusion_um = 1e9, .bubble_v = 3.1, .vin_v = 24 };

static double force_v(void) {
    double v = P.extra_force_v;
    double push = P.car_um - PLUNGER_UM;     /* pico al despegar el émbolo, después roce */
    if (push > 0) v += push < 200 ? push / 500.0 : fmax(0.4 - (push - 200) / 500.0, 0.2);
    if (P.car_um > P.occlusion_um) v += (P.car_um - P.occlusion_um) / 1000.0;
    return fmin(v, 3.29);
}

static void plant_1ms(void) {
    P.us += 1000;
    if (P.moving) {
        if (P.profile) {
            double brake = sqrt(2.0 * PROFILE_ACCEL_UMS2 * P.left_um);
            P.v = fmin(P.v + PROFILE_ACCEL_UMS2 * 0.001, P.v_target);
            P.v = fmax(fmin(P.v, brake), P.v_min);
        }
        double d = fmin(P.v * 0.001, P.left_um);
        P.left_um -= d;
        if (!P.jam) P.motor_um += P.dir * d;
        if (P.left_um <= 1e-6) P.moving = false;
    }
    double half = P.backlash_um / 2;
    P.motor_um = fmin(fmax(P.motor_um, -HARD_STOP_UM - half), TRAVEL_UM + HARD_STOP_UM + half);  /* pierde pasos */
    P.car_um = fmin(fmax(P.car_um, P.motor_um - half), P.motor_um + half);

    if (P.car_um <= 0) P.lsw_start = true;
    else if (P.car_um > LSW_HYST_UM) P.lsw_start = false;
    if (P.car_um >= TRAVEL_UM) P.lsw_end = true;
    else if (P.car_um < TRAVEL_UM - LSW_HYST_UM) P.lsw_end = false;

    long now = (long)floor(P.car_um / calc_um_per_pulse(true));
    if (P.enc_fault == ENC_OK)
        P.enc_count += (int32_t)(now - P.enc_true);
    else if (P.enc_fault == ENC_ONE_CHANNEL)  /* con un canal fijo la cuenta va y vuelve */
        P.enc_count += (int32_t)(((now >> 1) & 1) - ((P.enc_true >> 1) & 1));
    P.enc_true = now;
}

/* =========================================================================
 * Reemplazos del SDK
 * ========================================================================= */
void multicore_lockout_victim_init(void) {}
absolute_time_t get_absolute_time(void) { return P.us; }
uint32_t to_ms_since_boot(absolute_time_t t) { return (uint32_t)(t / 1000); }
uint32_t time_us_32(void) { return (uint32_t)P.us; }
absolute_time_t make_timeout_time_ms(uint32_t ms) { return P.us + (uint64_t)ms * 1000; }
bool time_reached(absolute_time_t t) { return P.us >= t; }
void sleep_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) plant_1ms();
    if (ms == 10) on_cycle();  /* solo la espera del final del loop */
}

bool gpio_get(uint gpio) {
    if (gpio == LIMIT_SW_START_PIN) return P.lsw_start && !P.lsw_start_broken;
    if (gpio == LIMIT_SW_END_PIN) return P.lsw_end && !P.lsw_end_broken;
    return false;
}
void adc_init(void) {}
void adc_gpio_init(uint gpio) { (void)gpio; }
void adc_select_input(uint input) { P.adc_ch = input; }
uint16_t adc_read(void) {
    double v = P.adc_ch == ADC_CHANNEL ? force_v() : P.adc_ch == ADC_CHANNEL_BUBBLE ? P.bubble_v : P.vin_v / 11;
    return (uint16_t)(v * 4096 / 3.3);
}

PIO const pio1 = NULL;
uart_inst_t *const uart1 = (uart_inst_t *)&P;
const pio_program_t quadrature_encoder_program, pulse_counter_program;
uint pio_add_program(PIO pio, const pio_program_t *p) { (void)pio; (void)p; return 0; }
int pio_claim_unused_sm(PIO pio, bool r) { (void)pio; (void)r; return 0; }
void pio_sm_exec(PIO pio, uint sm, uint instr) { (void)pio; (void)sm; if (instr == 0xe040) P.enc_count = 0; }
void quadrature_encoder_program_init(PIO pio, uint sm, uint pin, int r) { (void)pio; (void)sm; (void)pin; (void)r; }
int32_t quadrature_encoder_get_count(PIO pio, uint sm) { (void)pio; (void)sm; return P.enc_count; }
void pulse_counter_program_init(PIO pio, uint sm, uint o, uint pin) { (void)pio; (void)sm; (void)o; (void)pin; }
int32_t pulse_counter_get_count(PIO pio, uint sm) { (void)pio; (void)sm; return P.enc_count; }

/* =========================================================================
 * Reemplazo del driver TMC2209
 * ========================================================================= */
static void start(TMC2209_t *m, double um, double v, bool profile) {
    P.moving = true; P.profile = profile;
    m->mode = profile ? (m->direction ? TMC2209_MODE_RUN_FORWARD : TMC2209_MODE_RUN_BACKWARD) : TMC2209_MODE_NSTEPS;
    P.dir = m->direction ? 1 : -1;
    P.left_um = um; P.v_target = v;
    P.v_min = fmin(v, 5.0); P.v = profile ? P.v_min : v;
}
void tmc2209_init(TMC2209_t *m, uint8_t step, uint8_t dir, uint8_t ena, uint16_t spr, uint8_t ms,
                  uint8_t ms1, uint8_t ms2) {
    memset(m, 0, sizeof(*m));
    m->step_pin = step; m->dir_pin = dir; m->enable_pin = ena; m->steps_per_rev = spr; m->ms1_pin = ms1; m->ms2_pin = ms2;
    tmc2209_set_microstepping_uart(m, (TMC2209_Microsteps_t)ms);
}
void tmc2209_setup_limit_switches(TMC2209_t *m, uint8_t s, uint8_t e) {
    m->limit_switch_start_pin = s; m->limit_switch_end_pin = e; m->limit_switches_enabled = true;
}
void tmc2209_set_uart_address_pins(TMC2209_t *m, uint8_t a) { m->addr = a; }
void tmc2209_setup_uart(TMC2209_t *m, uart_inst_t *u, uint32_t b, uint8_t a, uint8_t tx, uint8_t rx) {
    (void)b; (void)a; (void)tx; (void)rx; m->uart = u;
}
uint32_t tmc2209_read_register(TMC2209_t *m, uint8_t r) { (void)m; (void)r; return 0x21000000; }
void tmc2209_set_pdn_disable(TMC2209_t *m, bool d) { (void)m; (void)d; }
void tmc2209_set_chopper_mode(TMC2209_t *m, TMC2209_ChopperMode_t c, uint32_t t) { (void)m; (void)c; (void)t; }
void tmc2209_configure_chopconf(TMC2209_t *m, uint8_t t, bool i) { (void)m; (void)t; (void)i; }
void tmc2209_set_chopper_parameters(TMC2209_t *m, uint8_t a, uint8_t b, uint8_t c) { (void)m; (void)a; (void)b; (void)c; }
void tmc2209_set_microstepping_uart(TMC2209_t *m, TMC2209_Microsteps_t ms) {
    m->microsteps = ms == TMC2209_MICROSTEPS_2 ? 2 : ms == TMC2209_MICROSTEPS_8 ? 8 : 16;
}
void tmc2209_set_microstepping_by_pins(TMC2209_t *m, TMC2209_Microsteps_t ms) { tmc2209_set_microstepping_uart(m, ms); }
uint16_t tmc2209_get_microsteps(TMC2209_t *m) { return m->microsteps; }
void tmc2209_set_current_amps(TMC2209_t *m, float r, float h) { (void)m; (void)r; (void)h; }
void tmc2209_enable(TMC2209_t *m, bool e) { (void)m; (void)e; }
void tmc2209_set_direction(TMC2209_t *m, bool d) { m->direction = d; }
bool tmc2209_is_moving(TMC2209_t *m) { (void)m; return P.moving; }
void tmc2209_stop(TMC2209_t *m) { (void)m; P.moving = false; }
void tmc2209_abort_profile_dma(TMC2209_t *m) {
    /* igual que el driver: solo actúa sobre perfiles, no sobre nsteps */
    if (!P.moving || !P.profile) return;
    /* y antes termina los pasos que ya están en los dos buffers de DMA */
    double queued = 2 * TMC2209_PING_PONG_BUFFER_STEPS * UM_PER_STEP / m->microsteps;
    P.left_um = fmin(P.left_um, queued + P.v * P.v / (2 * PROFILE_ACCEL_UMS2));
}
void tmc2209_send_nsteps_at_freq(TMC2209_t *m, int n, float f) {
    if (n == 0 || f <= 0) { P.moving = false; return; }
    m->direction = n > 0;
    double um = UM_PER_STEP / m->microsteps;
    start(m, abs(n) * um, f * um, false);
}
void tmc2209_move_2part_profile_dma(TMC2209_t *m, float fs, uint32_t a1, float fa, uint32_t a2, float ft, uint32_t c,
                                    uint32_t d1, float fd, uint32_t d2, float fe) {
    (void)fs; (void)fa; (void)fd; (void)fe;
    double um = UM_PER_STEP / m->microsteps;
    start(m, (a1 + a2 + c + d1 + d2) * um, ft * um, true);
}
float tmc2209_get_move_progress_pct(TMC2209_t *m) { (void)m; return 0; }
uint32_t tmc2209_read_drv_status(TMC2209_t *m) { (void)m; return 0; }
uint32_t tmc2209_read_gstat(TMC2209_t *m) { (void)m; return P.gstat | P.gstat_hold; }
void tmc2209_clear_gstat(TMC2209_t *m, uint8_t mask) { (void)m; P.gstat &= ~(uint32_t)mask; }
uint16_t tmc2209_read_sg_result(TMC2209_t *m) { (void)m; return 0; }

#endif /* CORE1_PLANT_H */
