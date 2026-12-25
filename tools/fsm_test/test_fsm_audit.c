/**
 * @file test_fsm_audit.c
 * @brief Auditoría en PC de las tablas reales de src/fsm_table.c (trazabilidad IEC 62304).
 *
 *   cd tools/fsm_test
 *   gcc -Wall -Wextra -Istubs -I../../headers -I../../lib/tmc2209 -o test_audit test_fsm_audit.c -lm && ./test_audit
 *
 * Controla que:
 *   1. La cobertura de cada celda (estado, evento) sea la de EXPECTED[]. Agregar o quitar
 *      una fila obliga a actualizar EXPECTED[]: así ningún hueco pasa inadvertido.
 *   2. fsm_default_policy() clasifique toda celda sin fila como IGNORE o ILLEGAL.
 *   3. Cada estado de espera tenga una salida propia a ST_FAULT (Layer 1).
 *
 * EXPECTED[] es la cobertura de hoy, incluidos los defectos anotados en ai_comm/TODO_notes.txt.
 *
 * Código de salida: 0 = pasa, 1 = falla.
 */

#include "../../src/fsm_table.c" /* incluido para acceder a las tablas, que son static */

#include <stdio.h>
#include <string.h>

/* Las actions no se ejecutan: solo hacen falta para enlazar. */
void pio_sm_exec(PIO pio, uint sm, uint instr) { (void)pio; (void)sm; (void)instr; }
absolute_time_t get_absolute_time(void) { return 0; }
uint32_t to_ms_since_boot(absolute_time_t t) { return (uint32_t)(t / 1000); }
void logger_send_string(const char *fmt, ...) { (void)fmt; }
void closed_loop_init_move(ClosedLoopState_t *s, float um, float vel, int32_t count) { (void)s; (void)um; (void)vel; (void)count; }
void tmc2209_stop(TMC2209_t *m) { (void)m; }
void tmc2209_abort_profile_dma(TMC2209_t *m) { (void)m; }
void tmc2209_send_nsteps_at_freq(TMC2209_t *m, int n, float f) { (void)m; (void)n; (void)f; }

/* Una letra por evento, en el orden de Core1Event_t y sin EV_NONE:
 *   G = GLOBAL[]   T = TRANSITIONS[]   . = ignorado   X = ilegal   ? = sin clasificar */
static const struct { const char *name; const char *cells; } EXPECTED[ST_COUNT] = {
    [ST_UNHOMED]            = { "UNHOMED",            "T.......TG.G...G...GG" },
    [ST_HOMING]             = { "HOMING",             ".........G.G..TG...GG" },
    [ST_RELEASING_LSW_START]= { "RELEASING_LSW_START",".........GTG..TG...GG" },
    [ST_READY_AT_HOME]      = { "READY_AT_HOME",      "TT......TG.G...G...GG" },
    [ST_SEARCHING_SYRINGE]  = { "SEARCHING_SYRINGE",  ".........G.G.TTG...GG" },
    [ST_SYRINGE_ENGAGED]    = { "SYRINGE_ENGAGED",    "..T......G.G...G...GG" },
    [ST_DISPENSING]         = { "DISPENSING",         ".........G.G..TGT..GG" },
    [ST_DISPENSE_COMPLETED] = { "DISPENSE_COMPLETED", "T..TTT...G.G...G...GG" },
    [ST_SET_NEW_DISPENSE]   = { "SET_NEW_DISPENSE",   "..T......G.G...G...GG" },
    [ST_SEARCHING_EOT]      = { "SEARCHING_EOT",      ".........G.G..TG...GG" },
    [ST_RELEASING_LSW_END]  = { "RELEASING_LSW_END",  ".........G.GT.TG...GG" },
    [ST_END_OF_TRAVEL]      = { "END_OF_TRAVEL",      "T...T....G.G...G...GG" },
    [ST_FAULT]              = { "FAULT",              "....T................" },
    [ST_OCCLUSION_STOPPING] = { "OCCLUSION_STOPPING", "....T.T..G.G..TG...GG" },
    [ST_OCCLUSION_RELEASE]  = { "OCCLUSION_RELEASE",  "....T....G.G..TG.T.GG" },
    [ST_OCCLUSION_PAUSED]   = { "OCCLUSION_PAUSED",   "....T..T.G.G...G...GG" },
    [ST_MANUAL_OVERRIDE]    = { "MANUAL_OVERRIDE",    "....T....G.G..TG...GG" },
    [ST_CALIB_SEEK_START]   = { "CALIB_SEEK_START",   ".........G.G..TG...GG" },
    [ST_CALIB_SEEK_END]     = { "CALIB_SEEK_END",     ".........G.G..TG...GG" },
    [ST_BRAKING_LSW_START]  = { "BRAKING_LSW_START",  ".........G.G..TG...GG" },
    [ST_BRAKING_LSW_END]    = { "BRAKING_LSW_END",    ".........G.G..TG...GG" },
};

static char classify(Core1State_t st, Core1Event_t ev) {
    if (st != ST_FAULT) {
        for (int i = 0; i < GLOBAL_SIZE; i++)
            if (GLOBAL[i].trigger == ev) return 'G';
    }
    for (int i = 0; i < TRANSITIONS_SIZE; i++)
        if (TRANSITIONS[i].from == st && TRANSITIONS[i].trigger == ev) return 'T';

    switch (fsm_default_policy(st, ev)) {
    case POL_IGNORE:  return '.';
    case POL_ILLEGAL: return 'X';
    default:          return '?';
    }
}

static bool has_fault_exit(Core1State_t st) {
    for (int i = 0; i < TRANSITIONS_SIZE; i++)
        if (TRANSITIONS[i].from == st && TRANSITIONS[i].to == ST_FAULT) return true;
    return false;
}

int main(void) {
    static const Core1State_t WAIT_STATES[] = {
        ST_HOMING,              ST_SEARCHING_EOT,     ST_CALIB_SEEK_START, ST_CALIB_SEEK_END,
        ST_RELEASING_LSW_START, ST_RELEASING_LSW_END, ST_OCCLUSION_RELEASE,
    };
    int fail = 0, count[128] = {0};

    for (int s = 0; s < ST_COUNT; s++) {
        char row[EV_COUNT] = "";
        for (int e = EV_NONE + 1; e < EV_COUNT; e++) {
            char c = classify((Core1State_t)s, (Core1Event_t)e);
            row[e - 1] = c;
            count[(int)c]++;
        }
        bool ok = strcmp(row, EXPECTED[s].cells) == 0 && strchr(row, '?') == NULL;
        printf("%-20s %s%s\n", EXPECTED[s].name, row, ok ? "" : "  <- FALLA, esperado:");
        if (!ok) {
            printf("%-20s %s\n", "", EXPECTED[s].cells);
            fail++;
        }
    }

    for (size_t i = 0; i < sizeof(WAIT_STATES) / sizeof(WAIT_STATES[0]); i++) {
        if (!has_fault_exit(WAIT_STATES[i])) {
            printf("FALLA: %s no tiene salida propia a ST_FAULT\n", EXPECTED[WAIT_STATES[i]].name);
            fail++;
        }
    }

    printf("global=%d local=%d ignorado=%d ilegal=%d sin_clasificar=%d\n",
           count['G'], count['T'], count['.'], count['X'], count['?']);
    printf("%s\n", fail ? "RESULTADO: FALLA" : "RESULTADO: OK");
    return fail ? 1 : 0;
}
