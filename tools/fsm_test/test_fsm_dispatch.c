/**
 * @file test_fsm_dispatch.c
 * @brief Ejecuta en la PC el fsm_dispatch() real y compara su comportamiento con una referencia.
 *
 *   cd tools/fsm_test
 *   gcc -Wall -Wextra -Istubs -I../../headers -I../../lib/tmc2209 -o test_dispatch test_fsm_dispatch.c -lm && ./test_dispatch
 *
 * Recorre cada (estado, evento) con todas las combinaciones de las condiciones que miran los
 * guards y las actions. Registra el estado destino, las llamadas al motor y los cambios de
 * contexto, y los compara con fsm_expected.txt.
 *
 * Si el cambio de comportamiento es intencional: ./test_dispatch --update, y revisar el
 * diff de fsm_expected.txt antes de aceptarlo.
 *
 * Código de salida: 0 = pasa, 1 = falla.
 */

#include "../../src/fsm_table.c" /* mismas tablas y actions que el firmware */

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define EXPECTED_FILE "fsm_expected.txt"
#define NOW_MS        1000u

static const char *const STATE_NAMES[ST_COUNT] = FSM_STATE_NAMES;
static const char *const EVENT_NAMES[EV_COUNT] = FSM_EVENT_NAMES;

/* --- Registro de efectos: los stubs del driver anotan acá --- */
static char s_log[256];

static void note(const char *fmt, ...) {
    size_t n = strlen(s_log);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(s_log + n, sizeof(s_log) - n, fmt, ap);
    va_end(ap);
}

void pio_sm_exec(PIO pio, uint sm, uint instr) { (void)pio; (void)sm; (void)instr; note(" encoder=0"); }
absolute_time_t get_absolute_time(void) { return (absolute_time_t)NOW_MS * 1000u; }
uint32_t to_ms_since_boot(absolute_time_t t) { return (uint32_t)(t / 1000); }
void logger_send_string(const char *fmt, ...) { (void)fmt; }
void logger_send_alarm(SystemEventID_t id, uint8_t sev, Core1State_t st, float v) {
    (void)st; (void)v;
    note(" alarma(0x%04x,%u)", (unsigned)id, (unsigned)sev);
}
void closed_loop_init_move(ClosedLoopState_t *s, float um, float vel, int32_t count) {
    (void)s; (void)count;
    note(" lazo(%.0f,%.0f)", um, vel);
}
void tmc2209_stop(TMC2209_t *m) { (void)m; note(" stop"); }
void tmc2209_abort_profile_dma(TMC2209_t *m) { (void)m; note(" frena"); }
void tmc2209_send_nsteps_at_freq(TMC2209_t *m, int n, float f) { (void)m; note(" nsteps(%d,%.0f)", n, f); }
static void move_stub(TMC2209_t *m, float um, float vel) { (void)m; note(" mueve(%.0f,%.0f)", um, vel); }
static void calib_stub(int32_t count) { note(" guarda_recorrido(%ld)", (long)count); }

/* --- Condiciones que se combinan --- */
enum { C_MOTOR, C_CALIB, C_ANTIBOLUS, C_REMAINING, C_CONTACT, C_SEGMENT, C_KVO, C_IN_KVO, C_COUNT };
static const char *const COND_NAMES[C_COUNT] = { "motor", "calib", "antibolo", "resta", "contacto",
                                               "tramo", "kvo", "en_kvo" };
#define COMBOS (1 << C_COUNT)

static void run(Core1State_t st, Core1Event_t ev, int combo, char *out, size_t size) {
    static TMC2209_t motor;
    ClosedLoopState_t scl = { .waiting_for_correction = true, .expected_target_velocity_ums = 100.0f };
    int32_t enc = 0, a = 0, b = 0, sp = 0;
    FsmCtx_t ctx = {
        .motor = &motor, .move_linear_fn = move_stub, .on_calibration_complete_fn = calib_stub,
        .scl = &scl, .use_quadrature = true,
        .last_encoder_count = &enc, .last_encoder_a = &a, .last_encoder_b = &b,
        .last_speed_encoder_count = &sp,
        .cmd_velocity_ums = 300.0f,
        .cmd_plan = { .count = 1, .seg = {{ 2000.0f, 300.0f }} },
        /* primer tramo de 1000 um en curso; "tramo": queda otro de 500 um */
        .plan = { .count = 1 + (combo >> C_SEGMENT & 1), .seg = {{ 1000.0f, 100.0f }, { 500.0f, 50.0f }} },
        .kvo_enabled = combo >> C_KVO & 1, .kvo_config_ums = 1.0f,
        .kvo_active = combo >> C_IN_KVO & 1, .kvo_velocity_ums = 2.0f,
        .dispense_target_um = 1000.0f, .dispense_velocity_ums = 100.0f,
        .syringe_start_encoder_count = 100,
        .motor_is_moving       = combo >> C_MOTOR & 1,
        .is_calibrating        = combo >> C_CALIB & 1,
        .auto_antibolus        = combo >> C_ANTIBOLUS & 1,
        .has_syringe_contact   = combo >> C_CONTACT & 1,
        /* 1784 cuentas = 1000 um: la dosis de referencia ya entregada */
        .current_encoder_count = (combo >> C_REMAINING & 1) ? 500 : 1784,
        .deadline_active = true, .deadline_ms = 7,
    };
    FsmCtx_t before = ctx;

    s_log[0] = '\0';
    Core1State_t next = fsm_dispatch(&ctx, st, ev);

    if (ctx.deadline_ms != before.deadline_ms) note(" plazo=%lums", (unsigned long)(ctx.deadline_ms - NOW_MS));
    if (!ctx.deadline_active)                  note(" sin_plazo");
    if (ctx.release_pending)
        note(" salida(%ld,+%lums)", (long)ctx.release_steps, (unsigned long)(ctx.release_due_ms - NOW_MS));
    if (ctx.is_calibrating != before.is_calibrating)           note(" calib=%d", ctx.is_calibrating);
    if (ctx.has_syringe_contact != before.has_syringe_contact) note(" contacto=%d", ctx.has_syringe_contact);
    if (ctx.syringe_start_encoder_count != before.syringe_start_encoder_count)
        note(" pos_contacto=%ld", (long)ctx.syringe_start_encoder_count);
    if (ctx.dispense_target_um != before.dispense_target_um) note(" dosis=%.0f", ctx.dispense_target_um);
    if (ctx.segment != before.segment) note(" tramo=%lu", (unsigned long)ctx.segment + 1);
    if (ctx.plan.count == 0)           note(ctx.kvo_active ? " en_kvo" : " olvida_infusion");
    if (!scl.waiting_for_correction)                         note(" sin_correccion");

    if (next == st && s_log[0] == '\0') out[0] = '\0'; /* ignorado */
    else snprintf(out, size, "%s :%s", STATE_NAMES[next], s_log);
}

/* Una línea por resultado distinto; solo nombra las condiciones que influyen en esa celda. */
static void dump(FILE *f) {
    static char res[COMBOS][320];
    for (int s = 0; s < ST_COUNT; s++) {
        if (STATE_NAMES[s] == NULL) continue;
        for (int e = EV_NONE + 1; e < EV_COUNT; e++) {
            if (EVENT_NAMES[e] == NULL) continue;
            int matters = 0;
            for (int c = 0; c < COMBOS; c++) run((Core1State_t)s, (Core1Event_t)e, c, res[c], sizeof(res[c]));
            for (int c = 0; c < COMBOS; c++)
                for (int k = 0; k < C_COUNT; k++)
                    if (strcmp(res[c], res[c ^ (1 << k)]) != 0) matters |= 1 << k;
            for (int c = 0; c < COMBOS; c++) {
                if ((c & ~matters) || res[c][0] == '\0') continue;
                fprintf(f, "%s + %s", STATE_NAMES[s], EVENT_NAMES[e]);
                for (int k = 0; k < C_COUNT; k++)
                    if (matters >> k & 1) fprintf(f, " %s=%d", COND_NAMES[k], c >> k & 1);
                fprintf(f, " -> %s\n", res[c]);
            }
        }
    }
}

#define MAX_LINES 4096
typedef struct { char *line[MAX_LINES]; int n; } Lines_t;

static void load(Lines_t *l, FILE *f) {
    char buf[512];
    while (fgets(buf, sizeof(buf), f)) {
        if (l->n == MAX_LINES) { printf("FALLA: subir MAX_LINES\n"); exit(1); }
        l->line[l->n++] = strdup(buf);
    }
    fclose(f);
}

/* Imprime las líneas de a que no están en b. Cada línea es única. */
static int print_missing(const Lines_t *a, const Lines_t *b, const char *label) {
    int missing = 0;
    for (int i = 0; i < a->n; i++) {
        int j = 0;
        while (j < b->n && strcmp(a->line[i], b->line[j]) != 0) j++;
        if (j == b->n) {
            printf("%s %s", label, a->line[i]);
            missing++;
        }
    }
    return missing;
}

int main(int argc, char **argv) {
    static Lines_t want, got;

    if (argc > 1 && strcmp(argv[1], "--update") == 0) {
        FILE *f = fopen(EXPECTED_FILE, "w");
        if (!f) { perror(EXPECTED_FILE); return 1; }
        dump(f);
        fclose(f);
        printf("%s actualizado: revisar el diff\n", EXPECTED_FILE);
        return 0;
    }

    FILE *fw = fopen(EXPECTED_FILE, "r"), *fg = tmpfile();
    if (!fw || !fg) { perror(EXPECTED_FILE); return 1; }
    dump(fg);
    rewind(fg);
    load(&want, fw);
    load(&got, fg);

    int fail = print_missing(&want, &got, "- esperado:");
    fail += print_missing(&got, &want, "+ obtenido:");
    if (want.n != got.n) fail++;
    printf("%s: %d resultados comparados\n", fail ? "RESULTADO: FALLA" : "RESULTADO: OK", got.n);
    return fail ? 1 : 0;
}
