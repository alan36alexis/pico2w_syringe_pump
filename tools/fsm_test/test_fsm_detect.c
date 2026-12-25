/**
 * @file test_fsm_detect.c
 * @brief Prueba src/fsm_detect.c con una tabla propia, independiente de fsm.json.
 *
 *   cd tools/fsm_test
 *   gcc -Wall -Wextra -Istubs -I../../headers -I../../lib/tmc2209 -o test_detect test_fsm_detect.c && ./test_detect
 *
 * Código de salida: 0 = pasa, 1 = falla.
 */

#include "fsm_detect.h"

/* Reemplaza a la tabla generada */
#define FSM_DETECTORS_H
#define EV_A ((Core1Event_t)1) /* fuerza > umbral configurable, 3 lecturas */
#define EV_B ((Core1Event_t)2) /* burbuja < 1,5 V, 2 lecturas */
#define EV_T ((Core1Event_t)3) /* 2 s en el estado */
#define EV_G ((Core1Event_t)4) /* posición > 10 mm, con un guard en la fila */
static const Detector_t DETECTORS[] = {
    { EV_A, DET_FORCE_V, true, DET_THR_OCCLUSION, 0.0f, 3 },
    { EV_G, DET_POSITION_MM, true, DET_THR_FIXED, 10.0f, 1 },
    { EV_B, DET_BUBBLE_V, false, DET_THR_FIXED, 1.5f, 2 },
    { EV_T, DET_STATE_TIME_S, true, DET_THR_FIXED, 2.0f, 1 },
};
#include "../../src/fsm_detect.c"

#include <stdio.h>

#define IDLE ((Core1State_t)0) /* no atiende ningún evento */
#define RUN  ((Core1State_t)1) /* los atiende a todos */
#define RUN2 ((Core1State_t)2) /* ídem */

static bool s_guard;
bool fsm_listens(Core1State_t st, Core1Event_t ev) { (void)ev; return st != IDLE; }
bool fsm_accepts(const FsmCtx_t *ctx, Core1State_t st, Core1Event_t ev) {
    (void)ctx;
    return fsm_listens(st, ev) && (ev != EV_G || s_guard);
}

static FsmDetect_t d;
static uint32_t    now;
static int         fails;

static Core1Event_t tick(Core1State_t st) { now += 10; return fsm_detect(&d, NULL, st, now); }
static void reset(void) {
    d = (FsmDetect_t){ .input = { [DET_FORCE_V] = 0.1f, [DET_BUBBLE_V] = 3.0f }, .threshold = { [DET_THR_OCCLUSION] = 0.5f } };
    s_guard = true;
    tick(IDLE);
}
static void expect(const char *name, bool ok) {
    if (!ok) { fails++; printf("FALLA: %s\n", name); }
}

int main(void) {
    reset();
    expect("sin condición no hay evento", tick(RUN) == EV_NONE);

    d.input[DET_FORCE_V] = 0.6f;
    expect("espera las lecturas seguidas", tick(RUN) == EV_NONE && tick(RUN) == EV_NONE);
    expect("emite en la tercera", tick(RUN) == EV_A);
    expect("vuelve a contar después de emitir", tick(RUN) == EV_NONE && tick(RUN) == EV_NONE && tick(RUN) == EV_A);

    reset();
    d.input[DET_FORCE_V] = 0.6f;
    tick(RUN); tick(RUN);
    d.input[DET_FORCE_V] = 0.4f;
    tick(RUN);
    d.input[DET_FORCE_V] = 0.6f;
    expect("una lectura mala reinicia la cuenta", tick(RUN) == EV_NONE && tick(RUN) == EV_NONE && tick(RUN) == EV_A);

    reset();
    d.input[DET_FORCE_V] = 0.5f;
    expect("igual al umbral no alcanza", tick(RUN) == EV_NONE && tick(RUN) == EV_NONE && tick(RUN) == EV_NONE);
    d.threshold[DET_THR_OCCLUSION] = 0.3f;
    expect("el umbral se cambia en marcha", tick(RUN) == EV_NONE && tick(RUN) == EV_NONE && tick(RUN) == EV_A);

    reset();
    d.input[DET_FORCE_V] = 0.6f;
    for (int i = 0; i < 5; i++) expect("no se evalúa donde nadie lo atiende", tick(IDLE) == EV_NONE);
    expect("no arrastra lecturas de otro estado", tick(RUN) == EV_NONE && tick(RUN) == EV_NONE);
    expect("cambiar de estado reinicia la cuenta", tick(RUN2) == EV_NONE && tick(RUN2) == EV_NONE && tick(RUN2) == EV_A);

    reset();
    d.input[DET_BUBBLE_V] = 0.2f;
    expect("condición menor que", tick(RUN) == EV_NONE && tick(RUN) == EV_B);
    expect("informa lectura y umbral", d.fired_input == 0.2f && d.fired_threshold == 1.5f);

    reset();
    d.input[DET_BUBBLE_V] = 0.2f;
    d.input[DET_POSITION_MM] = 11.0f;
    s_guard = false;
    expect("un guard que no se cumple no tapa a los demás", tick(RUN) == EV_NONE && tick(RUN) == EV_B);
    s_guard = true;
    expect("al cumplirse el guard se emite", tick(RUN) == EV_G);
    expect("gana el primero de la tabla", tick(RUN) == EV_G);
    d.input[DET_POSITION_MM] = 0.0f;
    expect("el postergado se emite después", tick(RUN) == EV_B);

    reset();
    int n = 0;
    while (tick(RUN) == EV_NONE && n < 1000) n++;
    expect("tiempo en el estado", n >= 199 && n <= 202);
    expect("el tiempo se reinicia al cambiar", tick(RUN2) == EV_NONE);

    printf("RESULTADO: %s\n", fails ? "FALLA" : "OK");
    return fails ? 1 : 0;
}
