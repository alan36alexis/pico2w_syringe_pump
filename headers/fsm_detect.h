#ifndef FSM_DETECT_H
#define FSM_DETECT_H

#include "fsm_table.h"

#include <stdbool.h>
#include <stdint.h>

/**
 * Convierte lecturas de sensores en eventos de la FSM. La tabla sale de "detectors" en
 * tools/fsm_gen/fsm.json (headers/fsm_detectors.h es generado).
 *
 * Un detector se evalúa solo en los estados que tienen una transición con su evento.
 * Los finales de carrera, el encoder y el TMC2209 no pasan por acá: son protecciones y se
 * tratan en core1_main.c.
 */

typedef enum {
    DET_FORCE_V,      /* Sensor de fuerza, V en el ADC */
    DET_BUBBLE_V,     /* Sensor óptico de burbuja, V en el ADC (bajo = aire) */
    DET_SUPPLY_V,     /* VBUS, antes del divisor */
    DET_POSITION_MM,  /* Encoder; vale después del homing */
    DET_STATE_TIME_S, /* Tiempo en el estado actual; lo calcula fsm_detect() */
    DET_INPUT_COUNT
} DetInput_t;

typedef enum {
    DET_THR_FIXED,    /* Usa Detector_t.value */
    DET_THR_CONTACT,  /* Los demás se cambian en marcha con CMD_SET_ADC_THRESHOLDS */
    DET_THR_OCCLUSION,
    DET_THR_OCC_RELEASE,
    DET_THR_COUNT
} DetThreshold_t;

typedef struct {
    Core1Event_t   event;
    DetInput_t     input;
    bool           above;     /* true: lectura > umbral. false: lectura < umbral */
    DetThreshold_t threshold;
    float          value;
    uint8_t        samples;   /* lecturas seguidas necesarias, una por ciclo (~10 ms) */
} Detector_t;

#define FSM_DETECT_MAX 16

typedef struct {
    /* Los completa core1_main.c */
    float        input[DET_INPUT_COUNT];
    float        threshold[DET_THR_COUNT];
    /* Internos */
    uint8_t      count[FSM_DETECT_MAX];
    Core1State_t state;
    uint32_t     state_since_ms;
    /* Lectura y umbral del último evento, para el log */
    float        fired_input;
    float        fired_threshold;
} FsmDetect_t;

/**
 * @brief Evalúa los detectores del estado actual. Llamar una vez por ciclo.
 *
 * Si se cumplen varios gana el primero de la tabla. Un evento cuyo guard no se cumple no se
 * emite: taparía a los demás sin producir ningún cambio.
 *
 * @return El evento detectado o EV_NONE
 */
Core1Event_t fsm_detect(FsmDetect_t *d, const FsmCtx_t *ctx, Core1State_t state, uint32_t now_ms);

#endif // FSM_DETECT_H
