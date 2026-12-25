#ifndef DISPENSE_PLAN_H
#define DISPENSE_PLAN_H

#include <stdint.h>

#define DISPENSE_MAX_SEGMENTS 5

// Dosis de uno o más tramos que se entregan seguidos, cada uno con su velocidad.
// La valida cmd_gate.c y la ejecuta la FSM de Core 1.
typedef struct {
    uint32_t count;
    struct {
        float um;   // Avance de este tramo
        float ums;  // Velocidad (um/s)
    } seg[DISPENSE_MAX_SEGMENTS];
} DispensePlan_t;

static inline float dispense_plan_total_um(const DispensePlan_t *plan) {
    float total = 0.0f;
    for (uint32_t i = 0; i < plan->count; i++) total += plan->seg[i].um;
    return total;
}

#endif // DISPENSE_PLAN_H
