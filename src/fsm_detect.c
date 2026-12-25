#include "fsm_detect.h"

#include <string.h>

/* DETECTORS[] */
#include "fsm_detectors.h"

#define DETECTOR_COUNT (sizeof(DETECTORS) / sizeof(DETECTORS[0]))
_Static_assert(DETECTOR_COUNT <= FSM_DETECT_MAX, "Aumentar FSM_DETECT_MAX");

Core1Event_t fsm_detect(FsmDetect_t *d, const FsmCtx_t *ctx, Core1State_t state, uint32_t now_ms) {
    if (state != d->state) {
        d->state = state;
        d->state_since_ms = now_ms;
        memset(d->count, 0, sizeof(d->count));
    }
    d->input[DET_STATE_TIME_S] = (float)(now_ms - d->state_since_ms) / 1000.0f;

    Core1Event_t fired = EV_NONE;
    for (unsigned i = 0; i < DETECTOR_COUNT; i++) {
        const Detector_t *det = &DETECTORS[i];
        float in  = d->input[det->input];
        float thr = (det->threshold == DET_THR_FIXED) ? det->value : d->threshold[det->threshold];

        if (!fsm_listens(state, det->event) || !(det->above ? in > thr : in < thr)) {
            d->count[i] = 0;
            continue;
        }
        if (d->count[i] < det->samples)
            d->count[i]++;
        if (d->count[i] >= det->samples && fired == EV_NONE && fsm_accepts(ctx, state, det->event)) {
            fired = det->event;
            d->count[i] = 0;
            d->fired_input = in;
            d->fired_threshold = thr;
        }
    }
    return fired;
}
