#include "encoder_watch.h"
#include "system_config.h"

#include <math.h>
#include <stdlib.h>

bool encoder_watch_update(EncoderWatch_t *w, bool monitoring, int32_t count,
                          float velocity_ums, uint32_t now_ms) {
    if (!monitoring) {
        w->active = false;
        return false;
    }
    if (!w->active) {
        *w = (EncoderWatch_t){ .ref_count = count, .ref_ms = now_ms, .active = true };
        return false;
    }

    /* Con un solo canal la cuenta va y vuelve entre dos valores: eso no es avance. */
    if (labs((long)count - (long)w->ref_count) >= ENCODER_WATCH_MIN_COUNTS) {
        w->ref_count  = count;
        w->ref_ms     = now_ms;
        w->progressed = true;
        return false;
    }

    float dist_um   = w->progressed ? ENCODER_WATCH_RUN_UM : ENCODER_WATCH_START_UM;
    float window_ms = w->progressed ? ENCODER_WATCH_RUN_MIN_MS : ENCODER_WATCH_START_MIN_MS;
    if (velocity_ums > 0.0f)
        window_ms = fmaxf(window_ms, dist_um / velocity_ums * 1000.0f);
    return (float)(now_ms - w->ref_ms) > window_ms;
}
