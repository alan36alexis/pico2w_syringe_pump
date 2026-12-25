#ifndef ENCODER_WATCH_H
#define ENCODER_WATCH_H

#include <stdbool.h>
#include <stdint.h>

/**
 * Layer 2 de la FSM: detecta que el encoder no acompaña al motor (carro trabado o encoder
 * sin señal). Lógica pura, sin hardware.
 *
 * La ventana se mide en distancia, no en tiempo fijo: a caudal bajo pasan varios segundos
 * entre cuentas. Constantes ENCODER_WATCH_* en system_config.h.
 */
typedef struct {
    int32_t  ref_count;
    uint32_t ref_ms;
    bool     active;
    bool     progressed; /* ya hubo avance: la holgura de la reductora está tomada */
} EncoderWatch_t;

/**
 * @brief Actualiza la vigilancia. Llamar una vez por ciclo de Core 1.
 *
 * @param monitoring   true mientras el motor ejecuta un movimiento con plazo
 * @param velocity_ums Velocidad pedida; fija cuánto debe esperar
 * @return true si el encoder no avanzó lo esperado (se mantiene hasta que avance o se detenga)
 */
bool encoder_watch_update(EncoderWatch_t *w, bool monitoring, int32_t count,
                          float velocity_ums, uint32_t now_ms);

#endif // ENCODER_WATCH_H
