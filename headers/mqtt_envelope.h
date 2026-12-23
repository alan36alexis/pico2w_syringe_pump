#ifndef MQTT_ENVELOPE_H
#define MQTT_ENVELOPE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MQTT_CMD_MAX_LEN 128 // Comando más largo admitido, con '\0'

typedef struct {
    bool    has_cid;
    int32_t cid;
    char    cmd[MQTT_CMD_MAX_LEN];
} MqttEnvelope_t;

// Interpreta el payload de bj/{id}/cmd. Lógica pura, testeable en host.
//   - Objeto JSON plano {"cid":N,"cmd":"..."}: admite espacios, cualquier orden
//     de claves y claves desconocidas con valor escalar. 'cid' es opcional.
//   - Texto plano: solo "stop" y "stop_imm", para que una parada nunca se
//     pierda por el formato.
// Devuelve false si el formato no es válido; 'cid' queda cargado si se llegó a leer.
bool mqtt_envelope_parse(const char *payload, MqttEnvelope_t *out);

#endif // MQTT_ENVELOPE_H
