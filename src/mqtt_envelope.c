#include "mqtt_envelope.h"
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

static const char *skip_ws(const char *p) {
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    return p;
}

// Lee un string JSON (p apunta a la comilla inicial). Devuelve el puntero
// posterior a la comilla final, o NULL si está mal formado o no entra en 'out'.
// Con out == NULL solo lo saltea.
static const char *read_string(const char *p, char *out, size_t size) {
    size_t n = 0;
    if (*p++ != '"') return NULL;
    while (*p != '"') {
        char c = *p++;
        if (c == '\0') return NULL;
        if (c == '\\') {
            c = *p++;
            // Sin soporte de \uXXXX ni caracteres de control: no hay comandos que los usen
            if (c != '"' && c != '\\' && c != '/') return NULL;
        }
        if (out != NULL) {
            if (n + 1 >= size) return NULL;
            out[n++] = c;
        }
    }
    if (out != NULL) out[n] = '\0';
    return p + 1;
}

// Saltea un escalar (número, true, false, null o string). No admite anidamiento.
static const char *skip_scalar(const char *p) {
    if (*p == '"') return read_string(p, NULL, 0);
    const char *start = p;
    while (isalnum((unsigned char)*p) || *p == '-' || *p == '+' || *p == '.') p++;
    return p == start ? NULL : p;
}

static void trim(char *s) {
    char *start = (char *)skip_ws(s);
    size_t len = strlen(start);
    while (len > 0 && isspace((unsigned char)start[len - 1])) len--;
    memmove(s, start, len);
    s[len] = '\0';
}

static bool parse_plain_stop(const char *payload, MqttEnvelope_t *out) {
    static const char *const allowed[] = {"stop", "stop_imm", "STOP", "STOP_IMM"};
    size_t len = strlen(payload);
    if (len >= sizeof(out->cmd)) return false;
    memcpy(out->cmd, payload, len + 1);
    trim(out->cmd);
    for (size_t i = 0; i < sizeof(allowed) / sizeof(allowed[0]); i++)
        if (strcmp(out->cmd, allowed[i]) == 0) return true;
    return false;
}

bool mqtt_envelope_parse(const char *payload, MqttEnvelope_t *out) {
    bool has_cmd = false;
    memset(out, 0, sizeof(*out));

    const char *p = skip_ws(payload);
    if (*p != '{') return parse_plain_stop(p, out);
    p = skip_ws(p + 1);

    for (;;) {
        char key[16];
        const char *key_start = p;
        p = read_string(p, key, sizeof(key));
        if (p == NULL) { // Clave más larga que las conocidas: se ignora
            key[0] = '\0';
            p = read_string(key_start, NULL, 0);
            if (p == NULL) return false;
        }
        p = skip_ws(p);
        if (*p++ != ':') return false;
        p = skip_ws(p);

        if (strcmp(key, "cid") == 0) {
            char *end;
            long v = strtol(p, &end, 10);
            if (end == p || v < 0 || v > INT32_MAX) return false;
            out->cid = (int32_t)v;
            out->has_cid = true;
            p = end;
        } else if (strcmp(key, "cmd") == 0) {
            p = read_string(p, out->cmd, sizeof(out->cmd));
            if (p == NULL) return false;
            has_cmd = true;
        } else {
            p = skip_scalar(p);
            if (p == NULL) return false;
        }

        p = skip_ws(p);
        if (*p == '}') break;
        if (*p++ != ',') return false;
        p = skip_ws(p);
    }
    if (*skip_ws(p + 1) != '\0') return false;

    trim(out->cmd);
    return has_cmd && out->cmd[0] != '\0';
}
