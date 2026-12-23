// Test en host del parser de comandos MQTT (no requiere Pico SDK):
//   cd tools/mqtt_test
//   gcc -Wall -Wextra -I../../headers -o test_envelope test_mqtt_envelope.c ../../src/mqtt_envelope.c && ./test_envelope
#include "mqtt_envelope.h"
#include <stdio.h>
#include <string.h>

static int s_fail = 0;

static void ok(const char *in, int cid, const char *cmd) { // cid < 0: sin cid
    MqttEnvelope_t e;
    bool r = mqtt_envelope_parse(in, &e);
    if (!r || e.has_cid != (cid >= 0) || (cid >= 0 && e.cid != cid) || strcmp(e.cmd, cmd) != 0) {
        printf("FAIL (debe aceptar): %s\n", in);
        s_fail++;
    }
}

static void bad(const char *in, int cid) {
    MqttEnvelope_t e;
    if (mqtt_envelope_parse(in, &e) || e.has_cid != (cid >= 0) || (cid >= 0 && e.cid != cid)) {
        printf("FAIL (debe rechazar): %s\n", in);
        s_fail++;
    }
}

int main(void) {
    ok("{\"cid\":17,\"cmd\":\"fsm_dispense,30000.0,500.0\"}", 17, "fsm_dispense,30000.0,500.0");
    ok("{\"cid\": 1, \"cmd\": \"stop\"}", 1, "stop");
    ok(" {\r\n\t\"cmd\" : \" stop_imm \" , \"cid\" : 2 }\n", 2, "stop_imm");
    ok("{\"cmd\":\"stop\"}", -1, "stop");
    ok("{\"cid\":3,\"origen\":\"x,}\",\"clave_muy_larga_desconocida\":true,\"cmd\":\"stop\"}", 3, "stop");
    ok("{\"cid\":2147483647,\"cmd\":\"config_wifi,a\\\"b,c\\\\d\"}", 2147483647, "config_wifi,a\"b,c\\d");
    ok("stop", -1, "stop");
    ok(" STOP_IMM\n", -1, "STOP_IMM");

    bad("", -1);
    bad("fsm_home,1500", -1);
    bad("stopx", -1);
    bad("{}", -1);
    bad("{\"cid\":4}", 4);
    bad("{\"cid\":5,\"cmd\":\"\"}", 5);
    bad("{\"cid\":6,\"cmd\":\"stop\"", 6);
    bad("{\"cid\":7,\"cmd\":\"stop", 7);
    bad("{\"cid\":8,\"cmd\":\"stop\"} x", 8);
    bad("{\"cid\":9,\"cmd\":{\"a\":1}}", 9);
    bad("{\"cid\":\"10\",\"cmd\":\"stop\"}", -1);
    bad("{\"cid\":-1,\"cmd\":\"stop\"}", -1);
    bad("{\"cid\":11,\"cmd\":\"a\\u0041\"}", 11);

    char big[200];
    memset(big, 'a', sizeof(big));
    memcpy(big, "{\"cid\":12,\"cmd\":\"", 17);
    strcpy(big + 190, "\"}");
    bad(big, 12);

    printf(s_fail ? "%d fallas\n" : "OK\n", s_fail);
    return s_fail != 0;
}
