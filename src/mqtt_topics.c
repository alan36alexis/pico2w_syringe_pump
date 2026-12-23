#include "mqtt_topics.h"
#include <stdio.h>

// Max topic: "bj/" + 16 chars id + "/telemetry/realtime" + null = 40 chars; 56 gives margin.
#define TOPIC_BUF_LEN 56

static char s_status[TOPIC_BUF_LEN];
static char s_telemetry_realtime[TOPIC_BUF_LEN];
static char s_telemetry_session[TOPIC_BUF_LEN];
static char s_telemetry_diag[TOPIC_BUF_LEN];
static char s_state[TOPIC_BUF_LEN];
static char s_event[TOPIC_BUF_LEN];
static char s_cmd[TOPIC_BUF_LEN];
static char s_cmd_ack[TOPIC_BUF_LEN];

void topics_init(const char *device_id) {
    snprintf(s_status,             sizeof(s_status),             "bj/%s/status",             device_id);
    snprintf(s_telemetry_realtime, sizeof(s_telemetry_realtime), "bj/%s/telemetry/realtime",  device_id);
    snprintf(s_telemetry_session,  sizeof(s_telemetry_session),  "bj/%s/telemetry/session",   device_id);
    snprintf(s_telemetry_diag,     sizeof(s_telemetry_diag),     "bj/%s/telemetry/diag",      device_id);
    snprintf(s_state,              sizeof(s_state),              "bj/%s/state",               device_id);
    snprintf(s_event,              sizeof(s_event),              "bj/%s/event",               device_id);
    snprintf(s_cmd,                sizeof(s_cmd),                "bj/%s/cmd",                 device_id);
    snprintf(s_cmd_ack,            sizeof(s_cmd_ack),            "bj/%s/cmd/ack",             device_id);
}

const char* topic_status(void)             { return s_status; }
const char* topic_telemetry_realtime(void) { return s_telemetry_realtime; }
const char* topic_telemetry_session(void)  { return s_telemetry_session; }
const char* topic_telemetry_diag(void)     { return s_telemetry_diag; }
const char* topic_state(void)              { return s_state; }
const char* topic_event(void)              { return s_event; }
const char* topic_cmd(void)                { return s_cmd; }
const char* topic_cmd_ack(void)            { return s_cmd_ack; }
