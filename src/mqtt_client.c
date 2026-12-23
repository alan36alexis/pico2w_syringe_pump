#include "mqtt_client.h"
#include "mqtt_topics.h"
#include "mqtt_envelope.h"
#include "lwip/apps/mqtt.h"
#include "cmd_dispatcher.h"
#include "serial_consumer.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "config_manager.h"
#include "pico/cyw43_arch.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "system_queues.h"

static volatile uint32_t s_mqtt_tx_drops = 0;
static volatile uint32_t s_mqtt_rx_drops = 0;

// Telemetría saliente y comandos entrantes
typedef struct {
    char topic[64];
    char payload[MQTT_MAX_PAYLOAD];
} mqtt_msg_t;

// Estado, eventos, alarmas y ACK salientes
typedef struct {
    char topic[64];
    char payload[MQTT_CRITICAL_MAX_PAYLOAD];
    bool retain;
} mqtt_critical_msg_t;

static QueueHandle_t mqtt_critical_queue = NULL;
static QueueHandle_t mqtt_telemetry_queue = NULL;
static TaskHandle_t s_tx_task = NULL;
static QueueHandle_t mqtt_rx_queue = NULL;

static mqtt_client_t *mqtt_client = NULL;
static volatile bool mqtt_connected = false;

void mqtt_client_queue_init(void) {
    if (mqtt_critical_queue == NULL) {
        mqtt_critical_queue = xQueueCreate(MQTT_CRITICAL_QUEUE_LEN, sizeof(mqtt_critical_msg_t));
    }
    if (mqtt_telemetry_queue == NULL) {
        mqtt_telemetry_queue = xQueueCreate(MQTT_TELEMETRY_QUEUE_LEN, sizeof(mqtt_msg_t));
    }
    if (mqtt_rx_queue == NULL) {
        mqtt_rx_queue = xQueueCreate(10, sizeof(mqtt_msg_t));
    }
}

static char s_rx_topic[64];

static void mqtt_incoming_data_cb(void *arg, const u8_t *data, u16_t len, u8_t flags) {
    (void)arg;

    if (mqtt_rx_queue == NULL) return;
    if (!(flags & MQTT_DATA_FLAG_LAST)) return; // ignore fragmented payloads

    mqtt_msg_t rx_msg;
    strncpy(rx_msg.topic, s_rx_topic, sizeof(rx_msg.topic) - 1);
    rx_msg.topic[sizeof(rx_msg.topic) - 1] = '\0';

    u16_t copy_len = len < (sizeof(rx_msg.payload) - 1) ? len : (sizeof(rx_msg.payload) - 1);
    memcpy(rx_msg.payload, data, copy_len);
    rx_msg.payload[copy_len] = '\0';

    if (xQueueSendToBack(mqtt_rx_queue, &rx_msg, 0) != pdTRUE) s_mqtt_rx_drops++;
}

static void publish_ack(const MqttEnvelope_t *env, bool accepted, const char *reason) {
    char cid[12] = "null"; // Sin cid legible: el emisor igual se entera del resultado
    char ack[96];
    if (env->has_cid) snprintf(cid, sizeof(cid), "%ld", (long)env->cid);
    if (accepted)
        snprintf(ack, sizeof(ack), "{\"cid\":%s,\"result\":\"accepted\"}", cid);
    else
        snprintf(ack, sizeof(ack), "{\"cid\":%s,\"result\":\"rejected\",\"reason\":\"%s\"}", cid, reason);
    mqtt_client_publish_critical(topic_cmd_ack(), ack, false);
}

void mqtt_rx_task(void *params) {
    (void)params;
    mqtt_msg_t msg;
    MqttEnvelope_t env;

    while (1) {
        if (xQueueReceive(mqtt_rx_queue, &msg, portMAX_DELAY) == pdTRUE) {
            if (!mqtt_envelope_parse(msg.payload, &env)) {
                serial_log("CMD", "ERR=mqtt_bad_format");
                publish_ack(&env, false, "bad_format");
                continue;
            }
            CmdDispatchResult_t r = cmd_dispatch_string(env.cmd, CMD_SRC_MQTT,
                                                        env.has_cid ? env.cid : -1);
            publish_ack(&env, r.accepted, r.reason);
        }
    }
}

static void mqtt_incoming_publish_cb(void *arg, const char *topic, u32_t tot_len) {
    (void)arg;
    (void)tot_len;
    strncpy(s_rx_topic, topic, sizeof(s_rx_topic) - 1);
    s_rx_topic[sizeof(s_rx_topic) - 1] = '\0';
}

static void mqtt_request_cb(void *arg, err_t err) {
    (void)arg;
    if (err != ERR_OK)
        s_mqtt_tx_drops++;
}

static void mqtt_connection_cb(mqtt_client_t *client, void *arg, mqtt_connection_status_t status) {
    (void)arg;
    if (status == MQTT_CONNECT_ACCEPTED) {
        mqtt_connected = true;
        CORE0_EMIT(EV_NET_MQTT_CONN, param, (uint32_t)0);

        mqtt_set_inpub_callback(client, mqtt_incoming_publish_cb, mqtt_incoming_data_cb, NULL);

        err_t err = mqtt_subscribe(client, topic_cmd(), 1, mqtt_request_cb, NULL);
        if (err != ERR_OK) {
            serial_log("!NET", "ERR=mqtt_sub code=%d", err);
        }

        // Publish online status with retain so the dashboard always sees it
        char online[96];
        snprintf(online, sizeof(online),
            "{\"state\":\"online\",\"id\":\"%s\",\"type\":\"hardware\",\"fw\":\"v1.0.0\"}",
            g_sys_config.device_id);
        mqtt_publish(client, topic_status(), online, strlen(online), 1, 1, mqtt_request_cb, NULL);
    } else {
        mqtt_connected = false;
        CORE0_EMIT(EV_NET_MQTT_DISC, param, (uint32_t)status);
    }
}

static err_t publish_now(const char *topic, const char *payload, uint8_t qos, bool retain) {
    cyw43_arch_lwip_begin();
    err_t err = mqtt_publish(mqtt_client, topic, payload, strlen(payload), qos, retain,
                             mqtt_request_cb, NULL);
    cyw43_arch_lwip_end();
    return err;
}

void mqtt_client_task(void *params) {
    (void)params;
    s_tx_task = xTaskGetCurrentTaskHandle();
    ip_addr_t broker_ip;
    ipaddr_aton(g_sys_config.mqtt_ip, &broker_ip);

    cyw43_arch_lwip_begin();
    mqtt_client = mqtt_client_new();
    cyw43_arch_lwip_end();

    if (mqtt_client == NULL) {
        serial_log("!NET", "ERR=mqtt_client_create");
        vTaskDelete(NULL);
        return;
    }

    topics_init(g_sys_config.device_id);

    // Estáticos: lwIP conserva el puntero y se reutilizan en cada reconexión
    static char offline[80];
    snprintf(offline, sizeof(offline),
             "{\"state\":\"offline\",\"id\":\"%s\",\"type\":\"hardware\"}", g_sys_config.device_id);

    struct mqtt_connect_client_info_t ci;
    memset(&ci, 0, sizeof(ci));
    ci.client_id  = g_sys_config.device_id;
    ci.keep_alive = 60;
    ci.will_topic  = topic_status();
    ci.will_msg    = offline;
    ci.will_qos    = 1;
    ci.will_retain = 1;

    // Retry loop
    static mqtt_msg_t msg;
    static mqtt_critical_msg_t crit;
    bool crit_pending = false; // 'crit' espera lugar en el buffer de lwIP
    while (1) {
        cyw43_arch_lwip_begin();
        bool is_connected = mqtt_client_is_connected(mqtt_client);
        cyw43_arch_lwip_end();

        if (!is_connected) {
            // Update broker IP in case it was changed dynamically
            ipaddr_aton(g_sys_config.mqtt_ip, &broker_ip);

            mqtt_connected = false;
            xQueueReset(mqtt_telemetry_queue); // Muestras viejas: no sirven al reconectar

            int link_status = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
            if (link_status == CYW43_LINK_UP) {
                cyw43_arch_lwip_begin();
                err_t err = mqtt_client_connect(mqtt_client, &broker_ip, g_sys_config.mqtt_port, mqtt_connection_cb, NULL, &ci);
                cyw43_arch_lwip_end();

                if (err != ERR_OK && err != -10 /* ERR_ISCONN: conexión ya en curso */) {
                    serial_log("!NET", "ERR=mqtt_connect code=%d", err);
                }
            }
            vTaskDelay(pdMS_TO_TICKS(MQTT_TASK_DELAY_MS));
        } else {
            // Lo crítico sale primero y se reintenta hasta que lwIP lo acepta.
            // La telemetría espera a que no quede nada crítico.
            err_t err = ERR_OK;
            while (mqtt_connected &&
                   (crit_pending || xQueueReceive(mqtt_critical_queue, &crit, 0) == pdTRUE)) {
                crit_pending = true;
                err = publish_now(crit.topic, crit.payload, 1, crit.retain);
                if (err != ERR_OK) break;
                crit_pending = false;
            }
            if (mqtt_connected && !crit_pending &&
                xQueueReceive(mqtt_telemetry_queue, &msg, 0) == pdTRUE) {
                err = publish_now(msg.topic, msg.payload, 0, false);
                if (err != ERR_OK) {
                    s_mqtt_tx_drops++;
                    serial_log("!NET", "ERR=mqtt_publish code=%d topic=%s len=%u",
                               err, msg.topic, (unsigned)strlen(msg.payload));
                }
                continue; // Puede haber llegado algo crítico
            }
            // Cada publicación despierta a la tarea; si lwIP está lleno, se reintenta en breve
            if (crit_pending)
                vTaskDelay(pdMS_TO_TICKS(20));
            else
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        }
    }
}

static void wake_tx_task(void) {
    if (s_tx_task != NULL) xTaskNotifyGive(s_tx_task);
}

// Encola; si no hay lugar descarta el mensaje más viejo de esa misma cola.
static bool enqueue_drop_oldest(QueueHandle_t queue, const void *item, void *scratch) {
    if (xQueueSendToBack(queue, item, 0) == pdTRUE) return true;
    if (xQueueReceive(queue, scratch, 0) == pdTRUE) s_mqtt_tx_drops++;
    return xQueueSendToBack(queue, item, 0) == pdTRUE;
}

bool mqtt_client_publish(const char *topic, const char *payload) {
    if (mqtt_telemetry_queue == NULL || !mqtt_connected) return false;
    mqtt_msg_t msg, oldest;
    snprintf(msg.topic, sizeof(msg.topic), "%s", topic);
    snprintf(msg.payload, sizeof(msg.payload), "%s", payload);
    bool ok = enqueue_drop_oldest(mqtt_telemetry_queue, &msg, &oldest);
    wake_tx_task();
    return ok;
}

bool mqtt_client_publish_critical(const char *topic, const char *payload, bool retain) {
    if (mqtt_critical_queue == NULL) return false;
    mqtt_critical_msg_t msg = {.retain = retain}, oldest;
    snprintf(msg.topic, sizeof(msg.topic), "%s", topic);
    snprintf(msg.payload, sizeof(msg.payload), "%s", payload);
    bool ok = enqueue_drop_oldest(mqtt_critical_queue, &msg, &oldest);
    wake_tx_task();
    return ok;
}

uint32_t mqtt_get_rx_drops(void) {
    return s_mqtt_rx_drops;
}

uint32_t mqtt_get_tx_drops(void) {
    return s_mqtt_tx_drops;
}

void mqtt_client_force_reconnect(void) {
    if (mqtt_client != NULL && mqtt_client_is_connected(mqtt_client)) {
        serial_log("NET", "mqtt=DISCONNECTING_FORCED");
        cyw43_arch_lwip_begin();
        mqtt_disconnect(mqtt_client);
        cyw43_arch_lwip_end();
    }
}
