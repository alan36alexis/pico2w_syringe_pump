#include "system_diag.h"
#include "system_config.h"
#include "system_queues.h"
#include "mqtt_client.h"
#include "pico/cyw43_arch.h"
#include "FreeRTOS.h"
#include "task.h"
#include <unistd.h>

#define DIAG_PRIORITY    1
#define DIAG_STACK_WORDS (configMINIMAL_STACK_SIZE * 4)

// Memoria que malloc nunca llegó a pedir: el mínimo histórico de RAM libre.
// No se usa mallinfo(): recorre las listas de malloc sin tomar su mutex.
static uint32_t heap_never_used(void) {
    extern char __StackLimit;
    return (uint32_t)(&__StackLimit - (char *)sbrk(0));
}

static int8_t read_rssi(void) {
    int32_t rssi = 0;
    if (cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) != CYW43_LINK_UP ||
        cyw43_wifi_get_rssi(&cyw43_state, &rssi) != 0 || rssi >= 0 || rssi < INT8_MIN)
        return WIFI_RSSI_UNKNOWN;
    return (int8_t)rssi;
}

static void task_system_diag(void *arg) {
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(SYSTEM_DIAG_PERIOD_MS));
        CORE0_EMIT(EV_SYS_HEAP_UPD, sys_health,
                   ((DtoSysHealth_t){.min_free_heap_bytes = heap_never_used(),
                                     .mqtt_tx_drops       = mqtt_get_tx_drops(),
                                     .mqtt_rx_drops       = mqtt_get_rx_drops(),
                                     .wifi_rssi_dbm       = read_rssi()}));
    }
}

void system_diag_start(void) {
    xTaskCreate(task_system_diag, "SysDiag", DIAG_STACK_WORDS, NULL, DIAG_PRIORITY, NULL);
}
