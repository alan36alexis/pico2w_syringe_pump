#pragma once
/* Lo mínimo de FreeRTOS para compilar código de Core 0 en core1_live.c: una sola tarea, sin esperas. */
#include <stdbool.h>
#include <stdint.h>
typedef uint32_t TickType_t;
typedef int BaseType_t;
#define pdTRUE 1
#define pdFALSE 0
#define pdMS_TO_TICKS(ms) (ms)
#define portMAX_DELAY 0xFFFFFFFFu
#define portTICK_PERIOD_MS 1
#define configMINIMAL_STACK_SIZE 256
TickType_t xTaskGetTickCount(void);
