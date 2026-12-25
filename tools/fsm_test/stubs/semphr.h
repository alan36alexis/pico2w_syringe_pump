#pragma once
#include "FreeRTOS.h"
typedef void *SemaphoreHandle_t;
#define xSemaphoreCreateMutex() ((SemaphoreHandle_t)1)
#define xSemaphoreTake(s, wait) pdTRUE
#define xSemaphoreGive(s) ((void)0)
