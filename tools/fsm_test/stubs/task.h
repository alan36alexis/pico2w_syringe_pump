#pragma once
#include "FreeRTOS.h"
#define xTaskCreate(fn, name, stack, arg, prio, handle) ((void)(fn))
