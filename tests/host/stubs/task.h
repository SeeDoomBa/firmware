#pragma once
#include "FreeRTOS.h"
typedef void *TaskHandle_t;
BaseType_t xTaskCreate(void (*f)(void*), const char*, uint32_t, void*, UBaseType_t, TaskHandle_t*);
void vTaskDelayUntil(TickType_t*, TickType_t); void vTaskDelay(TickType_t); TickType_t xTaskGetTickCount(void); void vTaskStartScheduler(void);
