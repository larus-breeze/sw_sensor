// Host stub: the FreeRTOS calls used by CAN_bridge.cpp. Queues are plain
// byte FIFOs; the tick count is the simulated time (1 tick = 1 ms).
#pragma once
#include <stdint.h>
#include <stddef.h>

typedef uint32_t TickType_t;
typedef int32_t BaseType_t;
typedef uint32_t UBaseType_t;
typedef struct host_queue *QueueHandle_t;

#define pdTRUE 1
#define pdFALSE 0
#define pdMS_TO_TICKS(ms) ((TickType_t) (ms))

TickType_t xTaskGetTickCount (void);
void vTaskSuspendAll (void);
BaseType_t xTaskResumeAll (void);
void delay (TickType_t ticks);

QueueHandle_t xQueueCreate (UBaseType_t length, UBaseType_t item_size);
BaseType_t xQueueSendToBack (QueueHandle_t queue, const void *item, TickType_t wait);
BaseType_t xQueueReceive (QueueHandle_t queue, void *item, TickType_t wait);
BaseType_t xQueueReset (QueueHandle_t queue);
UBaseType_t uxQueueMessagesWaiting (QueueHandle_t queue);
