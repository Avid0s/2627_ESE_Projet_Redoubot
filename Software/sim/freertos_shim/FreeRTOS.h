#ifndef FREERTOS_H
#define FREERTOS_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

typedef uint32_t TickType_t;
typedef int32_t  BaseType_t;
typedef uint32_t UBaseType_t;
typedef uint32_t StackType_t;

typedef void *TaskHandle_t;
typedef void (*TaskFunction_t)(void *);

#define pdFALSE ((BaseType_t)0)
#define pdTRUE  ((BaseType_t)1)
#define pdPASS  (pdTRUE)
#define pdFAIL  (pdFALSE)

#define configTICK_RATE_HZ 1000u
#define pdMS_TO_TICKS(xTimeInMs) ((TickType_t)(xTimeInMs))

#define configASSERT(x) do { \
    if (!(x)) { \
        fprintf(stderr, "[ASSERT] %s:%d: %s\n", __FILE__, __LINE__, #x); \
        abort(); \
    } \
} while (0)

#endif /* FREERTOS_H */
