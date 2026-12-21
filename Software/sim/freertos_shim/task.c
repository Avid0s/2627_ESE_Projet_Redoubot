#include "task.h"

#include <pthread.h>
#include <stdbool.h>
#include <string.h>

#define SIM_MAX_TASKS 16

typedef struct {
    bool            used;
    bool            started;
    bool            finished;
    char            name[24];
    TaskFunction_t  fn;
    void           *arg;
    UBaseType_t     priority;
    TickType_t      wake_tick;
    pthread_t       thread;
    pthread_cond_t  cv;
    bool            my_turn;
    bool            waiting;
} sim_task_t;

static pthread_mutex_t sched_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  sched_cv  = PTHREAD_COND_INITIALIZER;

static sim_task_t tasks[SIM_MAX_TASKS];
static int        task_count   = 0;
static int        active_task  = -1;
static bool       stop_flag    = false;
static uint32_t   current_tick = 0u;
static uint32_t   critical_cnt = 0u;
static void     (*tick_hook)(uint32_t now_ms, uint32_t dt_ms) = NULL;

static void *sim_task_trampoline(void *param)
{
    int idx = *(int *)param;
    free(param);

    pthread_mutex_lock(&sched_mtx);
    while (!tasks[idx].my_turn && !stop_flag) {
        tasks[idx].waiting = true;
        pthread_cond_wait(&tasks[idx].cv, &sched_mtx);
        tasks[idx].waiting = false;
    }
    if (stop_flag) {
        tasks[idx].finished = true;
        pthread_cond_signal(&sched_cv);
        pthread_mutex_unlock(&sched_mtx);
        return NULL;
    }
    pthread_mutex_unlock(&sched_mtx);

    tasks[idx].fn(tasks[idx].arg);

    pthread_mutex_lock(&sched_mtx);
    tasks[idx].finished = true;
    tasks[idx].my_turn  = false;
    active_task         = -1;
    pthread_cond_signal(&sched_cv);
    pthread_mutex_unlock(&sched_mtx);
    return NULL;
}

void sim_rtos_enter_critical(void)
{
    critical_cnt++;
}

void sim_rtos_exit_critical(void)
{
    if (critical_cnt > 0u) {
        critical_cnt--;
    }
}

void sim_rtos_reset(void)
{
    sim_rtos_stop_all();
    memset(tasks, 0, sizeof(tasks));
    task_count   = 0;
    active_task  = -1;
    stop_flag    = false;
    current_tick = 0u;
    critical_cnt = 0u;
    tick_hook    = NULL;
}

void sim_rtos_set_tick_hook(void (*hook)(uint32_t now_ms, uint32_t dt_ms))
{
    tick_hook = hook;
}

uint32_t sim_rtos_get_tick_ms(void)
{
    return current_tick;
}

int sim_rtos_get_task_count(void)
{
    return task_count;
}

TickType_t xTaskGetTickCount(void)
{
    return current_tick;
}

void vTaskDelayUntil(TickType_t *pxPreviousWakeTime, TickType_t xTimeIncrement)
{
    TickType_t next_wake = *pxPreviousWakeTime + xTimeIncrement;
    *pxPreviousWakeTime  = next_wake;

    if (active_task < 0) {
        /* Called outside a task context (e.g., direct test code): advance tick */
        if (next_wake > current_tick) {
            uint32_t dt = next_wake - current_tick;
            current_tick = next_wake;
            if (tick_hook != NULL) {
                tick_hook(current_tick, dt);
            }
        }
        return;
    }

    int idx = active_task;
    pthread_mutex_lock(&sched_mtx);
    tasks[idx].wake_tick = next_wake;
    tasks[idx].my_turn   = false;
    active_task          = -1;
    pthread_cond_signal(&sched_cv);

    while (!tasks[idx].my_turn && !stop_flag) {
        tasks[idx].waiting = true;
        pthread_cond_wait(&tasks[idx].cv, &sched_mtx);
        tasks[idx].waiting = false;
    }
    bool should_exit = stop_flag;
    pthread_mutex_unlock(&sched_mtx);

    if (should_exit) {
        pthread_mutex_lock(&sched_mtx);
        tasks[idx].finished = true;
        pthread_cond_signal(&sched_cv);
        pthread_mutex_unlock(&sched_mtx);
        pthread_exit(NULL);
    }
}

BaseType_t xTaskCreate(TaskFunction_t pxTaskCode,
                       const char * const pcName,
                       const uint32_t usStackDepth,
                       void * const pvParameters,
                       UBaseType_t uxPriority,
                       TaskHandle_t * const pxCreatedTask)
{
    (void)usStackDepth;
    if (task_count >= SIM_MAX_TASKS) {
        return pdFAIL;
    }

    int idx = task_count++;
    memset(&tasks[idx], 0, sizeof(tasks[idx]));
    tasks[idx].used      = true;
    tasks[idx].fn        = pxTaskCode;
    tasks[idx].arg       = pvParameters;
    tasks[idx].priority  = uxPriority;
    tasks[idx].wake_tick = current_tick;
    pthread_cond_init(&tasks[idx].cv, NULL);
    if (pcName != NULL) {
        strncpy(tasks[idx].name, pcName, sizeof(tasks[idx].name) - 1u);
    }

    int *arg_idx = malloc(sizeof(int));
    if (arg_idx == NULL) {
        return pdFAIL;
    }
    *arg_idx = idx;

    if (pthread_create(&tasks[idx].thread, NULL, sim_task_trampoline, arg_idx) != 0) {
        free(arg_idx);
        return pdFAIL;
    }
    tasks[idx].started = true;

    if (pxCreatedTask != NULL) {
        *pxCreatedTask = (TaskHandle_t)(intptr_t)(idx + 1);
    }
    return pdPASS;
}

static int pick_next_ready_task(uint32_t max_tick)
{
    int best = -1;
    for (int i = 0; i < task_count; i++) {
        if (!tasks[i].used || tasks[i].finished) {
            continue;
        }
        if ((int32_t)(tasks[i].wake_tick - max_tick) <= 0) {
            if (best < 0) {
                best = i;
            } else if ((int32_t)(tasks[i].wake_tick - tasks[best].wake_tick) < 0) {
                best = i;
            } else if (tasks[i].wake_tick == tasks[best].wake_tick &&
                       tasks[i].priority > tasks[best].priority) {
                best = i;
            }
        }
    }
    return best;
}

void sim_rtos_step_to(uint32_t target_ms)
{
    for (;;) {
        int next = pick_next_ready_task(target_ms);
        if (next < 0) {
            if (target_ms > current_tick) {
                uint32_t dt = target_ms - current_tick;
                current_tick = target_ms;
                if (tick_hook != NULL) {
                    tick_hook(current_tick, dt);
                }
            }
            break;
        }

        if ((int32_t)(tasks[next].wake_tick - current_tick) > 0) {
            uint32_t dt = tasks[next].wake_tick - current_tick;
            current_tick = tasks[next].wake_tick;
            if (tick_hook != NULL) {
                tick_hook(current_tick, dt);
            }
        }

        pthread_mutex_lock(&sched_mtx);
        active_task        = next;
        tasks[next].my_turn = true;
        pthread_cond_signal(&tasks[next].cv);

        while (tasks[next].my_turn && !tasks[next].finished) {
            pthread_cond_wait(&sched_cv, &sched_mtx);
        }
        pthread_mutex_unlock(&sched_mtx);
    }
}

void sim_rtos_advance_ms(uint32_t delta_ms)
{
    sim_rtos_step_to(current_tick + delta_ms);
}

void vTaskStartScheduler(void)
{
    /* Host simulator drives ticks explicitly via sim_rtos_step_to(). */
}

void sim_rtos_stop_all(void)
{
    pthread_mutex_lock(&sched_mtx);
    stop_flag = true;
    for (int i = 0; i < task_count; i++) {
        if (tasks[i].used && tasks[i].started && !tasks[i].finished) {
            pthread_cond_signal(&tasks[i].cv);
        }
    }
    pthread_mutex_unlock(&sched_mtx);

    for (int i = 0; i < task_count; i++) {
        if (tasks[i].used && tasks[i].started) {
            pthread_join(tasks[i].thread, NULL);
            pthread_cond_destroy(&tasks[i].cv);
            tasks[i].started  = false;
            tasks[i].finished = true;
        }
    }
}
