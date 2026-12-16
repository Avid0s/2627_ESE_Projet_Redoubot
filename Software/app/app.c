#include "app.h"
#include "app_io.h"
#include "app_motion.h"
#include "app_power.h"
#include "app_sensors.h"
#include "bsp.h"
#include "bsp_io.h"
#include "bsp_motion.h"
#include "bsp_power.h"
#include "bsp_sensors.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

/* FreeRTOS task configuration */
#define APP_TASK_STACK_IO           256u
#define APP_TASK_STACK_MOTION       512u
#define APP_TASK_STACK_SENSORS      384u
#define APP_TASK_STACK_POWER        256u
#define APP_TASK_STACK_MAIN         1024u

#define APP_TASK_PRIO_POWER         (tskIDLE_PRIORITY + 1u)
#define APP_TASK_PRIO_IO            (tskIDLE_PRIORITY + 2u)
#define APP_TASK_PRIO_SENSORS       (tskIDLE_PRIORITY + 3u)
#define APP_TASK_PRIO_MAIN          (tskIDLE_PRIORITY + 3u)
#define APP_TASK_PRIO_MOTION        (tskIDLE_PRIORITY + 4u)

#define APP_IO_PERIOD_MS            10u
#define APP_MOTION_PERIOD_MS        10u
#define APP_SENSORS_PERIOD_MS       20u
#define APP_POWER_PERIOD_MS         100u
#define APP_MAIN_PERIOD_MS          20u

/* FSM thresholds and timings */
#define APP_D_DETECT_MM             400
#define APP_D_GRAB_MM               65
#define APP_EPS_YAW_DEG             4.0f
#define APP_EPS_DIST_MM             30.0f
#define APP_SOC_MIN_PCT             10u
#define APP_TIMER_GRAB_CLOSE_MS     300u
#define APP_TIMER_DROP_OPEN_MS      200u
#define APP_SCAN_FULL_ANGLE_DEG     360.0f
#define APP_LOG_QUEUE_SIZE          16u

/* Audio track IDs */
typedef enum {
    SND_START = 1,
    SND_VALID = 2,
    SND_FAIL  = 3,
    SND_DROP  = 4,
    SND_ALARM = 5
} app_sound_id_t;

typedef struct {
    float x_mm;
    float y_mm;
} zone_coords_t;

static const zone_coords_t zone_table[] = {
    [APP_COLOR_UNKNOWN] = {    0.0f,    0.0f },
    [APP_COLOR_RED]     = {  500.0f,  500.0f },
    [APP_COLOR_GREEN]   = { -500.0f,  500.0f },
    [APP_COLOR_BLUE]    = {  500.0f, -500.0f },
    [APP_COLOR_YELLOW]  = { -500.0f, -500.0f }
};

static app_state_t    current_state    = APP_STATE_INIT;
static app_substate_t current_substate = APP_SUB_CONFIG_PERIPHERIQUES;
static uint32_t       state_timer_ms   = 0u;
static bool           bsp_init_ok      = false;

/* Non-blocking log queue */
static const char    *log_queue[APP_LOG_QUEUE_SIZE];
static uint8_t        log_head = 0u;
static uint8_t        log_tail = 0u;

static void queue_log(const char *msg)
{
    taskENTER_CRITICAL();
    uint8_t next = (uint8_t)((log_head + 1u) % APP_LOG_QUEUE_SIZE);
    if (next != log_tail) {
        log_queue[log_head] = msg;
        log_head = next;
    }
    taskEXIT_CRITICAL();
}

static void flush_log_one(void)
{
    const char *msg = NULL;

    taskENTER_CRITICAL();
    if (log_tail != log_head) {
        msg = log_queue[log_tail];
        log_tail = (uint8_t)((log_tail + 1u) % APP_LOG_QUEUE_SIZE);
    }
    taskEXIT_CRITICAL();

    if (msg != NULL && bsp_log_lock(20u)) {
        printf("[FSM][%lu] %s\r\n", (unsigned long)bsp_get_tick(), msg);
        bsp_log_unlock();
    }
}

static void queue_audio(app_sound_id_t snd)
{
    app_io_audio_play_track((uint16_t)snd);
}

static void set_neopixel_white(void)
{
    app_io_set_led_color(255u, 255u, 255u);
    app_io_set_led_mode(APP_IO_LED_MODE_SOLID);
}

static void set_neopixel_off(void)
{
    app_io_set_led_mode(APP_IO_LED_MODE_OFF);
}

static void set_neopixel_blink_red(void)
{
    app_io_set_led_color(255u, 0u, 0u);
    app_io_set_led_period(250u);
    app_io_set_led_mode(APP_IO_LED_MODE_BLINK);
}

static void set_target_zone_coords(app_color_t color)
{
    size_t idx = (size_t)color;
    if (idx >= (sizeof(zone_table) / sizeof(zone_table[0]))) {
        idx = APP_COLOR_UNKNOWN;
    }
    app_motion_set_target_xy(zone_table[idx].x_mm, zone_table[idx].y_mm);
}

static bool is_battery_critical(void)
{
    if (app_power_is_usb_connected()) {
        return false;
    }
    bsp_battery_data_t batt = {0};
    app_power_get_battery(&batt);
    if (!batt.is_present) {
        return false;
    }
    return (batt.soc_percent < APP_SOC_MIN_PCT);
}

static bool is_battery_ok(void)
{
    /* Init requires > 15% SoC (app_power_is_low_battery); runtime aborts below 10% (hysteresis) */
    return !is_battery_critical() && !app_power_is_low_battery();
}

static void enter_state(app_state_t next)
{
    taskENTER_CRITICAL();
    current_state = next;

    switch (next) {
        case APP_STATE_INIT:
            current_substate = APP_SUB_CONFIG_PERIPHERIQUES;
            break;

        case APP_STATE_RECHERCHE:
            current_substate = APP_SUB_ROTATION_BALAYAGE;
            break;

        case APP_STATE_APPROCHE:
            current_substate = APP_SUB_ALIGNEMENT_CIBLE;
            break;

        case APP_STATE_SAISIE_ET_LECTURE:
            current_substate = APP_SUB_ATTENTE_FERMETURE;
            state_timer_ms = bsp_get_tick();
            break;

        case APP_STATE_NAVIGATION_ZONE:
            current_substate = APP_SUB_ROTATION_CAP;
            break;

        case APP_STATE_DEPOT:
            current_substate = APP_SUB_ATTENTE_OUVERTURE;
            state_timer_ms = bsp_get_tick();
            break;

        case APP_STATE_ERREUR_CRITIQUE:
            current_substate = APP_SUB_ARRET_URGENCE;
            break;

        default:
            break;
    }
    taskEXIT_CRITICAL();

    switch (next) {
        case APP_STATE_RECHERCHE:
            app_motion_set_mode(APP_MOTION_ROTATE_SCAN);
            break;

        case APP_STATE_APPROCHE:
            app_motion_set_mode(APP_MOTION_ALIGN_TOF_MIN);
            break;

        case APP_STATE_NAVIGATION_ZONE:
            app_motion_set_mode(APP_MOTION_ROTATE_TO_YAW);
            break;

        case APP_STATE_ERREUR_CRITIQUE:
            app_motion_disable_driver();
            set_neopixel_blink_red();
            queue_audio(SND_ALARM);
            break;

        default:
            break;
    }
}

static void step_init(void)
{
    switch (current_substate) {
        case APP_SUB_CONFIG_PERIPHERIQUES:
            /* bsp_motion_init() already calibrated the IMU before scheduler start */
            current_substate = APP_SUB_CALIBRATION_IMU;
            break;

        case APP_SUB_CALIBRATION_IMU:
            current_substate = APP_SUB_VERIFICATION_BATTERIE;
            app_power_process();
            break;

        case APP_SUB_VERIFICATION_BATTERIE: {
            bool battery_ok = is_battery_ok();
            bool sensors_ok = bsp_init_ok && app_sensors_are_ready() && app_motion_is_imu_ready();

            if (battery_ok && sensors_ok) {
                app_motion_gripper_open();
                queue_audio(SND_START);
                queue_log("INIT->RECHERCHE");
                enter_state(APP_STATE_RECHERCHE);
            } else {
                queue_log("ERR_INIT");
                enter_state(APP_STATE_ERREUR_CRITIQUE);
            }
            break;
        }

        default:
            break;
    }
}

static void step_recherche(int tof_mm)
{
    if (tof_mm > 0 && tof_mm < APP_D_DETECT_MM) {
        queue_log("CIBLE_DETECTEE");
        enter_state(APP_STATE_APPROCHE);
        return;
    }

    switch (current_substate) {
        case APP_SUB_ROTATION_BALAYAGE:
            if (app_motion_get_scan_angle_deg() >= APP_SCAN_FULL_ANGLE_DEG) {
                current_substate = APP_SUB_DEPLACEMENT_EXPLORATION;
                app_motion_set_mode(APP_MOTION_GOTO_NEXT_WP);
            }
            break;

        case APP_SUB_DEPLACEMENT_EXPLORATION:
            if (app_motion_is_target_reached()) {
                current_substate = APP_SUB_ROTATION_BALAYAGE;
                app_motion_set_mode(APP_MOTION_ROTATE_SCAN);
            }
            break;

        default:
            break;
    }
}

static void step_approche(int tof_mm)
{
    app_motion_feed_tof_mm(tof_mm);

    if (tof_mm <= 0 || tof_mm > APP_D_DETECT_MM) {
        queue_log("CIBLE_PERDUE");
        enter_state(APP_STATE_RECHERCHE);
        return;
    }
    if (tof_mm <= APP_D_GRAB_MM) {
        app_motion_set_mode(APP_MOTION_STOP);
        app_motion_gripper_close();
        set_neopixel_white();
        enter_state(APP_STATE_SAISIE_ET_LECTURE);
        return;
    }

    if (current_substate == APP_SUB_ALIGNEMENT_CIBLE) {
        if (app_motion_is_yaw_reached() &&
            fabsf(app_motion_get_yaw_error_deg()) < APP_EPS_YAW_DEG) {
            current_substate = APP_SUB_AVANCE_LENTE;
            app_motion_set_mode(APP_MOTION_FORWARD_SLOW);
        }
    }
}

static void step_saisie_et_lecture(uint32_t now)
{
    if (current_substate == APP_SUB_ATTENTE_FERMETURE) {
        if ((now - state_timer_ms) >= APP_TIMER_GRAB_CLOSE_MS) {
            current_substate = APP_SUB_LECTURE_COULEUR;

            app_apds_data_t apds = {0};
            app_sensors_read_apds_now(&apds);
            set_neopixel_off();

            app_color_t color = app_sensors_classify_color(&apds);
            int tof_mm = app_sensors_read_distance_now_mm();

            if (color == APP_COLOR_UNKNOWN || tof_mm <= 0 || tof_mm > APP_D_GRAB_MM) {
                app_motion_gripper_open();
                queue_audio(SND_FAIL);
                queue_log("ECHEC_PRISE");
                enter_state(APP_STATE_RECHERCHE);
            } else {
                set_target_zone_coords(color);
                queue_audio(SND_VALID);
                queue_log("COULEUR_OK");
                enter_state(APP_STATE_NAVIGATION_ZONE);
            }
        }
    }
}

static void step_navigation_zone(void)
{
    if (app_motion_is_target_reached() &&
        app_motion_get_dist_error_mm() < APP_EPS_DIST_MM) {
        app_motion_set_mode(APP_MOTION_STOP);
        app_motion_gripper_open();
        enter_state(APP_STATE_DEPOT);
        return;
    }

    if (current_substate == APP_SUB_ROTATION_CAP) {
        if (app_motion_is_yaw_reached() &&
            fabsf(app_motion_get_yaw_error_deg()) < APP_EPS_YAW_DEG) {
            current_substate = APP_SUB_DEPLACEMENT_LIGNE_DROITE;
            app_motion_set_mode(APP_MOTION_GOTO_XY);
        }
    }
}

static void step_depot(uint32_t now)
{
    switch (current_substate) {
        case APP_SUB_ATTENTE_OUVERTURE:
            if ((now - state_timer_ms) >= APP_TIMER_DROP_OPEN_MS) {
                current_substate = APP_SUB_RECUL_DEGAGEMENT;
                app_motion_set_mode(APP_MOTION_REVERSE_15CM);
            }
            break;

        case APP_SUB_RECUL_DEGAGEMENT:
            if (app_motion_is_target_reached()) {
                queue_audio(SND_DROP);
                queue_log("DEPOT_OK");
                enter_state(APP_STATE_RECHERCHE);
            }
            break;

        default:
            break;
    }
}

static void app_io_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        bsp_io_process();
        app_io_process();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_IO_PERIOD_MS));
    }
}

static void app_motion_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        bsp_motion_process();
        app_motion_process();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_MOTION_PERIOD_MS));
    }
}

static void app_sensors_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        bsp_sensors_process();
        app_sensors_process();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_SENSORS_PERIOD_MS));
    }
}

static void app_power_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        bsp_power_process();
        app_power_process();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_POWER_PERIOD_MS));
    }
}

static void app_main_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        flush_log_one();

        app_state_t st = app_get_state();
        if (st != APP_STATE_ERREUR_CRITIQUE && is_battery_critical()) {
            app_motion_set_mode(APP_MOTION_STOP);
            queue_log("BATTERIE_FAIBLE");
            enter_state(APP_STATE_ERREUR_CRITIQUE);
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_MAIN_PERIOD_MS));
            continue;
        }

        uint32_t now = bsp_get_tick();
        int tof_mm   = app_sensors_get_distance_mm();

        switch (st) {
            case APP_STATE_INIT:
                step_init();
                break;

            case APP_STATE_RECHERCHE:
                step_recherche(tof_mm);
                break;

            case APP_STATE_APPROCHE:
                step_approche(tof_mm);
                break;

            case APP_STATE_SAISIE_ET_LECTURE:
                step_saisie_et_lecture(now);
                break;

            case APP_STATE_NAVIGATION_ZONE:
                step_navigation_zone();
                break;

            case APP_STATE_DEPOT:
                step_depot(now);
                break;

            case APP_STATE_ERREUR_CRITIQUE:
            default:
                break;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_MAIN_PERIOD_MS));
    }
}

void app_init(void)
{
    bsp_init_ok = bsp_init();

    app_io_init();
    app_motion_init();
    app_sensors_init();
    app_power_init();

    enter_state(APP_STATE_INIT);

    configASSERT(xTaskCreate(app_io_task,      "IO",      APP_TASK_STACK_IO,      NULL, APP_TASK_PRIO_IO,      NULL) == pdPASS);
    configASSERT(xTaskCreate(app_motion_task,  "Motion",  APP_TASK_STACK_MOTION,  NULL, APP_TASK_PRIO_MOTION,  NULL) == pdPASS);
    configASSERT(xTaskCreate(app_sensors_task, "Sensors", APP_TASK_STACK_SENSORS, NULL, APP_TASK_PRIO_SENSORS, NULL) == pdPASS);
    configASSERT(xTaskCreate(app_power_task,   "Power",   APP_TASK_STACK_POWER,   NULL, APP_TASK_PRIO_POWER,   NULL) == pdPASS);
    configASSERT(xTaskCreate(app_main_task,    "Main",    APP_TASK_STACK_MAIN,    NULL, APP_TASK_PRIO_MAIN,    NULL) == pdPASS);
}

void app_start(void)
{
    vTaskStartScheduler();
}

void app_set_state(app_state_t state)
{
    if (app_get_state() != state) {
        enter_state(state);
    }
}

app_state_t app_get_state(void)
{
    taskENTER_CRITICAL();
    app_state_t st = current_state;
    taskEXIT_CRITICAL();
    return st;
}

app_substate_t app_get_substate(void)
{
    taskENTER_CRITICAL();
    app_substate_t sub = current_substate;
    taskEXIT_CRITICAL();
    return sub;
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}
