#include "app_motion.h"
#include "bsp.h"
#include "bsp_motion.h"
#include "encoder.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stddef.h>

#define APP_GRIPPER_OPEN_ANGLE     120
#define APP_GRIPPER_CLOSED_ANGLE   40
#define APP_GRIPPER_DEBOUNCE_MS    200u
#define APP_GRIPPER_CLOSE_MS       500u

/* Physical robot geometry (tune to match chassis) */
#define APP_WHEEL_DIAMETER_MM      65.0f
#define APP_WHEELBASE_MM           150.0f
#define APP_PI_F                   3.14159265f
#define APP_DEG_TO_RAD             (APP_PI_F / 180.0f)
#define APP_RAD_TO_DEG             (180.0f / APP_PI_F)
#define APP_MM_PER_TICK            ((APP_PI_F * APP_WHEEL_DIAMETER_MM) / (float)ENCODER_CPR)

/* Motion controller tuning */
#define APP_MOTION_CTRL_PERIOD_MS  20u
#define APP_SCAN_SPEED             280
#define APP_ALIGN_SPEED            240
#define APP_ROTATE_KP              6.0f
#define APP_ROTATE_MIN_SPEED       220
#define APP_ROTATE_MAX_SPEED       450
#define APP_DRIVE_KP               5.0f
#define APP_FORWARD_SLOW_SPEED     260
#define APP_GOTO_SPEED             380
#define APP_REVERSE_SPEED          280
#define APP_REVERSE_TARGET_MM      150.0f
#define APP_ALIGN_SWEEP_DEG        20.0f
#define APP_EPS_YAW_DEG            4.0f
#define APP_EPS_DIST_MM            30.0f

typedef enum {
    ALIGN_SWEEP_LEFT = 0,
    ALIGN_SWEEP_RIGHT,
    ALIGN_TURN_TO_BEST,
    ALIGN_DONE
} align_phase_t;

typedef struct {
    float x_mm;
    float y_mm;
} waypoint_t;

/* Exploration waypoints visited when 360-deg scan finds no target */
static const waypoint_t explore_waypoints[] = {
    { 350.0f,    0.0f },
    { 350.0f,  350.0f },
    {   0.0f,  350.0f },
    {   0.0f,    0.0f }
};
#define NUM_EXPLORE_WAYPOINTS (sizeof(explore_waypoints) / sizeof(explore_waypoints[0]))

static app_gripper_state_t grip_state     = APP_GRIPPER_OPEN;
static uint32_t            grip_t0_ms     = 0u;
static bool                object_present = false;

static app_motion_mode_t   motion_mode    = APP_MOTION_STOP;
static uint32_t            ctrl_last_ms   = 0u;

/* Odometry state */
static float               pose_x_mm      = 0.0f;
static float               pose_y_mm      = 0.0f;
static float               pose_yaw_deg   = 0.0f;
static int32_t             prev_enc_l     = 0;
static int32_t             prev_enc_r     = 0;

/* Motion targets and status */
static float               target_x_mm    = 0.0f;
static float               target_y_mm    = 0.0f;
static float               target_yaw_deg = 0.0f;
static bool                yaw_reached    = false;
static bool                target_reached = false;
static size_t              explore_wp_idx = 0u;

/* Scan accumulation */
static float               scan_prev_yaw  = 0.0f;
static float               scan_accum_deg = 0.0f;

/* Reverse tracking */
static float               reverse_start_x = 0.0f;
static float               reverse_start_y = 0.0f;

/* Alignment tracking */
static align_phase_t       align_phase    = ALIGN_DONE;
static float               align_base_yaw = 0.0f;
static float               align_best_yaw = 0.0f;
static int                 align_min_tof  = 0x7FFF;

static float wrap_angle_deg(float deg)
{
    while (deg > 180.0f) {
        deg -= 360.0f;
    }
    while (deg < -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

static int16_t clamp_speed(int32_t s, int16_t min_abs, int16_t max_abs)
{
    if (s > max_abs) {
        return max_abs;
    }
    if (s < -max_abs) {
        return (int16_t)(-max_abs);
    }
    if (s > 0 && s < min_abs) {
        return min_abs;
    }
    if (s < 0 && s > -min_abs) {
        return (int16_t)(-min_abs);
    }
    return (int16_t)s;
}

static void app_motion_update_odometry(void)
{
    int32_t enc_l = bsp_motion_encoder_get_total(BSP_MOTOR_LEFT);
    int32_t enc_r = bsp_motion_encoder_get_total(BSP_MOTOR_RIGHT);
    int32_t dl = enc_l - prev_enc_l;
    int32_t dr = enc_r - prev_enc_r;
    prev_enc_l = enc_l;
    prev_enc_r = enc_r;

    float dist_l = (float)dl * APP_MM_PER_TICK;
    float dist_r = (float)dr * APP_MM_PER_TICK;
    float d_center = 0.5f * (dist_l + dist_r);

    if (bsp_motion_imu_is_ready()) {
        pose_yaw_deg = wrap_angle_deg(app_motion_get_heading_deg());
    } else {
        float d_theta_deg = ((dist_r - dist_l) / APP_WHEELBASE_MM) * APP_RAD_TO_DEG;
        pose_yaw_deg = wrap_angle_deg(pose_yaw_deg + d_theta_deg);
    }

    float yaw_rad = pose_yaw_deg * APP_DEG_TO_RAD;
    pose_x_mm += d_center * cosf(yaw_rad);
    pose_y_mm += d_center * sinf(yaw_rad);
}

static void drive_with_yaw_hold(int16_t base_speed, float desired_yaw_deg)
{
    float err = wrap_angle_deg(desired_yaw_deg - pose_yaw_deg);
    int32_t corr = (int32_t)(APP_DRIVE_KP * err);
    int16_t left  = (int16_t)(base_speed - corr);
    int16_t right = (int16_t)(base_speed + corr);
    app_motion_drive(left, right);
}

static void rotate_toward_yaw(float desired_yaw_deg)
{
    float err = wrap_angle_deg(desired_yaw_deg - pose_yaw_deg);
    if (fabsf(err) < APP_EPS_YAW_DEG) {
        app_motion_stop(true);
        yaw_reached = true;
        return;
    }
    int16_t turn = clamp_speed((int32_t)(APP_ROTATE_KP * err),
                               APP_ROTATE_MIN_SPEED,
                               APP_ROTATE_MAX_SPEED);
    app_motion_drive((int16_t)(-turn), turn);
}

static void app_motion_process_controller(uint32_t now)
{
    if ((now - ctrl_last_ms) < APP_MOTION_CTRL_PERIOD_MS) {
        return;
    }
    ctrl_last_ms = now;

    switch (motion_mode) {
        case APP_MOTION_STOP:
            break;

        case APP_MOTION_ROTATE_SCAN: {
            float delta = wrap_angle_deg(pose_yaw_deg - scan_prev_yaw);
            scan_accum_deg += fabsf(delta);
            scan_prev_yaw = pose_yaw_deg;
            app_motion_drive(-APP_SCAN_SPEED, APP_SCAN_SPEED);
            break;
        }

        case APP_MOTION_GOTO_NEXT_WP:
        case APP_MOTION_GOTO_XY: {
            float dx = target_x_mm - pose_x_mm;
            float dy = target_y_mm - pose_y_mm;
            float dist = sqrtf(dx * dx + dy * dy);
            if (dist < APP_EPS_DIST_MM) {
                app_motion_stop(true);
                target_reached = true;
                break;
            }
            float desired_yaw = atan2f(dy, dx) * APP_RAD_TO_DEG;
            target_yaw_deg = desired_yaw;
            float yaw_err = wrap_angle_deg(desired_yaw - pose_yaw_deg);
            if (fabsf(yaw_err) > 25.0f) {
                rotate_toward_yaw(desired_yaw);
            } else {
                drive_with_yaw_hold(APP_GOTO_SPEED, desired_yaw);
            }
            break;
        }

        case APP_MOTION_ALIGN_TOF_MIN: {
            float err = 0.0f;
            switch (align_phase) {
                case ALIGN_SWEEP_LEFT: {
                    float left_goal = wrap_angle_deg(align_base_yaw + APP_ALIGN_SWEEP_DEG);
                    err = wrap_angle_deg(left_goal - pose_yaw_deg);
                    if (fabsf(err) < APP_EPS_YAW_DEG) {
                        align_phase = ALIGN_SWEEP_RIGHT;
                    } else {
                        app_motion_drive(-APP_ALIGN_SPEED, APP_ALIGN_SPEED);
                    }
                    break;
                }
                case ALIGN_SWEEP_RIGHT: {
                    float right_goal = wrap_angle_deg(align_base_yaw - APP_ALIGN_SWEEP_DEG);
                    err = wrap_angle_deg(right_goal - pose_yaw_deg);
                    if (fabsf(err) < APP_EPS_YAW_DEG) {
                        target_yaw_deg = align_best_yaw;
                        align_phase = ALIGN_TURN_TO_BEST;
                    } else {
                        app_motion_drive(APP_ALIGN_SPEED, -APP_ALIGN_SPEED);
                    }
                    break;
                }
                case ALIGN_TURN_TO_BEST:
                    rotate_toward_yaw(align_best_yaw);
                    if (yaw_reached) {
                        align_phase = ALIGN_DONE;
                    }
                    break;

                case ALIGN_DONE:
                default:
                    app_motion_stop(true);
                    yaw_reached = true;
                    break;
            }
            break;
        }

        case APP_MOTION_APPROACH_SLOW:
        case APP_MOTION_FORWARD_SLOW:
            drive_with_yaw_hold(APP_FORWARD_SLOW_SPEED, target_yaw_deg);
            break;

        case APP_MOTION_ROTATE_TO_YAW:
            rotate_toward_yaw(target_yaw_deg);
            break;

        case APP_MOTION_REVERSE_15CM: {
            float dx = pose_x_mm - reverse_start_x;
            float dy = pose_y_mm - reverse_start_y;
            float travelled = sqrtf(dx * dx + dy * dy);
            if (travelled >= APP_REVERSE_TARGET_MM) {
                app_motion_stop(true);
                target_reached = true;
            } else {
                drive_with_yaw_hold(-APP_REVERSE_SPEED, target_yaw_deg);
            }
            break;
        }

        default:
            break;
    }
}

static void app_motion_process_gripper(uint32_t now)
{
    switch (grip_state) {
        case APP_GRIPPER_OPEN:
            if (!object_present) {
                grip_t0_ms = now;
            } else if ((now - grip_t0_ms) >= APP_GRIPPER_DEBOUNCE_MS) {
                bsp_motion_servo_set_angle(APP_GRIPPER_CLOSED_ANGLE);
                grip_t0_ms = now;
                grip_state = APP_GRIPPER_CLOSING;
            }
            break;

        case APP_GRIPPER_CLOSING:
            if ((now - grip_t0_ms) >= APP_GRIPPER_CLOSE_MS) {
                grip_state = APP_GRIPPER_HOLDING;
            }
            break;

        case APP_GRIPPER_HOLDING:
        default:
            break; /* stays closed until app_motion_gripper_open() */
    }
}

void app_motion_init(void)
{
    app_motion_stop(false);
    object_present = false;
    app_motion_gripper_open();

    prev_enc_l   = bsp_motion_encoder_get_total(BSP_MOTOR_LEFT);
    prev_enc_r   = bsp_motion_encoder_get_total(BSP_MOTOR_RIGHT);
    pose_x_mm    = 0.0f;
    pose_y_mm    = 0.0f;
    pose_yaw_deg = bsp_motion_imu_is_ready() ? wrap_angle_deg(app_motion_get_heading_deg()) : 0.0f;
    ctrl_last_ms = bsp_get_tick();
    motion_mode  = APP_MOTION_STOP;
}

void app_motion_process(void)
{
    uint32_t now = bsp_get_tick();
    app_motion_update_odometry();
    app_motion_process_controller(now);
    app_motion_process_gripper(now);
}

void app_motion_set_mode(app_motion_mode_t mode)
{
    taskENTER_CRITICAL();
    motion_mode    = mode;
    yaw_reached    = false;
    target_reached = false;

    switch (mode) {
        case APP_MOTION_STOP:
            break;

        case APP_MOTION_ROTATE_SCAN:
            scan_prev_yaw  = pose_yaw_deg;
            scan_accum_deg = 0.0f;
            break;

        case APP_MOTION_GOTO_NEXT_WP:
            target_x_mm    = explore_waypoints[explore_wp_idx].x_mm;
            target_y_mm    = explore_waypoints[explore_wp_idx].y_mm;
            explore_wp_idx = (explore_wp_idx + 1u) % NUM_EXPLORE_WAYPOINTS;
            break;

        case APP_MOTION_ALIGN_TOF_MIN:
            align_phase    = ALIGN_SWEEP_LEFT;
            align_base_yaw = pose_yaw_deg;
            align_best_yaw = pose_yaw_deg;
            align_min_tof  = 0x7FFF;
            break;

        case APP_MOTION_APPROACH_SLOW:
        case APP_MOTION_FORWARD_SLOW:
            target_yaw_deg = pose_yaw_deg;
            break;

        case APP_MOTION_ROTATE_TO_YAW: {
            float dx = target_x_mm - pose_x_mm;
            float dy = target_y_mm - pose_y_mm;
            target_yaw_deg = atan2f(dy, dx) * APP_RAD_TO_DEG;
            break;
        }

        case APP_MOTION_GOTO_XY:
            break;

        case APP_MOTION_REVERSE_15CM:
            reverse_start_x = pose_x_mm;
            reverse_start_y = pose_y_mm;
            target_yaw_deg  = pose_yaw_deg;
            break;

        default:
            break;
    }
    taskEXIT_CRITICAL();

    if (mode == APP_MOTION_STOP) {
        app_motion_stop(true);
    }
}

app_motion_mode_t app_motion_get_mode(void)
{
    taskENTER_CRITICAL();
    app_motion_mode_t m = motion_mode;
    taskEXIT_CRITICAL();
    return m;
}

void app_motion_set_target_xy(float x_mm, float y_mm)
{
    taskENTER_CRITICAL();
    target_x_mm = x_mm;
    target_y_mm = y_mm;
    taskEXIT_CRITICAL();
}

void app_motion_set_target_yaw(float yaw_deg)
{
    taskENTER_CRITICAL();
    target_yaw_deg = wrap_angle_deg(yaw_deg);
    taskEXIT_CRITICAL();
}

void app_motion_feed_tof_mm(int tof_mm)
{
    taskENTER_CRITICAL();
    if (motion_mode == APP_MOTION_ALIGN_TOF_MIN &&
        (align_phase == ALIGN_SWEEP_LEFT || align_phase == ALIGN_SWEEP_RIGHT)) {
        if (tof_mm > 0 && tof_mm < align_min_tof) {
            align_min_tof  = tof_mm;
            align_best_yaw = pose_yaw_deg;
        }
    }
    taskEXIT_CRITICAL();
}

void app_motion_get_pose(float *x_mm, float *y_mm, float *yaw_deg)
{
    taskENTER_CRITICAL();
    if (x_mm != NULL)    { *x_mm    = pose_x_mm;    }
    if (y_mm != NULL)    { *y_mm    = pose_y_mm;    }
    if (yaw_deg != NULL) { *yaw_deg = pose_yaw_deg; }
    taskEXIT_CRITICAL();
}

float app_motion_get_scan_angle_deg(void)
{
    taskENTER_CRITICAL();
    float a = scan_accum_deg;
    taskEXIT_CRITICAL();
    return a;
}

float app_motion_get_yaw_error_deg(void)
{
    taskENTER_CRITICAL();
    float err = wrap_angle_deg(target_yaw_deg - pose_yaw_deg);
    taskEXIT_CRITICAL();
    return err;
}

float app_motion_get_dist_error_mm(void)
{
    taskENTER_CRITICAL();
    float dx = target_x_mm - pose_x_mm;
    float dy = target_y_mm - pose_y_mm;
    taskEXIT_CRITICAL();
    return sqrtf(dx * dx + dy * dy);
}

bool app_motion_is_yaw_reached(void)
{
    taskENTER_CRITICAL();
    bool r = yaw_reached;
    taskEXIT_CRITICAL();
    return r;
}

bool app_motion_is_target_reached(void)
{
    taskENTER_CRITICAL();
    bool r = target_reached;
    taskEXIT_CRITICAL();
    return r;
}

void app_motion_disable_driver(void)
{
    app_motion_stop(false);
    bsp_motion_motor_sleep(true);
}

void app_motion_drive(int16_t left_speed, int16_t right_speed)
{
    bsp_motion_motor_set_speed(BSP_MOTOR_LEFT, left_speed);
    bsp_motion_motor_set_speed(BSP_MOTOR_RIGHT, right_speed);
}

void app_motion_stop(bool brake)
{
    if (brake) {
        bsp_motion_motor_brake(BSP_MOTOR_LEFT);
        bsp_motion_motor_brake(BSP_MOTOR_RIGHT);
    } else {
        bsp_motion_motor_coast(BSP_MOTOR_LEFT);
        bsp_motion_motor_coast(BSP_MOTOR_RIGHT);
    }
}

void app_motion_motor_set(bool right, int16_t speed)
{
    bsp_motion_motor_set_speed(right ? BSP_MOTOR_RIGHT : BSP_MOTOR_LEFT, speed);
}

void app_motion_motor_brake(bool right)
{
    bsp_motion_motor_brake(right ? BSP_MOTOR_RIGHT : BSP_MOTOR_LEFT);
}

void app_motion_motor_coast(bool right)
{
    bsp_motion_motor_coast(right ? BSP_MOTOR_RIGHT : BSP_MOTOR_LEFT);
}

int32_t app_motion_get_encoder_total(bool right)
{
    return bsp_motion_encoder_get_total(right ? BSP_MOTOR_RIGHT : BSP_MOTOR_LEFT);
}

void app_motion_servo_set_angle(int16_t angle)
{
    bsp_motion_servo_set_angle(angle);
}

void app_motion_gripper_open(void)
{
    bsp_motion_servo_set_angle(APP_GRIPPER_OPEN_ANGLE);
    grip_state = APP_GRIPPER_OPEN;
    grip_t0_ms = bsp_get_tick();
}

void app_motion_gripper_close(void)
{
    bsp_motion_servo_set_angle(APP_GRIPPER_CLOSED_ANGLE);
    grip_state = APP_GRIPPER_HOLDING;
    grip_t0_ms = bsp_get_tick();
}

void app_motion_gripper_set_object_present(bool present)
{
    object_present = present;
}

bool app_motion_gripper_has_object(void)
{
    return (grip_state == APP_GRIPPER_HOLDING);
}

app_gripper_state_t app_motion_gripper_get_state(void)
{
    return grip_state;
}

bool app_motion_is_imu_ready(void)
{
    return bsp_motion_imu_is_ready();
}

void app_motion_calibrate_imu(void)
{
    bsp_motion_imu_calibrate();
}

float app_motion_get_heading_deg(void)
{
    float yaw = 0.0f;
    bsp_motion_imu_get_angles_deg(NULL, NULL, &yaw);
    return yaw;
}

void app_motion_get_imu_angles_deg(float *roll, float *pitch, float *yaw)
{
    bsp_motion_imu_get_angles_deg(roll, pitch, yaw);
}

void app_motion_get_imu_raw(int16_t accel[3], int16_t gyro[3])
{
    bsp_motion_imu_get_raw(accel, gyro);
}
