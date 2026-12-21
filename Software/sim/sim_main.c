#include "app.h"
#include "app_io.h"
#include "app_motion.h"
#include "app_power.h"
#include "app_sensors.h"
#include "app_test.h"
#include "bsp_sim.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int g_pass = 0;
static int g_fail = 0;

static void check(bool cond, const char *name)
{
    if (cond) {
        printf("  [PASS] %s\n", name);
        g_pass++;
    } else {
        printf("  [FAIL] %s\n", name);
        g_fail++;
    }
}

static const char *state_name(app_state_t st)
{
    switch (st) {
        case APP_STATE_INIT:             return "INIT";
        case APP_STATE_RECHERCHE:        return "RECHERCHE";
        case APP_STATE_APPROCHE:         return "APPROCHE";
        case APP_STATE_SAISIE_ET_LECTURE:return "SAISIE_ET_LECTURE";
        case APP_STATE_NAVIGATION_ZONE:  return "NAVIGATION_ZONE";
        case APP_STATE_DEPOT:            return "DEPOT";
        case APP_STATE_ERREUR_CRITIQUE:  return "ERREUR_CRITIQUE";
        default:                         return "UNKNOWN";
    }
}

static int run_tests(void)
{
    printf("=== Redoubot app/ Simulator Test Suite ===\n");
    g_pass = 0;
    g_fail = 0;

    /* 1. Boot & init error path */
    sim_rtos_reset();
    sim_bsp_reset();
    sim_bsp_set_verbose(false);
    sim_bsp_set_init_ok(false);
    app_init();
    check(app_get_state() == APP_STATE_ERREUR_CRITIQUE, "bsp_init failure sets APP_STATE_ERREUR_CRITIQUE");
    sim_rtos_stop_all();

    /* 2. Normal boot + low battery + USB recovery */
    sim_rtos_reset();
    sim_bsp_reset();
    sim_bsp_set_verbose(false);
    sim_bsp_set_init_ok(true);
    app_init();
    check(app_get_state() == APP_STATE_INIT, "bsp_init success sets APP_STATE_INIT");
    check(sim_rtos_get_task_count() == 5, "all 5 FreeRTOS tasks created");

    sim_rtos_step_to(100u);
    check(app_test_is_running(), "app_test sequence starts automatically");

    sim_bsp_set_soc(10u);
    sim_rtos_advance_ms(400u);
    check(app_power_is_low_battery(), "low battery detected at 10% SoC");
    check(app_get_state() == APP_STATE_ERREUR_CRITIQUE, "state transitions to APP_STATE_ERREUR_CRITIQUE");

    sim_bsp_set_usb(true);
    sim_rtos_advance_ms(400u);
    check(app_power_is_usb_connected(), "USB connection detected");
    check(app_get_state() == APP_STATE_INIT, "USB recovery returns state to APP_STATE_INIT");

    /* 3. DFPlayer boot sequence + pending track */
    sim_rtos_advance_ms(1200u);
    check(app_io_audio_is_ready(), "DFPlayer reaches AUDIO_READY after boot/reset waits");
    check(sim_bsp_get_state()->audio_play_count >= 1u, "pending startup audio track played");

    /* 4. Wait for app_test sequence to finish, then test motion + encoders + IMU */
    sim_rtos_advance_ms(9000u);
    check(!app_test_is_running(), "app_test sequence completes");

    int32_t enc_l0 = app_motion_get_encoder_total(false);
    int32_t enc_r0 = app_motion_get_encoder_total(true);
    float x0 = sim_bsp_get_state()->x_mm;
    float y0 = sim_bsp_get_state()->y_mm;
    app_motion_drive(500, 500);
    sim_rtos_advance_ms(1000u);
    app_motion_stop(true);
    int32_t enc_l1 = app_motion_get_encoder_total(false);
    int32_t enc_r1 = app_motion_get_encoder_total(true);
    float dist_moved = hypotf(sim_bsp_get_state()->x_mm - x0, sim_bsp_get_state()->y_mm - y0);
    check((enc_l1 - enc_l0) > 1500 && (enc_r1 - enc_r0) > 1500, "encoders accumulate forward ticks");
    check(dist_moved > 150.0f && dist_moved < 250.0f, "differential drive moves ~200mm in 1s at speed 500");

    /* 5. Gripper debounce -> close -> hold -> open */
    app_motion_gripper_open();
    check(app_motion_gripper_get_state() == APP_GRIPPER_OPEN, "gripper starts OPEN");
    app_motion_gripper_set_object_present(true);
    sim_rtos_advance_ms(100u);
    check(app_motion_gripper_get_state() == APP_GRIPPER_OPEN, "gripper debounces object before 200ms");
    sim_rtos_advance_ms(150u);
    check(app_motion_gripper_get_state() == APP_GRIPPER_CLOSING, "gripper enters CLOSING after 200ms");
    check(sim_bsp_get_state()->servo_angle == 40, "gripper servo moves to closed angle (40 deg)");
    sim_rtos_advance_ms(550u);
    check(app_motion_gripper_get_state() == APP_GRIPPER_HOLDING, "gripper enters HOLDING after 500ms");
    check(app_motion_gripper_has_object(), "app_motion_gripper_has_object() reports true");
    app_motion_gripper_open();
    check(app_motion_gripper_get_state() == APP_GRIPPER_OPEN, "gripper re-opens cleanly");
    check(sim_bsp_get_state()->servo_angle == 120, "gripper servo moves to open angle (120 deg)");

    /* 6. APDS proximity + ToF raycast & scan */
    bsp_apds_data_t apds = { .proximity = 220u, .clear = 800u, .red = 500u, .green = 100u, .blue = 90u, .valid = true };
    sim_bsp_set_apds(&apds);
    sim_rtos_advance_ms(200u);
    check(app_sensors_is_object_close(200u), "APDS detects close object above threshold");

    sim_bsp_clear_obstacles();
    sim_bsp_add_obstacle(sim_bsp_get_state()->x_mm + 250.0f * cosf(sim_bsp_get_state()->heading_deg * (float)M_PI / 180.0f),
                         sim_bsp_get_state()->y_mm + 250.0f * sinf(sim_bsp_get_state()->heading_deg * (float)M_PI / 180.0f),
                         35.0f);
    int tof = app_sensors_read_distance_now_mm();
    check(tof >= 200 && tof <= 230, "ToF raycast measures obstacle front distance");

    app_scan_object_t nearest;
    bool found = app_sensors_find_nearest(&nearest);
    check(found && nearest.dist_mm >= 190.0f && nearest.dist_mm <= 260.0f, "app_sensors_find_nearest() locates obstacle");

    /* 7. LED rainbow mode */
    uint32_t shows_before = sim_bsp_get_state()->neo_show_count;
    app_set_state(APP_STATE_RECHERCHE);
    sim_rtos_advance_ms(200u);
    check(sim_bsp_get_state()->neo_show_count > shows_before, "APP_STATE_RECHERCHE updates NeoPixel rainbow");

    sim_rtos_stop_all();
    printf("\nResults: %d passed, %d failed\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}

static void print_repl_help(void)
{
    printf("Commands:\n"
           "  help                   Show this help\n"
           "  status                 Print pose, sensors, battery, LEDs\n"
           "  step [ms]              Advance simulation (default 100 ms)\n"
           "  drive <left> <right>   Drive motors (-1000..1000)\n"
           "  stop [brake|coast]     Stop motors\n"
           "  servo <angle>          Set servo angle (0..180)\n"
           "  grip <open|obj|clear>  Control gripper object simulation\n"
           "  state <init|recherche|approche|saisie|nav|depot|err> Set app state\n"
           "  usb <0|1>              Plug/unplug USB charger\n"
           "  soc <0..100>           Set battery SoC percent\n"
           "  obs <x> <y> <r>        Add circular obstacle (mm)\n"
           "  clearobs               Remove all obstacles\n"
           "  scan                   Run 360 deg ToF scan\n"
           "  leds                   Show NeoPixel ring\n"
           "  quit                   Exit simulator\n");
}

static void run_interactive(void)
{
    char line[256];
    printf("=== Redoubot Interactive Simulator ===\n");
    printf("Type 'help' for commands.\n");

    sim_rtos_reset();
    sim_bsp_reset();
    sim_bsp_set_verbose(true);
    app_init();
    app_start();
    sim_rtos_step_to(50u);

    for (;;) {
        printf("\nsim[%ums|%s]> ", bsp_get_tick(), state_name(app_get_state()));
        fflush(stdout);
        if (!fgets(line, sizeof(line), stdin)) {
            break;
        }
        char cmd[32] = {0};
        if (sscanf(line, "%31s", cmd) != 1) {
            continue;
        }

        if (strcmp(cmd, "quit") == 0 || strcmp(cmd, "exit") == 0) {
            break;
        } else if (strcmp(cmd, "help") == 0) {
            print_repl_help();
        } else if (strcmp(cmd, "status") == 0) {
            sim_bsp_print_status();
        } else if (strcmp(cmd, "step") == 0) {
            unsigned int ms = 100u;
            sscanf(line, "%*s %u", &ms);
            sim_rtos_advance_ms(ms);
            sim_bsp_print_status();
        } else if (strcmp(cmd, "drive") == 0) {
            int l = 0, r = 0;
            if (sscanf(line, "%*s %d %d", &l, &r) == 2) {
                app_motion_drive((int16_t)l, (int16_t)r);
            } else {
                printf("Usage: drive <left> <right>\n");
            }
        } else if (strcmp(cmd, "stop") == 0) {
            char mode[16] = "brake";
            sscanf(line, "%*s %15s", mode);
            app_motion_stop(strcmp(mode, "coast") != 0);
        } else if (strcmp(cmd, "servo") == 0) {
            int a = 0;
            if (sscanf(line, "%*s %d", &a) == 1) {
                app_motion_servo_set_angle((int16_t)a);
            }
        } else if (strcmp(cmd, "grip") == 0) {
            char arg[16] = {0};
            if (sscanf(line, "%*s %15s", arg) == 1) {
                if (strcmp(arg, "open") == 0) {
                    app_motion_gripper_open();
                } else if (strcmp(arg, "obj") == 0) {
                    app_motion_gripper_set_object_present(true);
                } else if (strcmp(arg, "clear") == 0) {
                    app_motion_gripper_set_object_present(false);
                }
            }
        } else if (strcmp(cmd, "state") == 0) {
            char arg[16] = {0};
            if (sscanf(line, "%*s %15s", arg) == 1) {
                if (strcmp(arg, "init") == 0) app_set_state(APP_STATE_INIT);
                else if (strcmp(arg, "recherche") == 0) app_set_state(APP_STATE_RECHERCHE);
                else if (strcmp(arg, "approche") == 0) app_set_state(APP_STATE_APPROCHE);
                else if (strcmp(arg, "saisie") == 0) app_set_state(APP_STATE_SAISIE_ET_LECTURE);
                else if (strcmp(arg, "nav") == 0) app_set_state(APP_STATE_NAVIGATION_ZONE);
                else if (strcmp(arg, "depot") == 0) app_set_state(APP_STATE_DEPOT);
                else if (strcmp(arg, "err") == 0) app_set_state(APP_STATE_ERREUR_CRITIQUE);
            }
        } else if (strcmp(cmd, "usb") == 0) {
            int v = 0;
            if (sscanf(line, "%*s %d", &v) == 1) {
                sim_bsp_set_usb(v != 0);
            }
        } else if (strcmp(cmd, "soc") == 0) {
            unsigned int soc = 0u;
            if (sscanf(line, "%*s %u", &soc) == 1) {
                sim_bsp_set_soc((uint16_t)soc);
            }
        } else if (strcmp(cmd, "obs") == 0) {
            float x = 0.0f, y = 0.0f, r = 0.0f;
            if (sscanf(line, "%*s %f %f %f", &x, &y, &r) == 3) {
                if (!sim_bsp_add_obstacle(x, y, r)) {
                    printf("Obstacle list full\n");
                }
            }
        } else if (strcmp(cmd, "clearobs") == 0) {
            sim_bsp_clear_obstacles();
        } else if (strcmp(cmd, "scan") == 0) {
            app_scan_object_t objs[8];
            int n = app_sensors_scan(objs, 8);
            printf("Scan found %d object(s):\n", n);
            for (int i = 0; i < n; i++) {
                printf("  [%d] angle=%.1f deg dist=%.1f mm pos=(%.1f, %.1f) pts=%d\n",
                       i, objs[i].angle_deg, objs[i].dist_mm, objs[i].x_mm, objs[i].y_mm, objs[i].n_points);
            }
        } else if (strcmp(cmd, "leds") == 0) {
            sim_bsp_print_leds();
        } else {
            printf("Unknown command '%s'. Type 'help'.\n", cmd);
        }
    }

    sim_rtos_stop_all();
}

static void print_json_state(const app_scan_object_t *scan_objs, int scan_count)
{
    const sim_robot_state_t *s = sim_bsp_get_state();
    app_apds_data_t apds;
    app_sensors_get_apds(&apds);
    int tof = bsp_sensors_tof_read_mm();

    printf("JSON:{\"t\":%u,\"state\":\"%s\",\"x\":%.2f,\"y\":%.2f,\"heading\":%.2f,"
           "\"motor_l\":%d,\"motor_r\":%d,\"enc_l\":%d,\"enc_r\":%d,"
           "\"servo\":%d,\"gripper\":%d,\"tof\":%d,"
           "\"apds_prox\":%u,\"soc\":%u,\"vbat\":%u,\"ibat\":%d,\"usb\":%d,\"charging\":%d,"
           "\"audio_ready\":%d,\"audio_track\":%u,\"audio_vol\":%u,"
           "\"test_running\":%d,\"leds\":[",
           bsp_get_tick(), state_name(app_get_state()),
           s->x_mm, s->y_mm, s->heading_deg,
           s->motor_cmd[BSP_MOTOR_LEFT], s->motor_cmd[BSP_MOTOR_RIGHT],
           s->enc_total[BSP_MOTOR_LEFT], s->enc_total[BSP_MOTOR_RIGHT],
           s->servo_angle, (int)app_motion_gripper_get_state(), tof,
           apds.proximity, s->battery.soc_percent, s->battery.voltage_mv,
           s->battery.current_ma, s->charger.vbus_connected ? 1 : 0,
           app_power_is_charging() ? 1 : 0,
           app_io_audio_is_ready() ? 1 : 0, s->audio_last_track, s->audio_volume,
           app_test_is_running() ? 1 : 0);

    for (int i = 0; i < BSP_NEO_NUM_LEDS; i++) {
        printf("%s[%u,%u,%u]", (i > 0) ? "," : "",
               s->neo_pixels[i].r, s->neo_pixels[i].g, s->neo_pixels[i].b);
    }

    printf("],\"obstacles\":[");
    for (int i = 0; i < s->num_obstacles; i++) {
        printf("%s{\"x\":%.1f,\"y\":%.1f,\"r\":%.1f}", (i > 0) ? "," : "",
               s->obstacles[i].x_mm, s->obstacles[i].y_mm, s->obstacles[i].radius_mm);
    }

    printf("],\"scan\":[");
    if (scan_objs != NULL) {
        for (int i = 0; i < scan_count; i++) {
            printf("%s{\"angle\":%.1f,\"dist\":%.1f,\"x\":%.1f,\"y\":%.1f,\"pts\":%d}",
                   (i > 0) ? "," : "",
                   scan_objs[i].angle_deg, scan_objs[i].dist_mm,
                   scan_objs[i].x_mm, scan_objs[i].y_mm, scan_objs[i].n_points);
        }
    }
    printf("]}\n");
    fflush(stdout);
}

static void run_server(void)
{
    char line[256];
    setvbuf(stdout, NULL, _IOLBF, 0);

    sim_rtos_reset();
    sim_bsp_reset();
    sim_bsp_set_verbose(false);
    app_init();
    app_start();
    sim_rtos_step_to(10u);
    print_json_state(NULL, 0);

    while (fgets(line, sizeof(line), stdin)) {
        char cmd[32] = {0};
        if (sscanf(line, "%31s", cmd) != 1) {
            continue;
        }
        if (strcmp(cmd, "quit") == 0) {
            break;
        } else if (strcmp(cmd, "state") == 0) {
            print_json_state(NULL, 0);
        } else if (strcmp(cmd, "step") == 0) {
            unsigned int ms = 50u;
            sscanf(line, "%*s %u", &ms);
            if (ms > 5000u) {
                ms = 5000u;
            }
            sim_rtos_advance_ms(ms);
            print_json_state(NULL, 0);
        } else if (strcmp(cmd, "reset") == 0) {
            sim_rtos_stop_all();
            sim_rtos_reset();
            sim_bsp_reset();
            sim_bsp_set_verbose(false);
            app_init();
            app_start();
            sim_rtos_step_to(10u);
            print_json_state(NULL, 0);
        } else if (strcmp(cmd, "drive") == 0) {
            int l = 0, r = 0;
            if (sscanf(line, "%*s %d %d", &l, &r) == 2) {
                app_motion_drive((int16_t)l, (int16_t)r);
            }
            print_json_state(NULL, 0);
        } else if (strcmp(cmd, "stop") == 0) {
            app_motion_stop(true);
            print_json_state(NULL, 0);
        } else if (strcmp(cmd, "servo") == 0) {
            int a = 0;
            if (sscanf(line, "%*s %d", &a) == 1) {
                app_motion_servo_set_angle((int16_t)a);
            }
            print_json_state(NULL, 0);
        } else if (strcmp(cmd, "grip") == 0) {
            char arg[16] = {0};
            if (sscanf(line, "%*s %15s", arg) == 1) {
                if (strcmp(arg, "open") == 0) {
                    app_motion_gripper_open();
                } else if (strcmp(arg, "obj") == 0) {
                    app_motion_gripper_set_object_present(true);
                } else if (strcmp(arg, "clear") == 0) {
                    app_motion_gripper_set_object_present(false);
                }
            }
            print_json_state(NULL, 0);
        } else if (strcmp(cmd, "appstate") == 0) {
            char arg[16] = {0};
            if (sscanf(line, "%*s %15s", arg) == 1) {
                if (strcmp(arg, "init") == 0) app_set_state(APP_STATE_INIT);
                else if (strcmp(arg, "recherche") == 0) app_set_state(APP_STATE_RECHERCHE);
                else if (strcmp(arg, "approche") == 0) app_set_state(APP_STATE_APPROCHE);
                else if (strcmp(arg, "saisie") == 0) app_set_state(APP_STATE_SAISIE_ET_LECTURE);
                else if (strcmp(arg, "nav") == 0) app_set_state(APP_STATE_NAVIGATION_ZONE);
                else if (strcmp(arg, "depot") == 0) app_set_state(APP_STATE_DEPOT);
                else if (strcmp(arg, "err") == 0) app_set_state(APP_STATE_ERREUR_CRITIQUE);
            }
            print_json_state(NULL, 0);
        } else if (strcmp(cmd, "usb") == 0) {
            int v = 0;
            if (sscanf(line, "%*s %d", &v) == 1) {
                sim_bsp_set_usb(v != 0);
            }
            print_json_state(NULL, 0);
        } else if (strcmp(cmd, "soc") == 0) {
            unsigned int soc = 0u;
            if (sscanf(line, "%*s %u", &soc) == 1) {
                sim_bsp_set_soc((uint16_t)soc);
            }
            print_json_state(NULL, 0);
        } else if (strcmp(cmd, "obs") == 0) {
            float x = 0.0f, y = 0.0f, r = 0.0f;
            if (sscanf(line, "%*s %f %f %f", &x, &y, &r) == 3) {
                sim_bsp_add_obstacle(x, y, r);
            }
            print_json_state(NULL, 0);
        } else if (strcmp(cmd, "clearobs") == 0) {
            sim_bsp_clear_obstacles();
            print_json_state(NULL, 0);
        } else if (strcmp(cmd, "scan") == 0) {
            app_scan_object_t objs[8];
            int n = app_sensors_scan(objs, 8);
            print_json_state(objs, n);
        } else {
            print_json_state(NULL, 0);
        }
    }

    sim_rtos_stop_all();
}

static void print_usage(const char *prog)
{
    printf("Usage: %s [options]\n"
           "  --duration <ms>   Simulation duration in ms (default: 10000)\n"
           "  --tests           Run automated app/ self-test suite\n"
           "  --interactive     Interactive REPL mode\n"
           "  --server          JSON line protocol over stdin/stdout (used by gui.py)\n"
           "  --quiet           Hide verbose low-level event logs\n"
           "  --help            Show this help\n", prog);
}

int main(int argc, char **argv)
{
    uint32_t duration_ms = 10000u;
    bool mode_tests = false;
    bool mode_interactive = false;
    bool mode_server = false;
    bool verbose = true;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--tests") == 0) {
            mode_tests = true;
        } else if (strcmp(argv[i], "--interactive") == 0) {
            mode_interactive = true;
        } else if (strcmp(argv[i], "--server") == 0) {
            mode_server = true;
        } else if (strcmp(argv[i], "--quiet") == 0) {
            verbose = false;
        } else if (strcmp(argv[i], "--duration") == 0 && (i + 1) < argc) {
            duration_ms = (uint32_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            print_usage(argv[0]);
            return 0;
        } else {
            fprintf(stderr, "Unknown option: %s\n", argv[i]);
            print_usage(argv[0]);
            return 1;
        }
    }

    if (mode_tests) {
        return run_tests();
    }
    if (mode_interactive) {
        run_interactive();
        return 0;
    }
    if (mode_server) {
        run_server();
        return 0;
    }

    printf("=== Redoubot Simulator (duration=%ums) ===\n", duration_ms);
    sim_rtos_reset();
    sim_bsp_reset();
    sim_bsp_set_verbose(verbose);
    app_init();
    app_start();
    sim_rtos_step_to(duration_ms);
    printf("\n=== Final Robot State ===\n");
    printf("App state: %s\n", state_name(app_get_state()));
    sim_bsp_print_status();
    sim_rtos_stop_all();
    return 0;
}
