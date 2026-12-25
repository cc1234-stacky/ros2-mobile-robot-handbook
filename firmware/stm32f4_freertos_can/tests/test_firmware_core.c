#include "can_protocol.h"
#include "crc8.h"
#include "pid.h"
#include "safety_fsm.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_passed = 0;
static int g_failed = 0;

#define CHECK(expr, name)                                                   \
    do {                                                                    \
        if (expr) {                                                         \
            g_passed++;                                                     \
        } else {                                                            \
            g_failed++;                                                     \
            fprintf(stderr, "FAIL [%s] at line %d: %s\n",                   \
                    (name), __LINE__, #expr);                               \
        }                                                                   \
    } while (0)

static void print_hex8(const uint8_t buf[8]) {
    int i;
    for (i = 0; i < 8; ++i) {
        printf("%02X", (unsigned)buf[i]);
    }
}

static void dump_golden_vectors(void) {
    uint8_t buf[8];
    CanCmdVel cmd = { 250, -450, SMARTCAR_CMD_FLAG_ENABLE, 0u, 3u };
    CanSensTelemetry sens = { 364, 0x06u, SMARTCAR_FAULT_ESTOP_LATCHED, 7420u, 7u };
    CanWheelOdom odom = { 283, 217, 610, 480 };
    CanDiagHeartbeat diag = { FSM_READY, 0u, 2u, 96u, 18u, 125u };

    smartcar_can_pack_cmd_vel(&cmd, buf);
    printf("CMD_VEL 0x101 ");
    print_hex8(buf);
    printf("\n");

    smartcar_can_pack_sens_telemetry(&sens, buf);
    printf("SENS_TELEMETRY 0x201 ");
    print_hex8(buf);
    printf("\n");

    smartcar_can_pack_wheel_odom(&odom, buf);
    printf("WHEEL_ODOM 0x202 ");
    print_hex8(buf);
    printf("\n");

    smartcar_can_pack_diag_heartbeat(&diag, buf);
    printf("DIAG_HEARTBEAT 0x301 ");
    print_hex8(buf);
    printf("\n");
}

static void test_crc8(void) {
    const uint8_t golden[] = "123456789";
    uint8_t zero = 0x00u;
    CHECK(smartcar_crc8_sae_j1850(golden, 9u) == 0x4Bu, "crc8_golden_123456789");
    CHECK(smartcar_crc8_sae_j1850(&zero, 0u) == 0x00u, "crc8_empty");
    CHECK(smartcar_crc8_sae_j1850(NULL, 4u) == 0x00u, "crc8_null");
}

static void test_can_cmd_vel(void) {
    CanCmdVel in = { 300, -1200, SMARTCAR_CMD_FLAG_ENABLE, 0u, 0u };
    CanCmdVel clamped_in = { 2500, -5000, SMARTCAR_CMD_FLAG_ENABLE, 0u, 15u };
    CanCmdVel out;
    CanAliveTracker tr;
    uint8_t frame[8];
    uint8_t bad[8];

    smartcar_alive_init(&tr);
    smartcar_can_pack_cmd_vel(&in, frame);
    CHECK(smartcar_can_unpack_cmd_vel(frame, 8u, &tr, &out) == CAN_DECODE_OK, "cmd_unpack_ok");
    CHECK(out.linear_mmps == 300 && out.angular_mradps == -1200, "cmd_values_match");
    CHECK(out.flags == SMARTCAR_CMD_FLAG_ENABLE && out.alive_counter == 0u, "cmd_flags_counter");

    /* Clamping out-of-range inputs */
    smartcar_can_pack_cmd_vel(&clamped_in, frame);
    CHECK(smartcar_can_unpack_cmd_vel(frame, 8u, NULL, &out) == CAN_DECODE_OK, "cmd_clamped_ok");
    CHECK(out.linear_mmps == SMARTCAR_LINEAR_MAX_MMPS, "cmd_linear_clamped");
    CHECK(out.angular_mradps == SMARTCAR_ANGULAR_MIN_MRADPS, "cmd_angular_clamped");

    /* Single bit flip must fail CRC */
    memcpy(bad, frame, 8u);
    bad[1] ^= 0x04u;
    CHECK(smartcar_can_unpack_cmd_vel(bad, 8u, NULL, &out) == CAN_DECODE_ERR_CRC, "cmd_bitflip_crc");

    /* Wrong DLC rejected */
    CHECK(smartcar_can_unpack_cmd_vel(frame, 7u, NULL, &out) == CAN_DECODE_ERR_DLC, "cmd_dlc_err");

    /* Alive counter checks: 0 -> 1 (ok), 1 -> 3 (ok, 1 missed), 3 -> 3 (freeze fail), 3 -> 9 (jump fail), 15 -> 0 (wrap ok) */
    smartcar_alive_init(&tr);
    CHECK(smartcar_alive_check(&tr, 0u) == true, "alive_init_0");
    CHECK(smartcar_alive_check(&tr, 1u) == true, "alive_step_1");
    CHECK(smartcar_alive_check(&tr, 3u) == true, "alive_skip_1");
    CHECK(smartcar_alive_check(&tr, 3u) == false, "alive_freeze_fault");
    CHECK(smartcar_alive_check(&tr, 9u) == false, "alive_jump_fault");
    smartcar_alive_init(&tr);
    CHECK(smartcar_alive_check(&tr, 15u) == true, "alive_wrap_init");
    CHECK(smartcar_alive_check(&tr, 0u) == true, "alive_wrap_ok");
}

static void test_can_other_frames(void) {
    CanSensTelemetry s_in = { -1, 0x09u, SMARTCAR_FAULT_SENSOR_FAULT, 7350u, 12u };
    CanSensTelemetry s_out;
    CanWheelOdom o_in = { -250, 310, -500, 620 };
    CanWheelOdom o_out;
    CanDiagHeartbeat d_in = { FSM_ESTOP, 12u, 4u, 80u, 22u, 600u };
    CanDiagHeartbeat d_out;
    uint8_t buf[8];

    smartcar_can_pack_sens_telemetry(&s_in, buf);
    CHECK(smartcar_can_unpack_sens_telemetry(buf, 8u, NULL, &s_out) == CAN_DECODE_OK, "sens_unpack_ok");
    CHECK(s_out.dist_mm == -1 && s_out.ir_mask == 0x09u && s_out.vbat_mv == 7350u, "sens_values");

    buf[3] ^= 0x01u;
    CHECK(smartcar_can_unpack_sens_telemetry(buf, 8u, NULL, &s_out) == CAN_DECODE_ERR_CRC, "sens_crc_fail");

    smartcar_can_pack_wheel_odom(&o_in, buf);
    CHECK(smartcar_can_unpack_wheel_odom(buf, 8u, &o_out) == CAN_DECODE_OK, "odom_unpack_ok");
    CHECK(o_out.left_mmps == -250 && o_out.right_mmps == 310 &&
          o_out.pwm_l_permille == -500 && o_out.pwm_r_permille == 620, "odom_values");

    smartcar_can_pack_diag_heartbeat(&d_in, buf);
    CHECK(smartcar_can_unpack_diag_heartbeat(buf, 8u, &d_out) == CAN_DECODE_OK, "diag_unpack_ok");
    CHECK(d_out.fsm_state == FSM_ESTOP && d_out.can_tec == 12u &&
          d_out.free_heap_kb == 22u && d_out.uptime_s == 600u, "diag_values");
}

static void test_pid(void) {
    SmartCarPid pid;
    float meas = 0.0f;
    float u = 0.0f;
    int i;

    smartcar_pid_init(&pid, 2.5f, 3.0f, 0.05f, 1.0f, -1.0f, 1.0f, 0.3f);
    for (i = 0; i < 500; ++i) {
        u = smartcar_pid_update(&pid, 0.30f, meas, 0.02f);
        /* First-order plant */
        meas += (0.5f * u - meas) * 0.2f;
    }
    CHECK(fabsf(meas - 0.30f) < 0.01f, "pid_step_converges");

    /* Anti-windup saturation check */
    smartcar_pid_reset(&pid);
    for (i = 0; i < 100; ++i) {
        u = smartcar_pid_update(&pid, 10.0f, 0.0f, 0.05f);
    }
    CHECK(u <= 1.0f && fabsf(pid.integral) <= 1.0f + 1e-5f, "pid_anti_windup_clamp");
    smartcar_pid_reset(&pid);
    CHECK(pid.integral == 0.0f && pid.initialized == 0, "pid_reset");
}

static void test_safety_fsm(void) {
    SmartCarSafetyFsm fsm;
    SmartCarSafetyOutput out;
    int i;

    smartcar_safety_init(&fsm, 0u);
    smartcar_safety_update_vbat(&fsm, 7400u);
    smartcar_safety_set_command(&fsm, 0.25f, 0.0f, 0u);

    /* Median filter rejects single 50 mm spike? Wait: raw <= 180 mm triggers latched estop immediately by design,
       so test high outlier spike (2000 mm) rejection in median buffer. */
    smartcar_safety_update_range(&fsm, 450);
    smartcar_safety_update_range(&fsm, 460);
    smartcar_safety_update_range(&fsm, 2000); /* Outlier spike */
    smartcar_safety_update_range(&fsm, 455);
    smartcar_safety_update_range(&fsm, 458);
    smartcar_safety_step(&fsm, 100u, &out);
    CHECK(out.filtered_dist_mm == 458, "median_rejects_high_spike");
    CHECK(out.state == FSM_READY && out.left_mps > 0.20f, "fsm_ready_drives_forward");

    /* Latched E-stop at <= 180 mm */
    smartcar_safety_update_range(&fsm, 175);
    smartcar_safety_step(&fsm, 120u, &out);
    CHECK(out.state == FSM_ESTOP && (out.fault_flags & SMARTCAR_FAULT_ESTOP_LATCHED) != 0u, "estop_latches");
    CHECK(out.left_mps == 0.0f && out.right_mps == 0.0f, "estop_blocks_forward");

    /* Reverse allowed during E-stop */
    smartcar_safety_set_command(&fsm, -0.15f, 0.0f, 140u);
    smartcar_safety_step(&fsm, 140u, &out);
    CHECK(out.left_mps < -0.10f && out.right_mps < -0.10f, "estop_allows_reverse");

    /* Spin-in-place (linear=0, angular!=0) blocked during E-stop */
    smartcar_safety_set_command(&fsm, 0.0f, 1.0f, 150u);
    smartcar_safety_step(&fsm, 150u, &out);
    CHECK(out.left_mps == 0.0f && out.right_mps == 0.0f, "estop_blocks_spin");

    /* Hysteresis clear: 2 samples >= 220 mm not enough, 3rd sample clears */
    smartcar_safety_set_command(&fsm, 0.20f, 0.0f, 160u);
    smartcar_safety_update_range(&fsm, 250);
    smartcar_safety_update_range(&fsm, 260);
    smartcar_safety_step(&fsm, 180u, &out);
    CHECK(out.state == FSM_ESTOP, "estop_needs_3_samples");
    smartcar_safety_update_range(&fsm, 270);
    smartcar_safety_step(&fsm, 200u, &out);
    CHECK(out.state == FSM_READY && out.left_mps > 0.15f, "estop_clears_on_3rd");

    /* Watchdog timeout (> 500 ms since last command) */
    smartcar_safety_step(&fsm, 750u, &out);
    CHECK(out.state == FSM_WATCHDOG && (out.fault_flags & SMARTCAR_FAULT_WATCHDOG) != 0u, "watchdog_trips");
    CHECK(out.left_mps == 0.0f && out.right_mps == 0.0f, "watchdog_stops_motors");

    /* Undervoltage latch (< 6600 mV) and 5-sample clear (>= 7000 mV) */
    smartcar_safety_set_command(&fsm, 0.20f, 0.0f, 800u);
    smartcar_safety_update_vbat(&fsm, 6450u);
    smartcar_safety_step(&fsm, 800u, &out);
    CHECK(out.state == FSM_UNDERVOLTAGE && out.left_mps == 0.0f, "uv_trips");
    for (i = 0; i < 4; ++i) {
        smartcar_safety_update_vbat(&fsm, 7100u);
    }
    smartcar_safety_step(&fsm, 850u, &out);
    CHECK(out.state == FSM_UNDERVOLTAGE, "uv_holds_until_5_samples");
    smartcar_safety_update_vbat(&fsm, 7100u);
    smartcar_safety_step(&fsm, 860u, &out);
    CHECK(out.state == FSM_READY, "uv_clears_on_5th");

    /* Sensor invalid streak: 3 => symmetric creep limit |lin| <= 0.08 m/s & ang=0, 20 => full stop */
    smartcar_safety_set_command(&fsm, 0.30f, 1.2f, 900u);
    for (i = 0; i < 3; ++i) {
        smartcar_safety_update_range(&fsm, -1);
    }
    smartcar_safety_step(&fsm, 920u, &out);
    CHECK(out.state == FSM_CREEP &&
          (out.fault_flags & SMARTCAR_FAULT_SENSOR_FAULT) != 0u &&
          (out.fault_flags & SMARTCAR_FAULT_SENSOR_STOP) == 0u &&
          fabsf(out.left_mps - SMARTCAR_INVALID_CREEP_MPS) < 1e-4f &&
          fabsf(out.right_mps - SMARTCAR_INVALID_CREEP_MPS) < 1e-4f,
          "sensor_fault_creep_forward_and_ang_zero");

    /* Negative (reverse) + angular command during invalid_streak >= 3 must be clamped symmetrically */
    smartcar_safety_set_command(&fsm, -0.40f, -1.5f, 930u);
    smartcar_safety_step(&fsm, 935u, &out);
    CHECK(out.state == FSM_CREEP &&
          fabsf(out.left_mps - (-SMARTCAR_INVALID_CREEP_MPS)) < 1e-4f &&
          fabsf(out.right_mps - (-SMARTCAR_INVALID_CREEP_MPS)) < 1e-4f,
          "sensor_fault_creep_reverse_clamped_and_ang_zero");

    /* Persistent invalid streak >= 20 must enter FSM_SENSOR_STOP and force ALL outputs to zero */
    for (i = 0; i < 17; ++i) {
        smartcar_safety_update_range(&fsm, -1);
    }
    smartcar_safety_set_command(&fsm, -0.40f, 1.5f, 945u);
    smartcar_safety_step(&fsm, 950u, &out);
    CHECK(out.state == FSM_SENSOR_STOP &&
          (out.fault_flags & (SMARTCAR_FAULT_SENSOR_FAULT | SMARTCAR_FAULT_SENSOR_STOP)) ==
          (SMARTCAR_FAULT_SENSOR_FAULT | SMARTCAR_FAULT_SENSOR_STOP) &&
          out.left_mps == 0.0f && out.right_mps == 0.0f && out.filtered_dist_mm == -1,
          "sensor_fault_stop_blocks_reverse_and_ang");

    /* P1 regression: ESTOP latched + >= 3 invalid ultrasonic samples must clamp reverse to -0.08 m/s & ang=0,
     * while still blocking forward motion; >= 20 invalid samples must enter FSM_SENSOR_STOP (both wheels 0). */
    smartcar_safety_update_range(&fsm, 150); /* Latch ESTOP */
    for (i = 0; i < 3; ++i) {
        smartcar_safety_update_range(&fsm, -1);
    }
    smartcar_safety_set_command(&fsm, 0.30f, 0.5f, 952u);
    smartcar_safety_step(&fsm, 952u, &out);
    CHECK(out.state == FSM_ESTOP &&
          out.left_mps == 0.0f && out.right_mps == 0.0f,
          "estop_plus_3_invalid_still_blocks_forward");
    smartcar_safety_set_command(&fsm, -0.40f, 1.5f, 954u);
    smartcar_safety_step(&fsm, 954u, &out);
    CHECK(out.state == FSM_ESTOP &&
          (out.fault_flags & (SMARTCAR_FAULT_ESTOP_LATCHED | SMARTCAR_FAULT_SENSOR_FAULT)) ==
          (SMARTCAR_FAULT_ESTOP_LATCHED | SMARTCAR_FAULT_SENSOR_FAULT) &&
          fabsf(out.left_mps - (-SMARTCAR_INVALID_CREEP_MPS)) < 1e-4f &&
          fabsf(out.right_mps - (-SMARTCAR_INVALID_CREEP_MPS)) < 1e-4f,
          "estop_plus_3_invalid_clamps_reverse_and_zeroes_ang");
    for (i = 0; i < 17; ++i) {
        smartcar_safety_update_range(&fsm, -1);
    }
    smartcar_safety_set_command(&fsm, -0.40f, 1.5f, 956u);
    smartcar_safety_step(&fsm, 956u, &out);
    CHECK(out.state == FSM_SENSOR_STOP &&
          (out.fault_flags & (SMARTCAR_FAULT_ESTOP_LATCHED | SMARTCAR_FAULT_SENSOR_FAULT | SMARTCAR_FAULT_SENSOR_STOP)) ==
          (SMARTCAR_FAULT_ESTOP_LATCHED | SMARTCAR_FAULT_SENSOR_FAULT | SMARTCAR_FAULT_SENSOR_STOP) &&
          out.left_mps == 0.0f && out.right_mps == 0.0f,
          "estop_plus_20_invalid_forces_full_stop");
    /* Clear ESTOP back to healthy state for subsequent tests */
    for (i = 0; i < 3; ++i) {
        smartcar_safety_update_range(&fsm, 500);
    }

    /* Alive counter fault must stop motors immediately and recover once cleared */
    smartcar_safety_update_range(&fsm, 500);
    smartcar_safety_set_command(&fsm, 0.25f, 0.0f, 960u);
    smartcar_safety_set_alive_fault(&fsm, true);
    smartcar_safety_step(&fsm, 970u, &out);
    CHECK(out.state == FSM_WATCHDOG &&
          (out.fault_flags & SMARTCAR_FAULT_CAN_ALIVE) != 0u &&
          out.left_mps == 0.0f && out.right_mps == 0.0f,
          "alive_fault_stops_motors");
    smartcar_safety_set_alive_fault(&fsm, false);
    smartcar_safety_step(&fsm, 975u, &out);
    CHECK(out.state == FSM_READY && out.left_mps > 0.20f, "alive_fault_recovers");

    /* CMD_FLAG_ENABLE == 0 must zero output without tripping watchdog */
    smartcar_safety_set_command_with_flags(&fsm, 0.30f, 0.5f, 0u, 980u);
    smartcar_safety_step(&fsm, 985u, &out);
    CHECK(out.state == FSM_READY &&
          (out.fault_flags & SMARTCAR_FAULT_WATCHDOG) == 0u &&
          out.left_mps == 0.0f && out.right_mps == 0.0f,
          "cmd_flag_disable_stops_cleanly");

    /* CMD_FLAG_ESTOP_CLEAR rejected while obstacle present, accepted once range >= 220 mm */
    smartcar_safety_update_range(&fsm, 150);
    smartcar_safety_set_command_with_flags(&fsm, 0.25f, 0.0f,
                                           SMARTCAR_CMD_FLAG_ENABLE | SMARTCAR_CMD_FLAG_ESTOP_CLEAR,
                                           990u);
    smartcar_safety_step(&fsm, 990u, &out);
    CHECK(out.state == FSM_ESTOP && out.left_mps == 0.0f && out.right_mps == 0.0f,
          "estop_clear_flag_rejected_when_blocked");
    /* Push clear samples so filtered median >= 220 mm, then clear on explicit flag before 3rd auto-clear */
    smartcar_safety_update_range(&fsm, 400);
    smartcar_safety_update_range(&fsm, 400);
    smartcar_safety_set_command_with_flags(&fsm, 0.25f, 0.0f,
                                           SMARTCAR_CMD_FLAG_ENABLE | SMARTCAR_CMD_FLAG_ESTOP_CLEAR,
                                           995u);
    smartcar_safety_step(&fsm, 995u, &out);
    CHECK(out.state == FSM_READY && out.left_mps > 0.20f, "estop_clear_flag_clears_when_safe");

    /* NaN command fails safe to zero */
    smartcar_safety_update_range(&fsm, 500);
    smartcar_safety_set_command(&fsm, (float)NAN, 0.5f, 1000u);
    smartcar_safety_step(&fsm, 1000u, &out);
    CHECK(out.left_mps == 0.0f && out.right_mps == 0.0f, "nan_cmd_fails_safe");

    /* P2-2: Ultrasonic pulse classification distinguishes HC-SR04 open-space (~38 ms) from sensor fault */
    CHECK(smartcar_ultrasonic_pulse_to_mm(1000u, true) == 170, "echo_normal_170mm");
    CHECK(smartcar_ultrasonic_pulse_to_mm(38000u, true) == SMARTCAR_ECHO_OOR_DIST_MM, "echo_oor_38ms_maps_4000mm");
    CHECK(smartcar_ultrasonic_pulse_to_mm(0u, false) == -1, "echo_timeout_no_edge_is_fault");
    CHECK(smartcar_ultrasonic_pulse_to_mm(50u, true) == -1, "echo_glitch_short_is_fault");
    CHECK(smartcar_ultrasonic_pulse_to_mm(50000u, true) == -1, "echo_stuck_long_is_fault");
}

int main(int argc, char **argv) {
    if (argc > 1 && strcmp(argv[1], "--dump-vectors") == 0) {
        dump_golden_vectors();
        return 0;
    }

    test_crc8();
    test_can_cmd_vel();
    test_can_other_frames();
    test_pid();
    test_safety_fsm();

    printf("[STM32 CORE HOST TESTS] passed=%d failed=%d\n", g_passed, g_failed);
    return (g_failed == 0) ? 0 : 1;
}
