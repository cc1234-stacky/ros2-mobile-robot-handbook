#include "safety_fsm.h"
#include "can_protocol.h"

#include <math.h>
#include <stddef.h>

static int16_t median_filter_push_and_get(MedianFilter5 *f, int16_t sample) {
    int16_t tmp[SMARTCAR_MEDIAN_WIN];
    uint8_t i;
    uint8_t j;
    int16_t key;

    f->buf[f->head] = sample;
    f->head = (uint8_t)((f->head + 1u) % SMARTCAR_MEDIAN_WIN);
    if (f->count < SMARTCAR_MEDIAN_WIN) {
        f->count++;
    }

    for (i = 0u; i < f->count; ++i) {
        tmp[i] = f->buf[i];
    }
    /* Insertion sort (N <= 5). */
    for (i = 1u; i < f->count; ++i) {
        key = tmp[i];
        j = i;
        while (j > 0u && tmp[j - 1u] > key) {
            tmp[j] = tmp[j - 1u];
            j--;
        }
        tmp[j] = key;
    }
    return tmp[f->count / 2u];
}

static float clamp_f(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

void smartcar_safety_init(SmartCarSafetyFsm *fsm, uint32_t now_ms) {
    uint8_t i;

    if (fsm == NULL) {
        return;
    }
    fsm->state = FSM_INIT;
    for (i = 0u; i < SMARTCAR_MEDIAN_WIN; ++i) {
        fsm->range_filter.buf[i] = -1;
    }
    fsm->range_filter.count = 0u;
    fsm->range_filter.head = 0u;
    fsm->last_raw_dist_mm = -1;
    fsm->filtered_dist_mm = -1;
    fsm->invalid_streak = 0u;
    fsm->estop_clear_count = 0u;
    fsm->vbat_clear_count = 0u;
    fsm->estop_latched = false;
    fsm->undervoltage_latched = false;
    fsm->watchdog_timed_out = false;
    fsm->sensor_fault = false;
    fsm->can_alive_fault = false;
    fsm->cmd_received = false;
    fsm->cmd_enabled = false;
    fsm->last_cmd_ms = now_ms;
    fsm->cmd_linear_mps = 0.0f;
    fsm->cmd_angular_radps = 0.0f;
    fsm->last_vbat_mv = 7400u;
    fsm->fault_flags = 0u;
}

void smartcar_safety_update_range(SmartCarSafetyFsm *fsm, int16_t raw_dist_mm) {
    if (fsm == NULL) {
        return;
    }
    if (raw_dist_mm < 0 || raw_dist_mm > 5000) {
        /* Invalid reading: do NOT inject -1 into the median buffer, just advance fault streak. */
        fsm->last_raw_dist_mm = -1;
        if (fsm->invalid_streak < 255u) {
            fsm->invalid_streak++;
        }
        fsm->estop_clear_count = 0u;
        if (fsm->invalid_streak >= SMARTCAR_INVALID_CREEP_SAMPLES) {
            fsm->sensor_fault = true;
        }
        if (fsm->invalid_streak >= SMARTCAR_INVALID_STOP_SAMPLES) {
            fsm->filtered_dist_mm = -1;
        }
        return;
    }

    fsm->invalid_streak = 0u;
    fsm->sensor_fault = false;
    fsm->last_raw_dist_mm = raw_dist_mm;
    fsm->filtered_dist_mm = median_filter_push_and_get(&fsm->range_filter, raw_dist_mm);

    if (raw_dist_mm <= SMARTCAR_ESTOP_TRIP_MM || fsm->filtered_dist_mm <= SMARTCAR_ESTOP_TRIP_MM) {
        fsm->estop_latched = true;
        fsm->estop_clear_count = 0u;
    } else if (fsm->estop_latched) {
        if (raw_dist_mm >= SMARTCAR_ESTOP_CLEAR_MM) {
            if (fsm->estop_clear_count < 255u) {
                fsm->estop_clear_count++;
            }
            if (fsm->estop_clear_count >= SMARTCAR_ESTOP_CLEAR_SAMPLES) {
                fsm->estop_latched = false;
                fsm->estop_clear_count = 0u;
            }
        } else {
            fsm->estop_clear_count = 0u;
        }
    }
}

void smartcar_safety_update_vbat(SmartCarSafetyFsm *fsm, uint16_t vbat_mv) {
    if (fsm == NULL) {
        return;
    }
    fsm->last_vbat_mv = vbat_mv;
    if (vbat_mv < SMARTCAR_VBAT_TRIP_MV) {
        fsm->undervoltage_latched = true;
        fsm->vbat_clear_count = 0u;
    } else if (fsm->undervoltage_latched) {
        if (vbat_mv >= SMARTCAR_VBAT_CLEAR_MV) {
            if (fsm->vbat_clear_count < 255u) {
                fsm->vbat_clear_count++;
            }
            if (fsm->vbat_clear_count >= SMARTCAR_VBAT_CLEAR_SAMPLES) {
                fsm->undervoltage_latched = false;
                fsm->vbat_clear_count = 0u;
            }
        } else {
            fsm->vbat_clear_count = 0u;
        }
    }
}

void smartcar_safety_set_command_with_flags(SmartCarSafetyFsm *fsm, float linear_mps,
                                            float angular_radps, uint8_t flags,
                                            uint32_t now_ms) {
    if (fsm == NULL) {
        return;
    }
    fsm->cmd_enabled = ((flags & SMARTCAR_CMD_FLAG_ENABLE) != 0u);
    if (!fsm->cmd_enabled || !isfinite(linear_mps) || !isfinite(angular_radps)) {
        fsm->cmd_linear_mps = 0.0f;
        fsm->cmd_angular_radps = 0.0f;
    } else {
        fsm->cmd_linear_mps = clamp_f(linear_mps, -1.0f, 1.0f);
        fsm->cmd_angular_radps = clamp_f(angular_radps, -3.0f, 3.0f);
    }
    if ((flags & SMARTCAR_CMD_FLAG_ESTOP_CLEAR) != 0u && fsm->estop_latched) {
        /* Host may only confirm ESTOP clear once BOTH raw and filtered range are valid and >= clear threshold. */
        if (fsm->invalid_streak == 0u &&
            fsm->last_raw_dist_mm >= SMARTCAR_ESTOP_CLEAR_MM &&
            fsm->filtered_dist_mm >= SMARTCAR_ESTOP_CLEAR_MM) {
            fsm->estop_latched = false;
            fsm->estop_clear_count = 0u;
        }
    }
    fsm->cmd_received = true;
    fsm->last_cmd_ms = now_ms;
    fsm->watchdog_timed_out = false;
}

void smartcar_safety_set_command(SmartCarSafetyFsm *fsm, float linear_mps,
                                 float angular_radps, uint32_t now_ms) {
    smartcar_safety_set_command_with_flags(fsm, linear_mps, angular_radps,
                                           SMARTCAR_CMD_FLAG_ENABLE, now_ms);
}

void smartcar_safety_set_alive_fault(SmartCarSafetyFsm *fsm, bool fault) {
    if (fsm == NULL) {
        return;
    }
    fsm->can_alive_fault = fault;
}

void smartcar_diff_drive_ik(float linear_mps, float angular_radps,
                            float *left_mps, float *right_mps) {
    float v_l;
    float v_r;
    float max_abs;
    float scale;

    if (left_mps == NULL || right_mps == NULL) {
        return;
    }
    v_l = linear_mps - 0.5f * angular_radps * SMARTCAR_WHEEL_BASE_M;
    v_r = linear_mps + 0.5f * angular_radps * SMARTCAR_WHEEL_BASE_M;

    max_abs = (float)fabs((double)v_l);
    if ((float)fabs((double)v_r) > max_abs) {
        max_abs = (float)fabs((double)v_r);
    }
    if (max_abs > SMARTCAR_MAX_WHEEL_SPEED_MPS) {
        scale = SMARTCAR_MAX_WHEEL_SPEED_MPS / max_abs;
        v_l *= scale;
        v_r *= scale;
    }
    *left_mps = v_l;
    *right_mps = v_r;
}

int16_t smartcar_ultrasonic_pulse_to_mm(uint32_t pulse_us, bool echo_received) {
    int16_t dist_mm;

    if (!echo_received || pulse_us <= SMARTCAR_ECHO_MIN_US ||
        pulse_us > SMARTCAR_ECHO_OOR_MAX_US) {
        return -1;
    }
    if (pulse_us >= SMARTCAR_ECHO_MAX_RANGE_US) {
        /* HC-SR04 open-space no-echo pulse (~38 ms): report conservative clear range. */
        return SMARTCAR_ECHO_OOR_DIST_MM;
    }
    /* Speed of sound ~0.34 mm/us round-trip => 0.17 mm/us */
    dist_mm = (int16_t)((pulse_us * 17u) / 100u);
    if (dist_mm > SMARTCAR_ECHO_OOR_DIST_MM) {
        dist_mm = SMARTCAR_ECHO_OOR_DIST_MM;
    }
    return dist_mm;
}

void smartcar_safety_step(SmartCarSafetyFsm *fsm, uint32_t now_ms,
                          SmartCarSafetyOutput *out) {
    float lin = 0.0f;
    float ang = 0.0f;
    uint8_t flags = 0u;
    uint32_t elapsed_ms;

    if (fsm == NULL || out == NULL) {
        return;
    }

    elapsed_ms = now_ms - fsm->last_cmd_ms;
    if (!fsm->cmd_received || elapsed_ms > SMARTCAR_CMD_WATCHDOG_MS) {
        fsm->watchdog_timed_out = true;
    } else {
        fsm->watchdog_timed_out = false;
    }

    if (fsm->estop_latched) {
        flags |= SMARTCAR_FAULT_ESTOP_LATCHED;
    }
    if (fsm->watchdog_timed_out) {
        flags |= SMARTCAR_FAULT_WATCHDOG;
    }
    if (fsm->undervoltage_latched) {
        flags |= SMARTCAR_FAULT_UNDERVOLTAGE;
    }
    if (fsm->sensor_fault) {
        flags |= SMARTCAR_FAULT_SENSOR_FAULT;
    }
    if (fsm->invalid_streak >= SMARTCAR_INVALID_STOP_SAMPLES) {
        flags |= SMARTCAR_FAULT_SENSOR_STOP;
    }
    if (fsm->can_alive_fault) {
        flags |= SMARTCAR_FAULT_CAN_ALIVE;
    }
    fsm->fault_flags = flags;

    /* Priority order: UNDERVOLTAGE > WATCHDOG/CAN_ALIVE > SENSOR_STOP (>=20) >
     * ESTOP (reverse allowed; clamped to [-0.08, 0] & ang=0 when invalid_streak >= 3) >
     * CREEP (>=3) > READY. */
    if (fsm->undervoltage_latched) {
        fsm->state = FSM_UNDERVOLTAGE;
        lin = 0.0f;
        ang = 0.0f;
    } else if (fsm->watchdog_timed_out || fsm->can_alive_fault) {
        fsm->state = FSM_WATCHDOG;
        lin = 0.0f;
        ang = 0.0f;
    } else if (fsm->invalid_streak >= SMARTCAR_INVALID_STOP_SAMPLES) {
        /* Persistent ultrasonic failure (>= 20 samples): full fail-safe stop in all directions,
         * overriding ESTOP reverse escape. */
        fsm->state = FSM_SENSOR_STOP;
        lin = 0.0f;
        ang = 0.0f;
    } else if (fsm->estop_latched) {
        fsm->state = FSM_ESTOP;
        /* Reverse allowed to back away from obstacle; forward and spin-in-place blocked.
         * If ultrasonic is degraded (invalid_streak >= 3), clamp reverse to creep limit & zero angular. */
        if (fsm->cmd_enabled && fsm->cmd_linear_mps < 0.0f) {
            if (fsm->invalid_streak >= SMARTCAR_INVALID_CREEP_SAMPLES) {
                lin = clamp_f(fsm->cmd_linear_mps, -SMARTCAR_INVALID_CREEP_MPS, 0.0f);
                ang = 0.0f;
            } else {
                lin = fsm->cmd_linear_mps;
                ang = fsm->cmd_angular_radps;
            }
        } else {
            lin = 0.0f;
            ang = 0.0f;
        }
    } else if (fsm->invalid_streak >= SMARTCAR_INVALID_CREEP_SAMPLES) {
        /* Short ultrasonic dropout (>= 3 samples): symmetric |lin| clamp and zero angular rate. */
        fsm->state = FSM_CREEP;
        if (fsm->cmd_enabled) {
            lin = clamp_f(fsm->cmd_linear_mps,
                          -SMARTCAR_INVALID_CREEP_MPS, SMARTCAR_INVALID_CREEP_MPS);
        } else {
            lin = 0.0f;
        }
        ang = 0.0f;
    } else {
        fsm->state = FSM_READY;
        if (fsm->cmd_enabled) {
            lin = fsm->cmd_linear_mps;
            ang = fsm->cmd_angular_radps;
        } else {
            lin = 0.0f;
            ang = 0.0f;
        }
    }

    smartcar_diff_drive_ik(lin, ang, &out->left_mps, &out->right_mps);
    out->state = fsm->state;
    out->fault_flags = flags;
    out->filtered_dist_mm = fsm->filtered_dist_mm;
}
