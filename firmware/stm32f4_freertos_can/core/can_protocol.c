#include "can_protocol.h"
#include "crc8.h"

static void put_u16_le(uint8_t *buf, uint16_t v) {
    buf[0] = (uint8_t)(v & 0xFFu);
    buf[1] = (uint8_t)((v >> 8u) & 0xFFu);
}

static uint16_t get_u16_le(const uint8_t *buf) {
    return (uint16_t)((uint16_t)buf[0] | (uint16_t)((uint16_t)buf[1] << 8u));
}

static void put_i16_le(uint8_t *buf, int16_t v) {
    put_u16_le(buf, (uint16_t)v);
}

static int16_t get_i16_le(const uint8_t *buf) {
    return (int16_t)get_u16_le(buf);
}

static int16_t clamp_i16(int16_t v, int16_t lo, int16_t hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

void smartcar_alive_init(CanAliveTracker *tracker) {
    if (tracker == NULL) {
        return;
    }
    tracker->initialized = false;
    tracker->last_counter = 0u;
}

bool smartcar_alive_check(CanAliveTracker *tracker, uint8_t counter) {
    uint8_t c = (uint8_t)(counter & 0x0Fu);
    uint8_t delta;

    if (tracker == NULL) {
        return true;
    }
    if (!tracker->initialized) {
        tracker->initialized = true;
        tracker->last_counter = c;
        return true;
    }

    delta = (uint8_t)((c - tracker->last_counter) & 0x0Fu);
    tracker->last_counter = c;

    /* Accept strictly advancing modulo-16 counter with at most 1 missed frame (delta 1 or 2). */
    return (delta == 1u || delta == 2u);
}

void smartcar_can_pack_cmd_vel(const CanCmdVel *cmd, uint8_t out[8]) {
    int16_t lin;
    int16_t ang;

    if (cmd == NULL || out == NULL) {
        return;
    }
    lin = clamp_i16(cmd->linear_mmps, SMARTCAR_LINEAR_MIN_MMPS, SMARTCAR_LINEAR_MAX_MMPS);
    ang = clamp_i16(cmd->angular_mradps, SMARTCAR_ANGULAR_MIN_MRADPS, SMARTCAR_ANGULAR_MAX_MRADPS);

    put_i16_le(&out[0], lin);
    put_i16_le(&out[2], ang);
    out[4] = cmd->flags;
    out[5] = cmd->reserved;
    out[6] = (uint8_t)(cmd->alive_counter & 0x0Fu);
    out[7] = smartcar_crc8_sae_j1850(out, 7u);
}

CanDecodeStatus smartcar_can_unpack_cmd_vel(const uint8_t data[8], uint8_t dlc,
                                            CanAliveTracker *tracker, CanCmdVel *out) {
    uint8_t expected_crc;
    uint8_t counter;

    if (data == NULL || out == NULL) {
        return CAN_DECODE_ERR_NULL;
    }
    if (dlc != SMARTCAR_CAN_DLC) {
        return CAN_DECODE_ERR_DLC;
    }
    expected_crc = smartcar_crc8_sae_j1850(data, 7u);
    if (data[7] != expected_crc) {
        return CAN_DECODE_ERR_CRC;
    }

    counter = (uint8_t)(data[6] & 0x0Fu);
    out->linear_mmps = clamp_i16(get_i16_le(&data[0]),
                                 SMARTCAR_LINEAR_MIN_MMPS, SMARTCAR_LINEAR_MAX_MMPS);
    out->angular_mradps = clamp_i16(get_i16_le(&data[2]),
                                    SMARTCAR_ANGULAR_MIN_MRADPS, SMARTCAR_ANGULAR_MAX_MRADPS);
    out->flags = data[4];
    out->reserved = data[5];
    out->alive_counter = counter;

    if (tracker != NULL && !smartcar_alive_check(tracker, counter)) {
        return CAN_DECODE_ERR_COUNTER;
    }
    return CAN_DECODE_OK;
}

void smartcar_can_pack_sens_telemetry(const CanSensTelemetry *sens, uint8_t out[8]) {
    if (sens == NULL || out == NULL) {
        return;
    }
    put_i16_le(&out[0], sens->dist_mm);
    out[2] = (uint8_t)(sens->ir_mask & 0x0Fu);
    out[3] = sens->fault_flags;
    put_u16_le(&out[4], sens->vbat_mv);
    out[6] = (uint8_t)(sens->alive_counter & 0x0Fu);
    out[7] = smartcar_crc8_sae_j1850(out, 7u);
}

CanDecodeStatus smartcar_can_unpack_sens_telemetry(const uint8_t data[8], uint8_t dlc,
                                                   CanAliveTracker *tracker, CanSensTelemetry *out) {
    uint8_t expected_crc;
    uint8_t counter;

    if (data == NULL || out == NULL) {
        return CAN_DECODE_ERR_NULL;
    }
    if (dlc != SMARTCAR_CAN_DLC) {
        return CAN_DECODE_ERR_DLC;
    }
    expected_crc = smartcar_crc8_sae_j1850(data, 7u);
    if (data[7] != expected_crc) {
        return CAN_DECODE_ERR_CRC;
    }

    counter = (uint8_t)(data[6] & 0x0Fu);
    out->dist_mm = get_i16_le(&data[0]);
    out->ir_mask = (uint8_t)(data[2] & 0x0Fu);
    out->fault_flags = data[3];
    out->vbat_mv = get_u16_le(&data[4]);
    out->alive_counter = counter;

    if (tracker != NULL && !smartcar_alive_check(tracker, counter)) {
        return CAN_DECODE_ERR_COUNTER;
    }
    return CAN_DECODE_OK;
}

void smartcar_can_pack_wheel_odom(const CanWheelOdom *odom, uint8_t out[8]) {
    if (odom == NULL || out == NULL) {
        return;
    }
    put_i16_le(&out[0], odom->left_mmps);
    put_i16_le(&out[2], odom->right_mmps);
    put_i16_le(&out[4], odom->pwm_l_permille);
    put_i16_le(&out[6], odom->pwm_r_permille);
}

CanDecodeStatus smartcar_can_unpack_wheel_odom(const uint8_t data[8], uint8_t dlc,
                                               CanWheelOdom *out) {
    if (data == NULL || out == NULL) {
        return CAN_DECODE_ERR_NULL;
    }
    if (dlc != SMARTCAR_CAN_DLC) {
        return CAN_DECODE_ERR_DLC;
    }
    out->left_mmps = get_i16_le(&data[0]);
    out->right_mmps = get_i16_le(&data[2]);
    out->pwm_l_permille = get_i16_le(&data[4]);
    out->pwm_r_permille = get_i16_le(&data[6]);
    return CAN_DECODE_OK;
}

void smartcar_can_pack_diag_heartbeat(const CanDiagHeartbeat *diag, uint8_t out[8]) {
    if (diag == NULL || out == NULL) {
        return;
    }
    out[0] = diag->fsm_state;
    out[1] = diag->can_tec;
    out[2] = diag->can_rec;
    out[3] = diag->min_stack_words;
    put_u16_le(&out[4], diag->free_heap_kb);
    put_u16_le(&out[6], diag->uptime_s);
}

CanDecodeStatus smartcar_can_unpack_diag_heartbeat(const uint8_t data[8], uint8_t dlc,
                                                   CanDiagHeartbeat *out) {
    if (data == NULL || out == NULL) {
        return CAN_DECODE_ERR_NULL;
    }
    if (dlc != SMARTCAR_CAN_DLC) {
        return CAN_DECODE_ERR_DLC;
    }
    out->fsm_state = data[0];
    out->can_tec = data[1];
    out->can_rec = data[2];
    out->min_stack_words = data[3];
    out->free_heap_kb = get_u16_le(&data[4]);
    out->uptime_s = get_u16_le(&data[6]);
    return CAN_DECODE_OK;
}
