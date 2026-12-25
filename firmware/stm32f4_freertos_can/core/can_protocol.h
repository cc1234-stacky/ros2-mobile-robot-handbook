#ifndef SMARTCAR_CAN_PROTOCOL_H
#define SMARTCAR_CAN_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SMARTCAR_CAN_ID_CMD_VEL         0x101u
#define SMARTCAR_CAN_ID_SENS_TELEMETRY  0x201u
#define SMARTCAR_CAN_ID_WHEEL_ODOM      0x202u
#define SMARTCAR_CAN_ID_DIAG_HEARTBEAT  0x301u
#define SMARTCAR_CAN_DLC                8u

#define SMARTCAR_CMD_FLAG_ESTOP_CLEAR   (1u << 0)
#define SMARTCAR_CMD_FLAG_ENABLE        (1u << 1)

#define SMARTCAR_FAULT_ESTOP_LATCHED    (1u << 0)
#define SMARTCAR_FAULT_WATCHDOG         (1u << 1)
#define SMARTCAR_FAULT_UNDERVOLTAGE     (1u << 2)
#define SMARTCAR_FAULT_SENSOR_FAULT     (1u << 3)
#define SMARTCAR_FAULT_CAN_ALIVE        (1u << 4)
#define SMARTCAR_FAULT_SENSOR_STOP      (1u << 5)

#define SMARTCAR_LINEAR_MIN_MMPS        (-1000)
#define SMARTCAR_LINEAR_MAX_MMPS        (1000)
#define SMARTCAR_ANGULAR_MIN_MRADPS     (-3000)
#define SMARTCAR_ANGULAR_MAX_MRADPS     (3000)

typedef enum {
    CAN_DECODE_OK = 0,
    CAN_DECODE_ERR_NULL = -1,
    CAN_DECODE_ERR_DLC = -2,
    CAN_DECODE_ERR_CRC = -3,
    CAN_DECODE_ERR_COUNTER = -4
} CanDecodeStatus;

typedef struct {
    int16_t linear_mmps;
    int16_t angular_mradps;
    uint8_t flags;
    uint8_t reserved;
    uint8_t alive_counter; /* 0..15 */
} CanCmdVel;

typedef struct {
    int16_t dist_mm;       /* -1 = invalid / no echo */
    uint8_t ir_mask;       /* 4-bit mask (0..15) */
    uint8_t fault_flags;
    uint16_t vbat_mv;
    uint8_t alive_counter; /* 0..15 */
} CanSensTelemetry;

typedef struct {
    int16_t left_mmps;
    int16_t right_mmps;
    int16_t pwm_l_permille;
    int16_t pwm_r_permille;
} CanWheelOdom;

typedef struct {
    uint8_t fsm_state;
    uint8_t can_tec;
    uint8_t can_rec;
    uint8_t min_stack_words;
    uint16_t free_heap_kb;
    uint16_t uptime_s;
} CanDiagHeartbeat;

typedef struct {
    bool initialized;
    uint8_t last_counter;
} CanAliveTracker;

void smartcar_alive_init(CanAliveTracker *tracker);
bool smartcar_alive_check(CanAliveTracker *tracker, uint8_t counter);

void smartcar_can_pack_cmd_vel(const CanCmdVel *cmd, uint8_t out[8]);
CanDecodeStatus smartcar_can_unpack_cmd_vel(const uint8_t data[8], uint8_t dlc,
                                            CanAliveTracker *tracker, CanCmdVel *out);

void smartcar_can_pack_sens_telemetry(const CanSensTelemetry *sens, uint8_t out[8]);
CanDecodeStatus smartcar_can_unpack_sens_telemetry(const uint8_t data[8], uint8_t dlc,
                                                   CanAliveTracker *tracker, CanSensTelemetry *out);

void smartcar_can_pack_wheel_odom(const CanWheelOdom *odom, uint8_t out[8]);
CanDecodeStatus smartcar_can_unpack_wheel_odom(const uint8_t data[8], uint8_t dlc,
                                               CanWheelOdom *out);

void smartcar_can_pack_diag_heartbeat(const CanDiagHeartbeat *diag, uint8_t out[8]);
CanDecodeStatus smartcar_can_unpack_diag_heartbeat(const uint8_t data[8], uint8_t dlc,
                                                   CanDiagHeartbeat *out);

#ifdef __cplusplus
}
#endif

#endif /* SMARTCAR_CAN_PROTOCOL_H */
