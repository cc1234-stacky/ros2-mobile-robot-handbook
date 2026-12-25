#ifndef SMARTCAR_SAFETY_FSM_H
#define SMARTCAR_SAFETY_FSM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SMARTCAR_WHEEL_BASE_M           0.145f
#define SMARTCAR_MAX_WHEEL_SPEED_MPS    0.45f
#define SMARTCAR_CMD_WATCHDOG_MS        500u

#define SMARTCAR_ESTOP_TRIP_MM          180
#define SMARTCAR_ESTOP_CLEAR_MM         220
#define SMARTCAR_ESTOP_CLEAR_SAMPLES    3u

#define SMARTCAR_INVALID_CREEP_SAMPLES  3u
#define SMARTCAR_INVALID_STOP_SAMPLES   20u
#define SMARTCAR_INVALID_CREEP_MPS      0.08f

#define SMARTCAR_ECHO_MIN_US            100u
#define SMARTCAR_ECHO_MAX_RANGE_US      25000u
#define SMARTCAR_ECHO_OOR_MAX_US        42000u
#define SMARTCAR_ECHO_OOR_DIST_MM       4000

#define SMARTCAR_VBAT_TRIP_MV           6600u
#define SMARTCAR_VBAT_CLEAR_MV          7000u
#define SMARTCAR_VBAT_CLEAR_SAMPLES     5u

#define SMARTCAR_MEDIAN_WIN             5u

typedef enum {
    FSM_INIT = 0,
    FSM_READY = 1,
    FSM_CREEP = 2,
    FSM_ESTOP = 3,
    FSM_UNDERVOLTAGE = 4,
    FSM_WATCHDOG = 5,
    FSM_SENSOR_STOP = 6
} SmartCarFsmState;

typedef struct {
    int16_t buf[SMARTCAR_MEDIAN_WIN];
    uint8_t count;
    uint8_t head;
} MedianFilter5;

typedef struct {
    SmartCarFsmState state;
    MedianFilter5 range_filter;
    int16_t last_raw_dist_mm;
    int16_t filtered_dist_mm;
    uint8_t invalid_streak;
    uint8_t estop_clear_count;
    uint8_t vbat_clear_count;
    bool estop_latched;
    bool undervoltage_latched;
    bool watchdog_timed_out;
    bool sensor_fault;
    bool can_alive_fault;
    bool cmd_received;
    bool cmd_enabled;
    uint32_t last_cmd_ms;
    float cmd_linear_mps;
    float cmd_angular_radps;
    uint16_t last_vbat_mv;
    uint8_t fault_flags;
} SmartCarSafetyFsm;

typedef struct {
    float left_mps;
    float right_mps;
    SmartCarFsmState state;
    uint8_t fault_flags;
    int16_t filtered_dist_mm;
} SmartCarSafetyOutput;

void smartcar_safety_init(SmartCarSafetyFsm *fsm, uint32_t now_ms);

void smartcar_safety_update_range(SmartCarSafetyFsm *fsm, int16_t raw_dist_mm);
void smartcar_safety_update_vbat(SmartCarSafetyFsm *fsm, uint16_t vbat_mv);
void smartcar_safety_set_command(SmartCarSafetyFsm *fsm, float linear_mps,
                                 float angular_radps, uint32_t now_ms);
void smartcar_safety_set_command_with_flags(SmartCarSafetyFsm *fsm, float linear_mps,
                                            float angular_radps, uint8_t flags,
                                            uint32_t now_ms);
void smartcar_safety_set_alive_fault(SmartCarSafetyFsm *fsm, bool fault);

void smartcar_safety_step(SmartCarSafetyFsm *fsm, uint32_t now_ms,
                          SmartCarSafetyOutput *out);

void smartcar_diff_drive_ik(float linear_mps, float angular_radps,
                            float *left_mps, float *right_mps);

int16_t smartcar_ultrasonic_pulse_to_mm(uint32_t pulse_us, bool echo_received);

#ifdef __cplusplus
}
#endif

#endif /* SMARTCAR_SAFETY_FSM_H */
