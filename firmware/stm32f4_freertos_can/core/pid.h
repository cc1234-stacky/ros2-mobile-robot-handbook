#ifndef SMARTCAR_PID_H
#define SMARTCAR_PID_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral_limit;
    float output_min;
    float output_max;
    float deriv_alpha; /* 0..1 low-pass filter weight on new derivative */

    float integral;
    float prev_error;
    float prev_deriv;
    int initialized;
} SmartCarPid;

void smartcar_pid_init(SmartCarPid *pid, float kp, float ki, float kd,
                       float integral_limit, float output_min, float output_max,
                       float deriv_alpha);

void smartcar_pid_reset(SmartCarPid *pid);

float smartcar_pid_update(SmartCarPid *pid, float setpoint, float measurement, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* SMARTCAR_PID_H */
