#include "pid.h"

#include <stddef.h>

static float clamp_f(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

void smartcar_pid_init(SmartCarPid *pid, float kp, float ki, float kd,
                       float integral_limit, float output_min, float output_max,
                       float deriv_alpha) {
    if (pid == NULL) {
        return;
    }
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral_limit = (integral_limit >= 0.0f) ? integral_limit : -integral_limit;
    pid->output_min = output_min;
    pid->output_max = output_max;
    pid->deriv_alpha = clamp_f(deriv_alpha, 0.0f, 1.0f);
    smartcar_pid_reset(pid);
}

void smartcar_pid_reset(SmartCarPid *pid) {
    if (pid == NULL) {
        return;
    }
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_deriv = 0.0f;
    pid->initialized = 0;
}

float smartcar_pid_update(SmartCarPid *pid, float setpoint, float measurement, float dt_s) {
    float error;
    float candidate_integral;
    float raw_deriv;
    float filtered_deriv;
    float unclamped;
    float output;

    if (pid == NULL || dt_s <= 0.0f) {
        return 0.0f;
    }

    error = setpoint - measurement;

    if (!pid->initialized) {
        raw_deriv = 0.0f;
        pid->initialized = 1;
    } else {
        raw_deriv = (error - pid->prev_error) / dt_s;
    }
    filtered_deriv = pid->deriv_alpha * raw_deriv + (1.0f - pid->deriv_alpha) * pid->prev_deriv;

    /* Conditional integration anti-windup: clamp integral and skip growing it if saturated in same direction. */
    candidate_integral = clamp_f(pid->integral + error * dt_s,
                                 -pid->integral_limit, pid->integral_limit);
    unclamped = pid->kp * error + pid->ki * candidate_integral + pid->kd * filtered_deriv;

    if ((unclamped > pid->output_max && error > 0.0f) ||
        (unclamped < pid->output_min && error < 0.0f)) {
        output = clamp_f(pid->kp * error + pid->ki * pid->integral + pid->kd * filtered_deriv,
                         pid->output_min, pid->output_max);
    } else {
        pid->integral = candidate_integral;
        output = clamp_f(unclamped, pid->output_min, pid->output_max);
    }

    pid->prev_error = error;
    pid->prev_deriv = filtered_deriv;
    return output;
}
