#include <math.h>
#include <stddef.h>
#include "pid.h"

#define D_RATE_FILTER_ALPHA    1.0f   /* 1.0f = без затримки; якщо з'явиться дзижчання — 0.7f–0.8f */
#define RETURN_KD_MULT         1.0f
#define RETURN_RATE_THRESH_DPS 30.0f

static float d_rate_filt = 0.0f;

static float clamp_f(float val, float min_val, float max_val) {
    if (val > max_val) return max_val;
    if (val < min_val) return min_val;
    return val;
}

void PID_Init(pid_ctrl_t *pid, float kp, float ki, float kd,
              float integral_max, float out_max) {
    if (pid == NULL) return;

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral_max = integral_max;
    pid->out_max = out_max;
    pid->integral = 0.0f;
    d_rate_filt = 0.0f;
}

void PID_Reset(pid_ctrl_t *pid) {
    if (pid == NULL) return;
    pid->integral = 0.0f;
    d_rate_filt = 0.0f;
}

float PID_Compute(pid_ctrl_t *pid, float setpoint_deg,
                  float angle_deg, float rate_dps, float dt_s) {
    if (pid == NULL || dt_s <= 0.0f) {
        return 0.0f;
    }

    float error = angle_deg - setpoint_deg;
    float p_term = clamp_f(pid->kp * error, -pid->out_max, pid->out_max);

    pid->integral += pid->ki * error * dt_s;
    pid->integral = clamp_f(pid->integral, -pid->integral_max, pid->integral_max);

    if (D_RATE_FILTER_ALPHA >= 1.0f) {
        d_rate_filt = rate_dps;
    } else {
        d_rate_filt += D_RATE_FILTER_ALPHA * (rate_dps - d_rate_filt);
    }

    float kd_eff = pid->kd;
    if ((error * d_rate_filt) < 0.0f && fabsf(d_rate_filt) > RETURN_RATE_THRESH_DPS) {
        kd_eff = pid->kd * RETURN_KD_MULT;
    }

    float d_term = kd_eff * d_rate_filt;

    float output = p_term + pid->integral + d_term;
    return clamp_f(output, -pid->out_max, pid->out_max);
}