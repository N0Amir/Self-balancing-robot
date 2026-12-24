#ifndef PID_H
#define PID_H

#include "../common_types.h"

#ifdef __cplusplus
extern "C" {
#endif

void PID_Init(pid_ctrl_t *pid, float kp, float ki, float kd,
              float integral_max, float out_max);

void PID_Reset(pid_ctrl_t *pid);

float PID_Compute(pid_ctrl_t *pid, float setpoint_deg,
                  float angle_deg, float rate_dps, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* PID_H */
