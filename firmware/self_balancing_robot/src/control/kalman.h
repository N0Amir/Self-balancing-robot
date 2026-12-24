#ifndef KALMAN_H
#define KALMAN_H

#include "../common_types.h"

#ifdef __cplusplus
extern "C" {
#endif

void  kalman_init(kalman_t *k);

void  kalman_set_angle(kalman_t *k, float angle);
void  kalman_set_q_angle(kalman_t *k, float q_angle);
void  kalman_set_q_bias(kalman_t *k, float q_bias);
void  kalman_set_r_measure(kalman_t *k, float r_measure);

float kalman_get_angle(kalman_t *k, float acc_angle, float gyro_rate, float dt);

float kalman_get_rate(const kalman_t *k);

#ifdef __cplusplus
}
#endif

#endif