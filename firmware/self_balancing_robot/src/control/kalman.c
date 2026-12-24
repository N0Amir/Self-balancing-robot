#include "kalman.h"
#include "../config.h"

static int bad_f(float x)
{
    return !(x == x) || x > 1e30f || x < -1e30f;
}

void kalman_init(kalman_t *k)
{
    k->q_angle   = KALMAN_Q_ANGLE;
    k->q_bias    = KALMAN_Q_BIAS;
    k->r_measure = KALMAN_R_MEASURE;

    k->angle = 0.0f;
    k->bias  = 0.0f;
    k->rate  = 0.0f;

    k->covariance[0][0] = 0.0f;
    k->covariance[0][1] = 0.0f;
    k->covariance[1][0] = 0.0f;
    k->covariance[1][1] = 0.0f;
}

void kalman_set_angle(kalman_t *k, float angle)       { k->angle = angle; }
void kalman_set_q_angle(kalman_t *k, float q_angle)   { k->q_angle = q_angle; }
void kalman_set_q_bias(kalman_t *k, float q_bias)     { k->q_bias = q_bias; }
void kalman_set_r_measure(kalman_t *k, float r)       { k->r_measure = r; }
float kalman_get_rate(const kalman_t *k)              { return k->rate; }

float kalman_get_angle(kalman_t *k, float acc_angle, float gyro_rate, float dt)
{
    float S, K0, K1, y, p00, p01;

    if (dt <= 0.0f || bad_f(dt) || bad_f(acc_angle) || bad_f(gyro_rate)) {
        return k->angle;
    }

    k->rate   = gyro_rate - k->bias;
    k->angle += dt * k->rate;

    k->covariance[0][0] += dt * (dt * k->covariance[1][1] - k->covariance[0][1] - k->covariance[1][0] + k->q_angle);
    k->covariance[0][1] -= dt * k->covariance[1][1];
    k->covariance[1][0] -= dt * k->covariance[1][1];
    k->covariance[1][1] += k->q_bias * dt;

    S  = k->covariance[0][0] + k->r_measure;
    K0 = k->covariance[0][0] / S;
    K1 = k->covariance[1][0] / S;

    y = acc_angle - k->angle;
    k->angle += K0 * y;
    k->bias  += K1 * y;

    p00 = k->covariance[0][0];
    p01 = k->covariance[0][1];
    k->covariance[0][0] -= K0 * p00;
    k->covariance[0][1] -= K0 * p01;
    k->covariance[1][0] -= K1 * p00;
    k->covariance[1][1] -= K1 * p01;

    if (k->covariance[0][0] < 0.0f) k->covariance[0][0] = 0.0f;
    if (k->covariance[1][1] < 0.0f) k->covariance[1][1] = 0.0f;

    return k->angle;
}
