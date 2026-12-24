#include <cmath>
#include <gtest/gtest.h>

#include "config.h"
#include "control/kalman.h"

class KalmanTest : public ::testing::Test {
protected:
    kalman_t k{};

    void SetUp() override {
        kalman_init(&k);
    }
};

TEST_F(KalmanTest, InitSetsDefaultsAndZeroState) {
    EXPECT_FLOAT_EQ(k.q_angle, KALMAN_Q_ANGLE);
    EXPECT_FLOAT_EQ(k.q_bias, KALMAN_Q_BIAS);
    EXPECT_FLOAT_EQ(k.r_measure, KALMAN_R_MEASURE);

    EXPECT_FLOAT_EQ(k.angle, 0.0f);
    EXPECT_FLOAT_EQ(k.bias, 0.0f);
    EXPECT_FLOAT_EQ(k.rate, 0.0f);
    EXPECT_FLOAT_EQ(kalman_get_rate(&k), 0.0f);

    EXPECT_FLOAT_EQ(k.covariance[0][0], 0.0f);
    EXPECT_FLOAT_EQ(k.covariance[0][1], 0.0f);
    EXPECT_FLOAT_EQ(k.covariance[1][0], 0.0f);
    EXPECT_FLOAT_EQ(k.covariance[1][1], 0.0f);
}

TEST_F(KalmanTest, SettersUpdateParameters) {
    kalman_set_angle(&k, 12.5f);
    kalman_set_q_angle(&k, 0.002f);
    kalman_set_q_bias(&k, 0.004f);
    kalman_set_r_measure(&k, 0.5f);

    EXPECT_FLOAT_EQ(k.angle, 12.5f);
    EXPECT_FLOAT_EQ(k.q_angle, 0.002f);
    EXPECT_FLOAT_EQ(k.q_bias, 0.004f);
    EXPECT_FLOAT_EQ(k.r_measure, 0.5f);
}

TEST_F(KalmanTest, SingleStepMatchesPredictAndUpdateFormula) {
    const float acc_angle = 10.0f;
    const float gyro_rate = 20.0f;
    const float dt = 0.003f;

    const float angle_pred = dt * gyro_rate;
    const float p00_pred = dt * k.q_angle;
    const float p11_pred = dt * k.q_bias;
    const float S = p00_pred + k.r_measure;
    const float K0 = p00_pred / S;
    const float expected_angle = angle_pred + K0 * (acc_angle - angle_pred);
    const float expected_p00 = p00_pred - K0 * p00_pred;

    const float result = kalman_get_angle(&k, acc_angle, gyro_rate, dt);

    EXPECT_FLOAT_EQ(result, k.angle);
    EXPECT_NEAR(result, expected_angle, 1e-6f);
    EXPECT_FLOAT_EQ(kalman_get_rate(&k), gyro_rate);
    EXPECT_FLOAT_EQ(k.bias, 0.0f);  // На першому кроці P[1][0] == 0, тому K1 == 0
    EXPECT_NEAR(k.covariance[0][0], expected_p00, 1e-8f);
    EXPECT_NEAR(k.covariance[1][1], p11_pred, 1e-8f);
}

TEST_F(KalmanTest, RejectsInvalidDtAndPreservesState) {
    kalman_set_angle(&k, 7.25f);
    const float prev_bias = k.bias;
    const float prev_p00 = k.covariance[0][0];

    const float bad_dts[] = {0.0f, -0.003f, NAN, INFINITY, -INFINITY, 1e31f, -1e31f};
    for (float dt : bad_dts) {
        const float result = kalman_get_angle(&k, 20.0f, 5.0f, dt);
        EXPECT_FLOAT_EQ(result, 7.25f);
        EXPECT_FLOAT_EQ(k.angle, 7.25f);
        EXPECT_FLOAT_EQ(k.bias, prev_bias);
        EXPECT_FLOAT_EQ(k.covariance[0][0], prev_p00);
    }
}

TEST_F(KalmanTest, RejectsInvalidSensorInputsAndPreservesState) {
    kalman_set_angle(&k, -4.5f);
    kalman_get_angle(&k, -4.5f, 1.0f, 0.003f);

    const float prev_angle = k.angle;
    const float prev_bias = k.bias;
    const float prev_rate = k.rate;
    const float prev_p00 = k.covariance[0][0];
    const float prev_p11 = k.covariance[1][1];

    const float bad_vals[] = {NAN, INFINITY, -INFINITY, 1e31f, -1e31f};
    for (float val : bad_vals) {
        EXPECT_FLOAT_EQ(kalman_get_angle(&k, val, 1.0f, 0.003f), prev_angle);
        EXPECT_FLOAT_EQ(kalman_get_angle(&k, -4.5f, val, 0.003f), prev_angle);

        EXPECT_FLOAT_EQ(k.angle, prev_angle);
        EXPECT_FLOAT_EQ(k.bias, prev_bias);
        EXPECT_FLOAT_EQ(k.rate, prev_rate);
        EXPECT_FLOAT_EQ(k.covariance[0][0], prev_p00);
        EXPECT_FLOAT_EQ(k.covariance[1][1], prev_p11);
    }
}

TEST_F(KalmanTest, ConvergesToConstantAccelAngle) {
    kalman_set_q_angle(&k, 0.001f);
    kalman_set_q_bias(&k, 0.003f);
    kalman_set_r_measure(&k, 0.30f);

    const float target_deg = 15.0f;
    const float dt = 0.003f;
    float angle = 0.0f;

    for (int i = 0; i < 5000; ++i) {
        angle = kalman_get_angle(&k, target_deg, 0.0f, dt);
    }

    EXPECT_TRUE(std::isfinite(angle));
    EXPECT_NEAR(angle, target_deg, 0.1f);
    EXPECT_NEAR(k.bias, 0.0f, 0.1f);
}

TEST_F(KalmanTest, EstimatesConstantGyroBias) {
    kalman_set_q_angle(&k, 0.001f);
    kalman_set_q_bias(&k, 0.003f);
    kalman_set_r_measure(&k, 0.30f);

    const float true_bias_dps = 5.0f;
    const float dt = 0.003f;
    float angle = 0.0f;

    for (int i = 0; i < 5000; ++i) {
        angle = kalman_get_angle(&k, 0.0f, true_bias_dps, dt);
    }

    EXPECT_NEAR(k.bias, true_bias_dps, 0.1f);
    EXPECT_NEAR(angle, 0.0f, 0.1f);
    EXPECT_NEAR(kalman_get_rate(&k), 0.0f, 0.1f);
    EXPECT_GE(k.covariance[0][0], 0.0f);
    EXPECT_GE(k.covariance[1][1], 0.0f);
}

TEST_F(KalmanTest, TracksMovingAngleWithBiasedGyro) {
    kalman_set_q_angle(&k, 0.001f);
    kalman_set_q_bias(&k, 0.003f);
    kalman_set_r_measure(&k, 0.30f);

    const float dt = 0.005f;
    const float omega = 1.0f;
    const float amp_deg = 10.0f;
    const float bias_dps = 2.0f;

    float est = 0.0f;
    float true_angle = 0.0f;

    for (int i = 1; i <= 2000; ++i) {
        const float t = static_cast<float>(i) * dt;
        true_angle = amp_deg * std::sinf(omega * t);
        const float true_rate = amp_deg * omega * std::cosf(omega * t);
        est = kalman_get_angle(&k, true_angle, true_rate + bias_dps, dt);
        ASSERT_GE(k.covariance[0][0], 0.0f);
        ASSERT_GE(k.covariance[1][1], 0.0f);
    }

    EXPECT_NEAR(est, true_angle, 0.5f);
    EXPECT_NEAR(k.bias, bias_dps, 0.2f);
}

TEST_F(KalmanTest, CovarianceDiagonalStaysNonNegative) {
    kalman_set_q_angle(&k, 0.001f);
    kalman_set_q_bias(&k, 0.003f);
    kalman_set_r_measure(&k, 1e-4f);

    for (int i = 0; i < 1000; ++i) {
        const float angle = kalman_get_angle(&k, 1.0f, 3.0f, 0.02f);
        ASSERT_TRUE(std::isfinite(angle));
        ASSERT_GE(k.covariance[0][0], 0.0f);
        ASSERT_GE(k.covariance[1][1], 0.0f);
    }
}