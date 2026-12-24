#include <gtest/gtest.h>

#include "control/pid.h"

class PidTest : public ::testing::Test {
protected:
    pid_ctrl_t pid{};

    void SetUp() override {
        PID_Init(&pid, 45.0f, 10.0f, 0.4f, 130.0f, 245.0f);
    }
};

TEST(PidSafetyTest, InitSetsParametersAndClearsIntegral) {
    pid_ctrl_t local;  // Навмисно не ініціалізовано, щоб Valgrind перевірив читання
    PID_Init(&local, 45.0f, 2.5f, 0.4f, 130.0f, 245.0f);

    EXPECT_FLOAT_EQ(local.kp, 45.0f);
    EXPECT_FLOAT_EQ(local.ki, 2.5f);
    EXPECT_FLOAT_EQ(local.kd, 0.4f);
    EXPECT_FLOAT_EQ(local.integral_max, 130.0f);
    EXPECT_FLOAT_EQ(local.out_max, 245.0f);
    EXPECT_FLOAT_EQ(local.integral, 0.0f);
}

TEST_F(PidTest, HandlesNullPointerAndNonPositiveDt) {
    PID_Init(nullptr, 1.0f, 1.0f, 1.0f, 10.0f, 10.0f);
    PID_Reset(nullptr);

    EXPECT_FLOAT_EQ(PID_Compute(nullptr, 0.0f, 5.0f, 1.0f, 0.003f), 0.0f);
    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, 5.0f, 1.0f, 0.0f), 0.0f);
    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, 5.0f, 1.0f, -0.003f), 0.0f);
    EXPECT_FLOAT_EQ(pid.integral, 0.0f);
}

TEST_F(PidTest, ProportionalTermMatchesErrorAndSign) {
    PID_Init(&pid, 10.0f, 0.0f, 0.0f, 100.0f, 245.0f);

    EXPECT_FLOAT_EQ(PID_Compute(&pid, 1.6f, 4.6f, 0.0f, 0.003f), 30.0f);
    EXPECT_FLOAT_EQ(PID_Compute(&pid, 1.6f, -1.4f, 0.0f, 0.003f), -30.0f);
    EXPECT_FLOAT_EQ(PID_Compute(&pid, 1.6f, 1.6f, 0.0f, 0.003f), 0.0f);
}

TEST_F(PidTest, DerivativeTermUsesGyroRate) {
    PID_Init(&pid, 0.0f, 0.0f, 0.4f, 100.0f, 245.0f);

    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, 0.0f, 50.0f, 0.003f), 20.0f);
    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, 0.0f, -25.0f, 0.003f), -10.0f);
    // Швидке повернення до уставки (|rate| > 30 dps, error * rate < 0)
    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, 2.0f, -40.0f, 0.003f), -16.0f);
}

TEST_F(PidTest, IntegralAccumulatesAndDecreasesOnErrorFlip) {
    PID_Init(&pid, 0.0f, 10.0f, 0.0f, 100.0f, 245.0f);

    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, 2.0f, 0.0f, 0.5f), 10.0f);
    EXPECT_FLOAT_EQ(pid.integral, 10.0f);

    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, 2.0f, 0.0f, 0.5f), 20.0f);
    EXPECT_FLOAT_EQ(pid.integral, 20.0f);

    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, -1.0f, 0.0f, 0.5f), 15.0f);
    EXPECT_FLOAT_EQ(pid.integral, 15.0f);
}

TEST_F(PidTest, IntegralIsClampedToSymmetricLimits) {
    PID_Init(&pid, 0.0f, 10.0f, 0.0f, 50.0f, 245.0f);

    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, 10.0f, 0.0f, 1.0f), 50.0f);
    EXPECT_FLOAT_EQ(pid.integral, 50.0f);

    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, -10.0f, 0.0f, 1.0f), -50.0f);
    EXPECT_FLOAT_EQ(pid.integral, -50.0f);

    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, -10.0f, 0.0f, 1.0f), -50.0f);
    EXPECT_FLOAT_EQ(pid.integral, -50.0f);
}

TEST_F(PidTest, CombinedOutputAndSaturationLimits) {
    PID_Init(&pid, 45.0f, 10.0f, 0.4f, 130.0f, 245.0f);

    // P = 45*2 = 90, I = 10*2*0.1 = 2, D = 0.4*50 = 20 -> 112
    EXPECT_FLOAT_EQ(PID_Compute(&pid, 1.6f, 3.6f, 50.0f, 0.1f), 112.0f);
    EXPECT_FLOAT_EQ(PID_Compute(&pid, 1.6f, 11.6f, 50.0f, 0.1f), 245.0f);
    EXPECT_FLOAT_EQ(PID_Compute(&pid, 1.6f, -8.4f, -50.0f, 0.1f), -245.0f);
}

TEST_F(PidTest, PreClampedPTermCombinesWithOpposingDerivative) {
    PID_Init(&pid, 45.0f, 0.0f, 0.5f, 130.0f, 245.0f);

    // p_term = clamp(450) = 245, d_term = -50 -> 195
    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, 10.0f, -100.0f, 0.003f), 195.0f);
}

TEST_F(PidTest, ResetClearsIntegralWithoutChangingGains) {
    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, 2.0f, 10.0f, 0.5f), 104.0f);  // 90 + 10 + 4
    EXPECT_FLOAT_EQ(pid.integral, 10.0f);

    PID_Reset(&pid);

    EXPECT_FLOAT_EQ(pid.integral, 0.0f);
    EXPECT_FLOAT_EQ(pid.kp, 45.0f);
    EXPECT_FLOAT_EQ(pid.ki, 10.0f);
    EXPECT_FLOAT_EQ(pid.kd, 0.4f);
    EXPECT_FLOAT_EQ(pid.integral_max, 130.0f);
    EXPECT_FLOAT_EQ(pid.out_max, 245.0f);
    EXPECT_FLOAT_EQ(PID_Compute(&pid, 0.0f, 0.0f, 0.0f, 0.003f), 0.0f);
}