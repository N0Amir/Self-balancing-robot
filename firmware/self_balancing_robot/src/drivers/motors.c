#include "motors.h"
#include "../config.h"
#include <stddef.h>

#ifndef MOTOR_PWM_CUTOFF
#define MOTOR_PWM_CUTOFF 0
#endif

#ifndef MOTOR_DEADZONE_PWM
#define MOTOR_DEADZONE_PWM 0
#endif

#ifndef MOTOR_L_DEADZONE_PWM
#define MOTOR_L_DEADZONE_PWM MOTOR_DEADZONE_PWM
#endif

#ifndef MOTOR_R_DEADZONE_PWM
#define MOTOR_R_DEADZONE_PWM MOTOR_DEADZONE_PWM
#endif

#ifdef ARDUINO
    #include <Arduino.h>
#else
    #define OUTPUT 1
    #define LOW    0
    #define HIGH   1

    static void pinMode(uint8_t pin, uint8_t mode) { (void)pin; (void)mode; }
    static void digitalWrite(uint8_t pin, uint8_t val) { (void)pin; (void)val; }
    static void analogWrite(uint8_t pin, int val) { (void)pin; (void)val; }
#endif

static int16_t clamp_pwm(int16_t pwm) {
    if (pwm > MOTOR_PWM_MAX) {
        return MOTOR_PWM_MAX;
    }
    if (pwm < -MOTOR_PWM_MAX) {
        return -MOTOR_PWM_MAX;
    }
    return pwm;
}

static void apply_channel(uint8_t pin_in1, uint8_t pin_in2, uint8_t pin_pwm,
                          int16_t raw_pwm, int16_t deadzone, uint8_t invert) {
    int16_t pwm = clamp_pwm(raw_pwm);

    if (invert != 0) {
        pwm = -pwm;
    }

    int16_t magnitude = pwm;
    if (magnitude < 0) {
        magnitude = -magnitude;
    }

    // Ігноруємо слабкі сигнали, щоб мотори не гуділи на місці біля нуля
    if (magnitude <= MOTOR_PWM_CUTOFF) {
        digitalWrite(pin_in1, LOW);
        digitalWrite(pin_in2, LOW);
        analogWrite(pin_pwm, 0);
        return;
    }

    magnitude += deadzone;
    if (magnitude < 0) {
        magnitude = 0;
    }
    if (magnitude > MOTOR_PWM_MAX) {
        magnitude = MOTOR_PWM_MAX;
    }

    if (pwm > 0) {
        digitalWrite(pin_in1, HIGH);
        digitalWrite(pin_in2, LOW);
    } else {
        digitalWrite(pin_in1, LOW);
        digitalWrite(pin_in2, HIGH);
    }

    analogWrite(pin_pwm, (uint8_t)magnitude);
}

status_t Motors_Init(void) {
    pinMode(PIN_MOTOR_L_IN1, OUTPUT);
    pinMode(PIN_MOTOR_L_IN2, OUTPUT);
    pinMode(PIN_MOTOR_L_PWM, OUTPUT);

    pinMode(PIN_MOTOR_R_IN1, OUTPUT);
    pinMode(PIN_MOTOR_R_IN2, OUTPUT);
    pinMode(PIN_MOTOR_R_PWM, OUTPUT);

#ifdef ARDUINO
    // Встановлюємо частоту ШІМ ~3.92 кГц на D9 (Timer1) та D3 (Timer2)
    TCCR1B = (TCCR1B & 0xF8) | 0x02;
    TCCR2B = (TCCR2B & 0xF8) | 0x02;
#endif

    Motors_Stop();
    return STATUS_OK;
}

status_t Motors_Apply(const motor_cmd_t *cmd) {
    if (cmd == NULL) {
        return STATUS_INVALID_ARG;
    }

    float l_trim = (cmd->left_pwm >= 0) ? MOTOR_L_TRIM_FWD : MOTOR_L_TRIM_REV;
    float r_trim = (cmd->right_pwm >= 0) ? MOTOR_R_TRIM_FWD : MOTOR_R_TRIM_REV;

    apply_channel(PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, PIN_MOTOR_L_PWM,
                  (int16_t)(cmd->left_pwm * l_trim), MOTOR_L_DEADZONE_PWM, MOTOR_L_INVERT);

    apply_channel(PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, PIN_MOTOR_R_PWM,
                  (int16_t)(cmd->right_pwm * r_trim), MOTOR_R_DEADZONE_PWM, MOTOR_R_INVERT);

    return STATUS_OK;
}

void Motors_Stop(void) {
    apply_channel(PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, PIN_MOTOR_L_PWM, 0, 0, 0);
    apply_channel(PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, PIN_MOTOR_R_PWM, 0, 0, 0);
}