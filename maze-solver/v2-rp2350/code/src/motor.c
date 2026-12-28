#include <Arduino.h>
#include "motor.h"
#include "config.h"

// === Clamp PWM speed value to range [0, 255] ===
static inline int clamp_pwm(int val) {
    if (val < 0) return 0;
    if (val > 255) return 255;
    return val;
}

void motor_init() {
    // Setup motor driver GPIO pins
    pinMode(LEFT_MOTOR_IN1, OUTPUT);
    pinMode(LEFT_MOTOR_IN2, OUTPUT);
    pinMode(RIGHT_MOTOR_IN1, OUTPUT);
    pinMode(RIGHT_MOTOR_IN2, OUTPUT);

    // Initial motor stop
    motor_stop();
}

// Sets signed motor speed: -255 (full reverse) to +255 (full forward)
void motor_set_speed(int left, int right) {
    // Invert motor direction in software if configured in config.h
#if defined(INVERT_LEFT_MOTOR) && INVERT_LEFT_MOTOR
    left = -left;
#endif
#if defined(INVERT_RIGHT_MOTOR) && INVERT_RIGHT_MOTOR
    right = -right;
#endif

    // Left Motor Direction & PWM
    if (left >= 0) {
        digitalWrite(LEFT_MOTOR_IN2, LOW);
        analogWrite(LEFT_MOTOR_IN1, clamp_pwm(left));
    } else {
        digitalWrite(LEFT_MOTOR_IN2, HIGH);
        analogWrite(LEFT_MOTOR_IN1, clamp_pwm(255 + left)); // Inverse PWM drive mode
    }

    // Right Motor Direction & PWM
    if (right >= 0) {
        digitalWrite(RIGHT_MOTOR_IN2, LOW);
        analogWrite(RIGHT_MOTOR_IN1, clamp_pwm(right));
    } else {
        digitalWrite(RIGHT_MOTOR_IN2, HIGH);
        analogWrite(RIGHT_MOTOR_IN1, clamp_pwm(255 + right)); // Inverse PWM drive mode
    }
}

void motor_stop() {
    analogWrite(LEFT_MOTOR_IN1, 0);
    analogWrite(RIGHT_MOTOR_IN1, 0);
    digitalWrite(LEFT_MOTOR_IN1, LOW);
    digitalWrite(LEFT_MOTOR_IN2, LOW);
    digitalWrite(RIGHT_MOTOR_IN1, LOW);
    digitalWrite(RIGHT_MOTOR_IN2, LOW);
}

// === Smooth Acceleration / Speed Ramping ===
void motor_set_speed_ramp(int left_target, int right_target, int ramp_step, int delay_ms) {
    static int left_current = 0;
    static int right_current = 0;

    while (left_current != left_target || right_current != right_target) {
        if (left_current < left_target) left_current += ramp_step;
        else if (left_current > left_target) left_current -= ramp_step;

        if (right_current < right_target) right_current += ramp_step;
        else if (right_current > right_target) right_current -= ramp_step;

        motor_set_speed(left_current, right_current);
        delay(delay_ms);
    }
}
