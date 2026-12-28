#include <Arduino.h>
#include "config.h"
#include "motors.h"

// IMPORTANT (RP2040 Arduino/mbed core): NEVER mix analogWrite and digitalWrite
// on the same pin. Once analogWrite attaches PWM to a pin, digitalWrite calls
// are ignored and the old PWM keeps running (motors "won't stop", reverse
// misbehaves). Therefore every motor pin is driven with analogWrite ONLY:
//   0 = solid LOW, 255 = solid HIGH.

static int clamp255(int v) {
    if (v > 255) return 255;
    if (v < -255) return -255;
    return v;
}

// A4950 truth table per channel:
//   IN1=PWM, IN2=LOW  -> forward at PWM
//   IN1=LOW, IN2=PWM  -> reverse at PWM
//   IN1=LOW, IN2=LOW  -> coast
//   IN1=HIGH,IN2=HIGH -> brake
static void driveChannel(int in1, int in2, int pwm) {
    if (pwm > 0) {
        analogWrite(in1, pwm);
        analogWrite(in2, 0);
    } else if (pwm < 0) {
        analogWrite(in1, 0);
        analogWrite(in2, -pwm);
    } else {
        analogWrite(in1, 255); // brake: both HIGH
        analogWrite(in2, 255);
    }
}

void motorsInit() {
    // Attach PWM to all four pins immediately and hold them LOW (coast)
    analogWrite(LEFT_MOTOR_IN1, 0);
    analogWrite(LEFT_MOTOR_IN2, 0);
    analogWrite(RIGHT_MOTOR_IN1, 0);
    analogWrite(RIGHT_MOTOR_IN2, 0);
}

void setLeftMotor(int pwm) {
    pwm = clamp255(pwm);
#if LEFT_MOTOR_INVERT
    pwm = -pwm;
#endif
    driveChannel(LEFT_MOTOR_IN1, LEFT_MOTOR_IN2, pwm);
}

void setRightMotor(int pwm) {
    pwm = clamp255(pwm);
#if RIGHT_MOTOR_INVERT
    pwm = -pwm;
#endif
    driveChannel(RIGHT_MOTOR_IN1, RIGHT_MOTOR_IN2, pwm);
}

void driveMotors(int leftPwm, int rightPwm) {
    setLeftMotor(leftPwm);
    setRightMotor(rightPwm);
}

void stopMotors() { // active brake
    analogWrite(LEFT_MOTOR_IN1, 255);
    analogWrite(LEFT_MOTOR_IN2, 255);
    analogWrite(RIGHT_MOTOR_IN1, 255);
    analogWrite(RIGHT_MOTOR_IN2, 255);
}

void coastMotors() { // freewheel
    analogWrite(LEFT_MOTOR_IN1, 0);
    analogWrite(LEFT_MOTOR_IN2, 0);
    analogWrite(RIGHT_MOTOR_IN1, 0);
    analogWrite(RIGHT_MOTOR_IN2, 0);
}