/*
 * motors.h — A4950 dual motor driver interface.
 *
 * Sign convention: positive = robot-forward for BOTH motors.
 * Wiring polarity is corrected in software via LEFT/RIGHT_MOTOR_INVERT
 * in config.h, so the rest of the codebase never worries about it.
 */

#ifndef MOTORS_H_
#define MOTORS_H_

void motorsInit();

// pwm range: -255 (full reverse) .. 0 .. +255 (full forward)
void setLeftMotor(int pwm);
void setRightMotor(int pwm);
void driveMotors(int leftPwm, int rightPwm);

void stopMotors();   // active brake (both inputs high)
void coastMotors();  // freewheel (both inputs low)

#endif /* MOTORS_H_ */