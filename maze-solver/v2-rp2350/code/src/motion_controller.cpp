#include "motion_controller.h"
#include "config.h"

MotionController::MotionController() {
    // Initial PID values (tune these experimentally)
    straightPID = {0.8f, 0.05f, 0.2f, 0, 0};
    turnPID = {4.0f, 0.1f, 1.0f, 0, 0};
}

void MotionController::begin() {
    encoder_init();
    motor_init();
    imu_init();
    reset_ticks();
}

void MotionController::stop() {
    motor_stop();
}

void MotionController::moveForward(float distance_cm) {
    moveLinear(distance_cm, true);
}

void MotionController::moveBackward(float distance_cm) {
    moveLinear(distance_cm, false);
}

void MotionController::moveLinear(float distance_cm, bool forward) {
    reset_ticks();
    const int32_t target_ticks = distance_cm * TICKS_PER_CM;
    const int base_speed = 150;
    float initial_heading = imu_get_heading();
    straightPID.reset();

    while (abs(get_avg_ticks()) < target_ticks) {
        imu_update();
        float current_heading = imu_get_heading();
        float error = normalizeAngle(current_heading - initial_heading);
        
        if (error > 180) error -= 360;
        
        // PID calculation
        float p = straightPID.kp * error;
        straightPID.integral += straightPID.ki * error;
        straightPID.integral = constrain(straightPID.integral, -200.0f, 200.0f);
        float d = straightPID.kd * (error - straightPID.prev_error);
        straightPID.prev_error = error;
        
        float correction = p + straightPID.integral + d;
        int left_speed = base_speed + correction;
        int right_speed = base_speed - correction;
        
        if (!forward) {
            left_speed = -left_speed;
            right_speed = -right_speed;
        }
        
        motor_set_speed(left_speed, right_speed);
        delay(10);
    }
    motor_stop();
}

void MotionController::turnLeft() {
    turnToAngle(imu_get_heading() - 90.0f);
}

void MotionController::turnRight() {
    turnToAngle(imu_get_heading() + 90.0f);
}

void MotionController::turnToAngle(float target_deg) {
    target_deg = normalizeAngle(target_deg);
    turnPID.reset();
    const float tolerance = 1.0f;
    
    while (true) {
        imu_update();
        float current = imu_get_heading();
        float error = normalizeAngle(target_deg - current);
        
        if (error > 180) error -= 360;
        if (error < -180) error += 360;
        
        if (fabs(error) < tolerance) break;
        
        float p = turnPID.kp * error;
        turnPID.integral += turnPID.ki * error;
        turnPID.integral = constrain(turnPID.integral, -100.0f, 100.0f);
        float d = turnPID.kd * (error - turnPID.prev_error);
        turnPID.prev_error = error;
        
        int speed = constrain((int)abs(p + turnPID.integral + d), 50, 150);
        
        if (error < 0) {
            motor_set_speed(-speed, speed);
        } else {
            motor_set_speed(speed, -speed);
        }
        delay(10);
    }
    motor_stop();
}

float MotionController::normalizeAngle(float angle) {
    while (angle < 0) angle += 360.0f;
    while (angle >= 360) angle -= 360.0f;
    return angle;
}

void MotionController::setPID(float kp, float ki, float kd, bool straight) {
    if (straight) {
        straightPID = {kp, ki, kd, 0, 0};
    } else {
        turnPID = {kp, ki, kd, 0, 0};
    }
}