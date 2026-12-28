// =====================================================================
// motion.cpp — Phase 2: PID straight-line motion.
//
// IMU: MPU6050 *or* MPU6500 at address 0x68, driven via raw I2C
// registers. (The Adafruit_MPU6050 library rejects the MPU6500 because
// its WHO_AM_I chip ID is 0x70, not 0x68 — the registers we need are
// identical on both chips, so we talk to the chip directly.)
//
// Heading control: PD controller on heading error.
//   - Primary source: gyro Z (yaw), bias-calibrated at startup.
//   - Fallback (USE_GYRO 0 or IMU missing): encoder tick difference.
// Speed control: trapezoidal profile — ramp up over ACCEL_TICKS,
//   cruise at BASE_PWM, ramp down over the last DECEL_TICKS.
//
// Sign conventions:
//   yaw > 0  = robot veered LEFT (CCW)  -> steer right (left wheel faster)
// =====================================================================

#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "motors.h"
#include "encoders.h"
#include "motion.h"
#include "settings.h" // runtime-tunable ticksPerCell / basePwm (no reflash at venue)
#include <mbed.h> // mbed::Watchdog (freeze/runaway protection)

#define IMU_ADDR        0x68

// ---- IMU registers (identical on MPU6050 and MPU6500) ----
#define REG_CONFIG      0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_GYRO_ZOUT_H 0x47
#define REG_PWR_MGMT_1  0x6B
#define REG_WHO_AM_I    0x75

static bool gyroOk = false;
static float gyroBiasZ = 0.0f; // deg/s
static float yawDeg = 0.0f;
static unsigned long lastYawMicros = 0;

float motionKp = PID_KP_STRAIGHT;
float motionKd = PID_KD_STRAIGHT;
float turnKd = TURN_KD;
extern float turnKd;
static bool imuWrite(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

static bool imuRead(uint8_t reg, uint8_t* buf, uint8_t len) {
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)IMU_ADDR, (size_t)len) < (size_t)len) return false;
    for (uint8_t i = 0; i < len; i++) buf[i] = (uint8_t)Wire.read();
    return true;
}

// Gyro Z rate in deg/s. ±500 dps range -> 65.5 LSB per deg/s.
static float readGyroZDps() {
    uint8_t b[2];
    if (!imuRead(REG_GYRO_ZOUT_H, b, 2)) return 0.0f;
    int16_t raw = (int16_t)(((uint16_t)b[0] << 8) | (uint16_t)b[1]);
    return (float)raw / 65.5f;
}

bool motionInit() {
    gyroOk = false;

    // Is anything answering at 0x68?
    Wire.beginTransmission(IMU_ADDR);
    if (Wire.endTransmission() != 0) return false;

    // Chip ID (informational only): 0x68 = MPU6050, 0x70 = MPU6500,
    // 0x71/0x73 = MPU9250/9255. All share the registers we use.
    uint8_t who = 0;
    imuRead(REG_WHO_AM_I, &who, 1);
    (void)who;

    bool ok = imuWrite(REG_PWR_MGMT_1, 0x01); // wake up, PLL clock source
    delay(50);
    ok = imuWrite(REG_GYRO_CONFIG, 0x08) && ok; // ±500 deg/s
    ok = imuWrite(REG_CONFIG, 0x02) && ok;      // low-pass filter ~92 Hz
    delay(50);

    gyroOk = ok;
    if (gyroOk) gyroCalibrate();
    return gyroOk;
}

bool gyroAvailable() {
    return gyroOk;
}

void gyroCalibrate() {
    if (!gyroOk) return;
    float sum = 0.0f;
    for (int i = 0; i < GYRO_CALIB_SAMPLES; i++) {
        watchdogKick();
        sum += readGyroZDps();
        delay(2);
    }
    gyroBiasZ = sum / (float)GYRO_CALIB_SAMPLES;
}

void resetYaw() {
    yawDeg = 0.0f;
    lastYawMicros = micros();
}

void updateYaw() {
    if (!gyroOk) return;
    float rateDeg = readGyroZDps() - gyroBiasZ;
    unsigned long now = micros();
    float dt = (now - lastYawMicros) * 1e-6f;
    lastYawMicros = now;
#if GYRO_INVERT
    rateDeg = -rateDeg;
#endif
    yawDeg += rateDeg * dt;
}

float gyroYaw() {
    return yawDeg;
}
// Turn rate in deg/s, bias-corrected and sign-matched to gyroYaw().
// updateYaw() integrates exactly this value, so the two always agree.
float gyroRate() {
    if (!gyroOk) return 0.0f;
    float r = readGyroZDps() - gyroBiasZ;
#if GYRO_INVERT
    r = -r;
#endif
    return r;
}

// Heading error in degrees. Positive = veered LEFT (CCW) -> steer right.
static float headingErrorDeg(int32_t l, int32_t r) {
#if USE_GYRO
    if (gyroOk) return yawDeg;
#endif
    // Encoder fallback: right wheel traveled farther = veered left.
    float diffMm = (float)(r - l) / TICKS_PER_MM;
    return (diffMm / WHEELBASE_MM) * 57.29578f;
}

void driveStraightTicks(int32_t targetTicks) {
    if (targetTicks <= 0) return;
    resetEncoders();
    resetYaw();

    // Safety: worst-case time budget (~8ms per mm + 1.5s margin).
    unsigned long tStart = millis();
    unsigned long timeoutMs = 1500UL + (unsigned long)((float)targetTicks / TICKS_PER_MM * 8.0f);

    float prevErr = 0.0f;
    unsigned long prevT = micros();

    while (true) {
        watchdogKick(); // freeze protection
        int32_t l = leftTicks();
        int32_t r = rightTicks();
        int32_t avg = (l + r) / 2;
        int32_t remaining = targetTicks - avg;
        if (remaining <= 0) break;

        // ---- Safety guards: a faulty encoder must never cause a runaway ----
        if (millis() - tStart > timeoutMs) break; // taking far too long -> abort
        if (avg < -200) break; // counting BACKWARD while driving forward -> sign fault, abort

        // ---- Trapezoidal speed profile ----
        int cruise = settings.basePwm; // runtime-tunable cruise PWM
        int pwm = cruise;
        if (avg < ACCEL_TICKS) {
            int ramp = MIN_PWM + (int)((float)(cruise - MIN_PWM) * (float)avg / (float)ACCEL_TICKS);
            if (ramp < pwm) pwm = ramp;
        }
        if (remaining < DECEL_TICKS) {
            int ramp = MIN_PWM + (int)((float)(cruise - MIN_PWM) * (float)remaining / (float)DECEL_TICKS);
            if (ramp < pwm) pwm = ramp;
        }
        if (pwm < MIN_PWM) pwm = MIN_PWM; // never negative, never below stiction

        // ---- Heading hold (PD) ----
        updateYaw();
        float err = headingErrorDeg(l, r);
        unsigned long now = micros();
        float dt = (now - prevT) * 1e-6f;
        prevT = now;
        float derr = (dt > 1e-4f) ? (err - prevErr) / dt : 0.0f;
        prevErr = err;

        int corr = (int)(motionKp * err + motionKd * derr);
        if (corr > MAX_CORR_PWM) corr = MAX_CORR_PWM;   // cap steering authority so a bad
        if (corr < -MAX_CORR_PWM) corr = -MAX_CORR_PWM; // heading signal can't cause a spin

        driveMotors(pwm + corr, pwm - corr);
        delay(2); // ~400-500 Hz control loop
    }

    stopMotors();
    delay(60); // settle before the caller reads encoders/yaw
}

void driveStraightCells(int cells) {
    // Uses the RUNTIME cell length, so it can be corrected at the venue from
    // the button menu without reflashing.
    driveStraightTicks((int32_t)cells * settings.ticksPerCell);
}

// ==================== PHASE 3: IN-PLACE TURNS ====================

float turnKp = TURN_KP;

// Turn in place by 'deg' degrees. Positive = LEFT (CCW), negative = RIGHT (CW).
// Pure gyro P-control; returns false without moving if the gyro is unavailable.
bool turnDegrees(float deg) {
    if (!gyroOk) return false;
    resetYaw();
    unsigned long tStart = millis();
    unsigned long inBandSince = 0;
    while (true) {
        watchdogKick(); // freeze protection
        updateYaw();
        float err = deg - yawDeg;
        float aerr = (err < 0.0f) ? -err : err;
        if (aerr <= TURN_TOLERANCE_DEG) {
            stopMotors();
            if (inBandSince == 0) inBandSince = millis();
            else if (millis() - inBandSince >= TURN_SETTLE_MS) break; // settled
        } else {
            inBandSince = 0;

            // PD. d(err)/dt is exactly -(turn rate), which the gyro measures
            // directly - so no numerical differentiation and no noise gain.
            float u = turnKp * err - turnKd * gyroRate();

            int pwm = (int)((u < 0.0f) ? -u : u);
            if (pwm > TURN_MAX_PWM) pwm = TURN_MAX_PWM;

            // Two-speed floor: full authority far out, gentle near the target.
            int floorPwm = (aerr < TURN_FINE_DEG) ? TURN_FINE_PWM : TURN_MIN_PWM;
            if (pwm < floorPwm) pwm = floorPwm;

            // Direction comes from u, NOT from err. When the robot is coming
            // in too fast the D term flips u's sign, so the motors actively
            // brake instead of pushing all the way to the tolerance band.
            if (u > 0.0f) driveMotors(-pwm, pwm); // CCW: left back, right fwd
            else          driveMotors(pwm, -pwm); // CW: left fwd, right back
        }
        if (millis() - tStart > TURN_TIMEOUT_MS) break; // safety abort
        delay(2);
    }
    stopMotors();
    delay(60);
    return true;
}

void turnLeft90()  { turnDegrees(90.0f); }
void turnRight90() { turnDegrees(-90.0f); }
void turnAround()  { turnDegrees(180.0f); }

// ==================== WATCHDOG (freeze/runaway protection) ====================

void watchdogStart() {
    // 3s: the longest legitimate gap between kicks is the 2s pre-move countdown.
    mbed::Watchdog::get_instance().start(3000);
}

void watchdogKick() {
    mbed::Watchdog::get_instance().kick();
}