/*
 * motion.h — Phase 2: PID straight-line motion (encoders + MPU6050 gyro).
 */

#ifndef MOTION_H_
#define MOTION_H_

#include <Arduino.h>

bool motionInit();      // MPU6050 init + gyro bias calibration. Robot must be STILL.
                        // Returns false if MPU6050 not found (encoder-only fallback).
bool gyroAvailable();
void gyroCalibrate();   // re-run bias calibration (robot must be STILL)

void resetYaw();
void updateYaw();       // integrate gyro rate; drive functions call this internally
float gyroYaw();        // degrees since resetYaw(); positive = CCW (left turn)

void driveStraightTicks(int32_t ticks); // blocking PID straight drive
void driveStraightCells(int cells);     // cells * TICKS_PER_CELL

// Live-tunable gains (initialized from config.h; adjustable in test firmware)
extern float motionKp;
extern float motionKd;

// ---- Phase 3: in-place turns (gyro required) ----
// Positive deg = LEFT (CCW), negative = RIGHT (CW).
// Returns false (robot does not move) if the gyro is unavailable.
bool turnDegrees(float deg);
void turnLeft90();   // +90
void turnRight90();  // -90
void turnAround();   // +180
extern float turnKp;
extern float turnKd; // live-tunable
float gyroRate();
// ---- Watchdog: freeze/runaway protection ----
// If the firmware ever hangs for >3s (I2C lockup, brownout, bug), the RP2040
// reboots and every motor pin resets -> motors coast to a stop.
void watchdogStart(); // call once in setup(), after the serial wait
void watchdogKick();  // call at the top of loop() and inside long-running loops

#endif /* MOTION_H_ */