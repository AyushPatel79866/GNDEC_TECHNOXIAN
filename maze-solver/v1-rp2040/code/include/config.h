/*
 * config.h — Single place for every pin and competition-day tunable.
 * TechnoXian Maze Solver rules: 25cm cells, 1.8cm walls, 16x16 grid,
 * 4-cell center goal, random start corner in finals.
 */

#ifndef CONFIG_H_
#define CONFIG_H_

// ==================== PIN DEFINITIONS (RP2040 / Pico) ====================
#define I2C_SDA_PIN      4
#define I2C_SCL_PIN      5

#define FRONT_XSHUT_PIN  6
#define LEFT_XSHUT_PIN   7
#define RIGHT_XSHUT_PIN  8

#define LEFT_MOTOR_IN1   2
#define LEFT_MOTOR_IN2   3
#define RIGHT_MOTOR_IN1  10
#define RIGHT_MOTOR_IN2  11

#define LEFT_ENC_C1      12
#define LEFT_ENC_C2      13
#define RIGHT_ENC_C1     14
#define RIGHT_ENC_C2     15

#define MPU_INT_PIN      9
#define BTN_1_PIN        16
#define BTN_2_PIN        17

// ==================== MAZE GEOMETRY ====================
#define MAZE_SIZE        16
#define CELL_SIZE_MM     250
#define WALL_THICKNESS_MM 5

// ==================== WALL DETECTION (Phase 4: calibrated 30 Jul) ============
// Defaults only — Auto-calibrate overwrites these from the real maze.
#define WALL_THRESHOLD_MM       200
#define FRONT_WALL_THRESHOLD_MM 200
#define FRONT_STOP_MM           100

// ---- ROBOT constants: ruler-measured, identical at every venue ----
// Outer face of the left ToF lens to the outer face of the right ToF lens.
// Derived from calibration: 232mm span - (75+86) = 71mm.
#define ROBOT_WIDTH_MM          72
// Front ToF lens face to the robot's centre of rotation (wheel axle line).
// Derived: 125 - 9 - 100 = 16mm.
#define FRONT_SENSOR_OFFSET_MM  16

// ==================== MOTORS / ENCODERS (Phase 1) ====================
// Set to 1 on 27 Jul: both motors ran BACKWARD on forward command
// (ticks -263/-259 on command 1). If a wheel now spins the wrong way,
// flip that motor's flag back to 0.
#define LEFT_MOTOR_INVERT   0
#define RIGHT_MOTOR_INVERT  1
// LEFT_ENC_INVERT set to 1 on 28 Jul: left encoder counted NEGATIVE while
// driving forward (e.g. L=-15040 / R=+15060), making the tick average ~0
// and causing ~1.5m overshoots ended by the safety timeout.
#define LEFT_ENC_INVERT     1
#define RIGHT_ENC_INVERT    0

#define TEST_PWM            80
#define TEST_PWM_STRAIGHT   110

// Measured 24 Jul (avg of 6 clean runs, 9.69 outlier dropped)
#define TICKS_PER_MM    9.45f
#define TICKS_PER_CELL  2363   // 9.45 * 250

// ==================== PHASE 2: STRAIGHT-LINE MOTION ====================
#define USE_GYRO            1     // 0 = encoder-only heading (if MPU6050 trouble)
#define GYRO_INVERT         0     // set 1 if yaw DECREASES when rotating CCW ('g' test)
#define GYRO_CALIB_SAMPLES  500   // ~1s of stillness at boot

#define WHEELBASE_MM        90.0f // TODO: measure wheel contact patch to contact patch

#define BASE_PWM            110   // cruise PWM
#define MIN_PWM             60    // slowest PWM that reliably moves the robot (tune!)
#define ACCEL_TICKS         400   // ramp-up distance (~42mm)
#define DECEL_TICKS         800   // ramp-down distance (~85mm)

#define PID_KP_STRAIGHT     4.0f  // PWM per degree of heading error
#define PID_KD_STRAIGHT     0.05f // damping
#define MAX_CORR_PWM        50    // max steering correction (runaway protection)
#define TURN_FINE_PWM  50     // floor once we are close to the target
#define TURN_FINE_DEG  8.0f   // "close" means inside this many degrees
// ==================== PHASE 3: IN-PLACE TURNS ====================
#define TURN_KP             1.0f
// Derivative gain for turns. Damps the overshoot that TURN_MIN_PWM causes.
// Units: PWM per (deg/sec). Start small - D gains bite hard.
#define TURN_KD 0.15f  // PWM per degree of remaining angle
#define TURN_MAX_PWM        100
#define TURN_MIN_PWM        70    // slowest PWM that keeps the robot pivoting (tune!)
#define TURN_TOLERANCE_DEG  1.5f  // stop when within this of the target
#define TURN_SETTLE_MS      80    // must hold tolerance this long
#define TURN_TIMEOUT_MS     2500  // safety abort

#endif /* CONFIG_H_ */