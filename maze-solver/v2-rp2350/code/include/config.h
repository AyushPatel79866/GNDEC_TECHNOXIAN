#ifndef CONFIG_H
#define CONFIG_H

// ==== RP2350 Hardware Architecture ====

// ==== RP2350 I2C Pins (Shared for OLED, MPU6050, and 3x VL53L0X) ====
#define SDA_PIN             4
#define SCL_PIN             5
#define MPU_SDA             SDA_PIN
#define MPU_SCL             SCL_PIN

// ==== Encoder Pins (RP2350 Interrupt Capable GPIOs) ====
#define ENCODER_LEFT_A      2
#define ENCODER_LEFT_B      3
#define ENCODER_RIGHT_A     6
#define ENCODER_RIGHT_B     7

// ==== Motor Control Pins (DRV8833) ====
// Left Motor (connected to Ain1 and Ain2)
#define LEFT_MOTOR_IN1      14  // Ain1 (PWM)
#define LEFT_MOTOR_IN2      15  // Ain2 (DIR)

// Right Motor (connected to Bin1 and Bin2)
#define RIGHT_MOTOR_IN1     16  // Bin1 (PWM)
#define RIGHT_MOTOR_IN2     17  // Bin2 (DIR)

// Motor Inversion Flags
#define INVERT_LEFT_MOTOR   0
#define INVERT_RIGHT_MOTOR  0

// ==== 3 User Control Buttons ====
#define BUTTON_1_PIN        20  // Button 1: Start / Up / Mode
#define BUTTON_2_PIN        21  // Button 2: Select / OK
#define BUTTON_3_PIN        22  // Button 3: Stop / Back / Calibrate

// ==== Motion & N20 300 RPM Encoder Constants ====
// For N20 300 RPM motor (~1:50 gear ratio, 7 CPR disc -> 28 quad ticks/rev, 3.4 cm wheel):
// TICKS_PER_CM = (50 * 28) / (pi * 3.4) ≈ 131.07 ticks/cm
#define TICKS_PER_CM        131.07f   // Adjust after empirical 18cm test drive
#define CELL_SIZE_CM        18
#define MAZE_SIZE           16

// ==== 3x VL53L0X ToF XSHUT Pins & 45° Geometry ====
#define XSHUT_LEFT_45       10   // 45° Diagonal Left Sensor
#define XSHUT_FRONT         11   // 0° Straight Forward Sensor
#define XSHUT_RIGHT_45      12   // 45° Diagonal Right Sensor

// Aliases for backwards compatibility
#define XSHUT1              XSHUT_LEFT_45
#define XSHUT2              XSHUT_FRONT
#define XSHUT3              XSHUT_RIGHT_45

// 45-Degree Sensor Trigonometry & Thresholds
#define SIN_45_DEG          0.70710678f
#define COS_45_DEG          0.70710678f

// Thresholds in millimeters (projected perpendicular distance to side wall)
#define TOF_WALL_THRESHOLD_FRONT    120  // mm clearance in front
#define TOF_WALL_THRESHOLD_DIAG     180  // mm raw reading on 45° sensor indicating wall presence

// ==== Battery & Power Monitoring ====
#define BATTERY_FULL_VOLTS  12.6
#define BATTERY_LOW_VOLTS   10.5

// ==== PID Parameters ====
#define PID_INTEGRAL_MAX    500.0f
#define PID_INTEGRAL_MIN   -500.0f

// ==== OLED (SSD1306) Settings ====
#define SCREEN_WIDTH        128
#define SCREEN_HEIGHT       64
#define OLED_RESET          -1
#define SCREEN_ADDRESS      0x3C

#endif