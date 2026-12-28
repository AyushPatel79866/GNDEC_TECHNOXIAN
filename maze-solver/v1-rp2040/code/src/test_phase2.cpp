// =====================================================================
// test_phase2.cpp — Phase 2 bench test: PID straight-line motion tuning.
//   Upload : pio run -e phase2_test -t upload
//   Monitor: pio device monitor
//
// Keep the robot PERFECTLY STILL during boot (gyro calibration!).
// Drive tests run on the floor.
// =====================================================================

#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "motors.h"
#include "encoders.h"
#include "motion.h"

static void printGains() {
    Serial.print("Kp = ");
    Serial.print(motionKp);
    Serial.print("   Kd = ");
    Serial.print(motionKd);
    Serial.print("   TurnKp = ");
    Serial.println(turnKp);
}

static void printMenu() {
    Serial.println();
    Serial.println("=== PHASE 2: STRAIGHT-LINE PID ===");
    Serial.println("1/2/3: drive 1/2/3 cells (250mm each)");
    Serial.println("f: drive 4 cells (long drift check)");
    Serial.println("g: live yaw monitor (rotate robot by hand; any key stops)");
    Serial.println("c: recalibrate gyro (keep robot STILL)");
    Serial.println("l/t: turn LEFT/RIGHT 90 deg   u: turn 180 deg");
    Serial.println("q/a: Kp +0.5/-0.5   w/s: Kd +0.02/-0.02   r: show gains");
    Serial.println("k/j: turn Kp +0.5/-0.5");
    Serial.println("i: I2C bus scan + retry gyro init");
    Serial.println("x: stop motors");
    Serial.println("Send a command:");
}

static void driveCellsAndReport(int cells) {
    Serial.print("Driving ");
    Serial.print(cells);
    Serial.println(" cell(s) in 2s. Place robot on the floor...");
    delay(2000);
    driveStraightCells(cells);
    int32_t l = leftTicks();
    int32_t r = rightTicks();
    Serial.print("  Left ticks : ");
    Serial.println(l);
    Serial.print("  Right ticks: ");
    Serial.println(r);
    Serial.print("  Distance   : ");
    Serial.print(((l + r) / 2) / TICKS_PER_MM);
    Serial.print(" mm (target ");
    Serial.print(cells * CELL_SIZE_MM);
    Serial.println(" mm)");
    Serial.print("  Final yaw  : ");
    Serial.print(gyroYaw());
    Serial.println(" deg (want ~0)");
}

static void turnAndReport(float deg) {
    Serial.print("Turning ");
    Serial.print(deg);
    Serial.println(" deg (positive = LEFT/CCW) in 2s...");
    delay(2000);
    if (!turnDegrees(deg)) {
        Serial.println("Turn aborted: gyro not available! ('i' to retry init)");
        return;
    }
    Serial.print("  Final yaw : ");
    Serial.print(gyroYaw());
    Serial.print(" deg (target ");
    Serial.print(deg);
    Serial.println(")");
}

void setup() {
    Serial.begin(115200);
    // Wait until the serial monitor is actually connected (up to 8s),
    // so boot messages (gyro found / not found) are never lost.
    unsigned long t0 = millis();
    while (!Serial && millis() - t0 < 8000) { delay(10); }
    delay(300);
    watchdogStart(); // if the firmware ever freezes >3s: auto-reboot, motors stop
    Wire.begin();
    Wire.setClock(400000);
    motorsInit();
    encodersInit();

    Serial.println("Calibrating gyro bias - keep the robot PERFECTLY STILL...");
    // The IMU sometimes isn't ready right at power-up -> retry a few times.
    bool ok = false;
    for (int attempt = 1; attempt <= 4 && !ok; attempt++) {
        ok = motionInit();
        if (!ok) {
            Serial.print("Gyro init attempt ");
            Serial.print(attempt);
            Serial.println(" failed, retrying...");
            delay(300);
        }
    }
    Serial.println(ok ? "Gyro OK." : "MPU6050 NOT FOUND -> encoder-only heading fallback.");

    if ((int)TICKS_PER_CELL <= 0) {
        Serial.println("WARNING: TICKS_PER_CELL is not set in config.h! Do Phase 1 first.");
    }
    printGains();
    printMenu();
}

void loop() {
    watchdogKick();
    if (!Serial.available()) return;
    char c = (char)Serial.read();

    switch (c) {
        case '1': driveCellsAndReport(1); break;
        case '2': driveCellsAndReport(2); break;
        case '3': driveCellsAndReport(3); break;
        case 'f': driveCellsAndReport(4); break;
        case 'g': {
            Serial.println("Yaw monitor. Rotate the robot CCW (to the LEFT) by hand:");
            Serial.println("  yaw must INCREASE. If it DECREASES -> set GYRO_INVERT 1 in config.h");
            Serial.println("Hold it still: yaw should drift < ~1 deg over 10s. Any key stops.");
            resetYaw();
            unsigned long lastPrint = 0;
            while (!Serial.available()) {
                watchdogKick();
                updateYaw();
                if (millis() - lastPrint > 200) {
                    lastPrint = millis();
                    Serial.print("yaw = ");
                    Serial.print(gyroYaw());
                    Serial.println(" deg");
                }
            }
            Serial.read();
            break;
        }
        case 'l': turnAndReport(90.0f); break;
        case 't': turnAndReport(-90.0f); break;
        case 'u': turnAndReport(180.0f); break;
        case 'k': turnKp += 0.5f; printGains(); break;
        case 'j': turnKp -= 0.5f; if (turnKp < 0.0f) turnKp = 0.0f; printGains(); break;
        case 'c':
            Serial.println("Calibrating - keep PERFECTLY STILL...");
            gyroCalibrate();
            Serial.println("Done.");
            break;
        case 'i': {
            Serial.println("Scanning I2C bus (SDA=GP4, SCL=GP5)...");
            int found = 0;
            for (unsigned char a = 8; a < 120; a++) {
                Wire.beginTransmission(a);
                if (Wire.endTransmission() == 0) {
                    Serial.print("  found device at 0x");
                    Serial.println(a, HEX);
                    found++;
                }
            }
            if (found == 0) {
                Serial.println("  NO devices found! Bus is dead:");
                Serial.println("  - SDA on GP4? SCL on GP5? (not swapped?)");
                Serial.println("  - Sensor VCC/GND connected? Common ground?");
            } else {
                Serial.println("  Expected: 0x3C=OLED, 0x68=MPU6050, 0x29=sleeping VL53s");
                Serial.println("  0x69 instead of 0x68 -> AD0 pin is tied HIGH, move it to GND");
                Serial.println("  No 0x68/0x69 -> check MPU wiring/solder joints");
            }
            Serial.println("Retrying MPU6050 init (keep robot STILL)...");
            Serial.println(motionInit() ? "Gyro OK." : "MPU6050 still NOT FOUND.");
            break;
        }
        case 'q': motionKp += 0.5f; printGains(); break;
        case 'a': motionKp -= 0.5f; if (motionKp < 0.0f) motionKp = 0.0f; printGains(); break;
        case 'w': motionKd += 0.02f; printGains(); break;
        case 's': motionKd -= 0.02f; if (motionKd < 0.0f) motionKd = 0.0f; printGains(); break;
        case 'r': printGains(); break;
        case 'x': stopMotors(); Serial.println("STOPPED."); break;
        case '\n':
        case '\r':
        case ' ':
            return;
        default:
            stopMotors();
            Serial.print("Unknown command (motors stopped): ");
            Serial.println(c);
            break;
    }
    printMenu();
}