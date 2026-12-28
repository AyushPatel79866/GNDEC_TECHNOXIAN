// =====================================================================
// test_phase1.cpp — Phase 1 bench test: motors + encoders + TICKS_PER_MM
//
// This file is ONLY built by the `phase1_test` PlatformIO environment:
//   Upload : pio run -e phase1_test -t upload
//   Monitor: pio device monitor
//
// Bench safety: put the mouse on a box so the wheels are OFF the ground
// for tests 1-6/e/d. Tests f/m drive on the floor.
// Sending ANY key while a drive test is running aborts it immediately.
// =====================================================================

#include <Arduino.h>
#include "config.h"
#include "motors.h"
#include "encoders.h"

static void printMenu() {
    Serial.println();
    Serial.println("=== PHASE 1 BENCH TEST ===");
    Serial.println("1: LEFT  motor FORWARD  (2s)");
    Serial.println("2: LEFT  motor REVERSE  (2s)");
    Serial.println("3: RIGHT motor FORWARD  (2s)");
    Serial.println("4: RIGHT motor REVERSE  (2s)");
    Serial.println("5: BOTH  motors FORWARD (2s)");
    Serial.println("6: BOTH  motors REVERSE (2s)");
    Serial.println("e: live encoder monitor (any key to stop)");
    Serial.println("d: raw encoder PIN diagnostic (any key to stop)");
    Serial.println("f: floor drive 2s + tick report (straightness check)");
    Serial.println("m: measurement run for TICKS_PER_MM (3s on floor)");
    Serial.println("s: STOP all motors");
    Serial.println("Send a command character:");
}

static void reportTicks() {
    Serial.print("  Left ticks : ");
    Serial.println(leftTicks());
    Serial.print("  Right ticks: ");
    Serial.println(rightTicks());
}

// Drive for `ms` milliseconds; any serial input aborts immediately.
static void timedDrive(int leftPwm, int rightPwm, unsigned long ms) {
    resetEncoders();
    driveMotors(leftPwm, rightPwm);
    unsigned long t0 = millis();
    bool aborted = false;
    while (millis() - t0 < ms) {
        if (Serial.available()) {
            Serial.read(); // consume the abort key
            aborted = true;
            break;
        }
    }
    stopMotors();
    if (aborted) Serial.println("  (aborted by keypress)");
    delay(300); // let wheels settle before reading
    reportTicks();
}

void setup() {
    Serial.begin(115200);
    // Wait until the serial monitor is actually connected (up to 8s),
    // so boot messages are never lost.
    unsigned long t0 = millis();
    while (!Serial && millis() - t0 < 8000) { delay(10); }
    delay(300);
    motorsInit();
    encodersInit();
    Serial.println("Phase 1 test firmware ready.");
    printMenu();
}

void loop() {
    if (!Serial.available()) return;
    char c = (char)Serial.read();

    switch (c) {
        case '1':
            Serial.println("LEFT FORWARD... (expect Left ticks POSITIVE)");
            timedDrive(TEST_PWM, 0, 2000);
            Serial.println("  Wrong wheel spun?      -> swap motor defines/wiring");
            Serial.println("  Spun backward?         -> set LEFT_MOTOR_INVERT 1");
            Serial.println("  Ticks negative?        -> set LEFT_ENC_INVERT 1");
            Serial.println("  Ticks ~0 while moving? -> check encoder wiring/pullups");
            break;
        case '2':
            Serial.println("LEFT REVERSE... (expect Left ticks NEGATIVE)");
            timedDrive(-TEST_PWM, 0, 2000);
            break;
        case '3':
            Serial.println("RIGHT FORWARD... (expect Right ticks POSITIVE)");
            timedDrive(0, TEST_PWM, 2000);
            Serial.println("  Spun backward?  -> set RIGHT_MOTOR_INVERT 1");
            Serial.println("  Ticks negative? -> set RIGHT_ENC_INVERT 1");
            break;
        case '4':
            Serial.println("RIGHT REVERSE... (expect Right ticks NEGATIVE)");
            timedDrive(0, -TEST_PWM, 2000);
            break;
        case '5':
            Serial.println("BOTH FORWARD... (expect BOTH ticks POSITIVE, similar magnitude)");
            timedDrive(TEST_PWM, TEST_PWM, 2000);
            break;
        case '6':
            Serial.println("BOTH REVERSE... (expect BOTH ticks NEGATIVE)");
            timedDrive(-TEST_PWM, -TEST_PWM, 2000);
            break;
        case 'e': {
            Serial.println("Encoder monitor. Hand-spin the wheels. Any key to stop.");
            Serial.println("Forward spin must count UP smoothly; backward must count DOWN.");
            resetEncoders();
            while (!Serial.available()) {
                Serial.print("L=");
                Serial.print(leftTicks());
                Serial.print("   R=");
                Serial.println(rightTicks());
                delay(150);
            }
            Serial.read();
            break;
        }
        case 'd': {
            Serial.println("RAW ENCODER PIN DIAGNOSTIC. Any key to stop.");
            Serial.println("Rotate each wheel VERY SLOWLY by hand.");
            Serial.println("ALL FOUR values must toggle 0/1 as the wheel turns.");
            Serial.println("A channel stuck at 0 or 1 = broken wire / bad solder / wrong pin.");
            Serial.println("A stuck C2 makes ticks count the SAME direction both ways.");
            while (!Serial.available()) {
                Serial.print("L_C1=");
                Serial.print(digitalRead(LEFT_ENC_C1));
                Serial.print(" L_C2=");
                Serial.print(digitalRead(LEFT_ENC_C2));
                Serial.print("   R_C1=");
                Serial.print(digitalRead(RIGHT_ENC_C1));
                Serial.print(" R_C2=");
                Serial.println(digitalRead(RIGHT_ENC_C2));
                delay(150);
            }
            Serial.read();
            break;
        }
        case 'f':
            Serial.println("Floor drive 2s. Watch how straight it runs.");
            Serial.println("Large tick mismatch = motor imbalance (PID in Phase 2 fixes this).");
            timedDrive(TEST_PWM_STRAIGHT, TEST_PWM_STRAIGHT, 2000);
            break;
        case 'm': {
            Serial.println("MEASUREMENT RUN for TICKS_PER_MM");
            Serial.println("1) Place the mouse at a marked start line on the floor.");
            Serial.println("2) It will drive forward for 3 seconds.");
            Serial.println("3) Measure the distance traveled in mm (tape measure).");
            Serial.println("Starting in 3 seconds...");
            delay(3000);
            timedDrive(TEST_PWM_STRAIGHT, TEST_PWM_STRAIGHT, 1000);
            int32_t avg = (leftTicks() + rightTicks()) / 2;
            Serial.print("  Average ticks: ");
            Serial.println(avg);
            Serial.println("  TICKS_PER_MM  = average ticks / measured mm");
            Serial.println("  TICKS_PER_CELL = TICKS_PER_MM * 250");
            Serial.println("  -> put both into include/config.h");
            Serial.println("  Repeat 3x and average for a reliable value.");
            break;
        }
        case 's':
            stopMotors();
            Serial.println("STOPPED.");
            break;
        case '\n':
        case '\r':
        case ' ':
            return; // ignore whitespace
        default:
            stopMotors(); // safety: unknown key also stops everything
            Serial.print("Unknown command (motors stopped): ");
            Serial.println(c);
            break;
    }
    printMenu();
}
