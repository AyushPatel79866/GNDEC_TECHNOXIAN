// =====================================================================
// test_tof.cpp — ToF sensor bench test + wall threshold calibration.
// No gyro needed. No motors needed.
//   Upload : pio run -e tof_test -t upload
//   Monitor: pio device monitor
// =====================================================================

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include "config.h"

#define TOF_ADDR_FRONT 0x30
#define TOF_ADDR_LEFT  0x31
#define TOF_ADDR_RIGHT 0x32

static Adafruit_VL53L0X tofFront;
static Adafruit_VL53L0X tofLeft;
static Adafruit_VL53L0X tofRight;
static bool okFront = false, okLeft = false, okRight = false;

static int readMm(Adafruit_VL53L0X& tof) {
    VL53L0X_RangingMeasurementData_t m;
    tof.rangingTest(&m, false);
    if (m.RangeStatus == 4) return -1; // out of range / invalid
    return m.RangeMilliMeter;
}

static void initSensors() {
    pinMode(FRONT_XSHUT_PIN, OUTPUT); digitalWrite(FRONT_XSHUT_PIN, LOW);
    pinMode(LEFT_XSHUT_PIN, OUTPUT);  digitalWrite(LEFT_XSHUT_PIN, LOW);
    pinMode(RIGHT_XSHUT_PIN, OUTPUT); digitalWrite(RIGHT_XSHUT_PIN, LOW);
    delay(50);

    digitalWrite(FRONT_XSHUT_PIN, HIGH); delay(50);
    okFront = tofFront.begin(TOF_ADDR_FRONT);
    digitalWrite(LEFT_XSHUT_PIN, HIGH); delay(50);
    okLeft = tofLeft.begin(TOF_ADDR_LEFT);
    digitalWrite(RIGHT_XSHUT_PIN, HIGH); delay(50);
    okRight = tofRight.begin(TOF_ADDR_RIGHT);

    Serial.print("FRONT sensor: "); Serial.println(okFront ? "OK" : "FAILED");
    Serial.print("LEFT  sensor: "); Serial.println(okLeft ? "OK" : "FAILED");
    Serial.print("RIGHT sensor: "); Serial.println(okRight ? "OK" : "FAILED");
    if (!okFront || !okLeft || !okRight) {
        Serial.println("FAILED sensor checklist:");
        Serial.println("  - XSHUT wire on the right pin? (F=6, L=7, R=8)");
        Serial.println("  - VCC/GND/SDA/SCL solid? Shared GND with Pico?");
        Serial.println("  - Is the module actually a VL53L0X (not L1X)? Check chip marking.");
    }
}

static void printMenu() {
    Serial.println();
    Serial.println("=== ToF SENSOR TEST ===");
    Serial.println("l: live distances (any key stops)");
    Serial.println("w: live WALL booleans using config.h thresholds (any key stops)");
    Serial.println("c: calibration - 50 samples/sensor, stats + suggested thresholds");
    Serial.println("t: timing - how fast can we read all 3?");
    Serial.println("r: re-init sensors");
    Serial.println("Send a command:");
}

static void sampleStats(const char* name, Adafruit_VL53L0X& tof, bool ok) {
    Serial.print(name);
    if (!ok) { Serial.println(": NOT INITIALIZED"); return; }
    int n = 0, invalid = 0;
    long sum = 0;
    int mn = 32767, mx = -1;
    for (int i = 0; i < 50; i++) {
        int d = readMm(tof);
        if (d < 0) { invalid++; continue; }
        n++; sum += d;
        if (d < mn) mn = d;
        if (d > mx) mx = d;
        delay(20);
    }
    if (n == 0) { Serial.println(": all 50 readings INVALID"); return; }
    Serial.print(": mean="); Serial.print((int)(sum / n));
    Serial.print("mm  min="); Serial.print(mn);
    Serial.print("  max="); Serial.print(mx);
    Serial.print("  invalid="); Serial.print(invalid);
    Serial.println("/50");
}

void setup() {
    Serial.begin(115200);
    // Wait until the serial monitor is actually connected (up to 8s),
    // so the sensor OK/FAILED boot messages are never lost.
    unsigned long t0 = millis();
    while (!Serial && millis() - t0 < 8000) { delay(10); }
    delay(300);
    Wire.begin();
    Wire.setClock(400000);
    initSensors();
    printMenu();
}

void loop() {
    if (!Serial.available()) return;
    char c = (char)Serial.read();

    switch (c) {
        case 'l':
            Serial.println("Live distances in mm (-1 = out of range). Any key stops.");
            while (!Serial.available()) {
                Serial.print("F="); Serial.print(okFront ? readMm(tofFront) : -99);
                Serial.print("  L="); Serial.print(okLeft ? readMm(tofLeft) : -99);
                Serial.print("  R="); Serial.println(okRight ? readMm(tofRight) : -99);
                delay(150);
            }
            Serial.read();
            break;
        case 'w':
            Serial.println("Wall detection view. Any key stops.");
            while (!Serial.available()) {
                int f = okFront ? readMm(tofFront) : -1;
                int l = okLeft ? readMm(tofLeft) : -1;
                int r = okRight ? readMm(tofRight) : -1;
                Serial.print("F:");
                Serial.print((f > 0 && f < FRONT_WALL_THRESHOLD_MM) ? "WALL " : "open ");
                Serial.print("("); Serial.print(f); Serial.print("mm)  L:");
                Serial.print((l > 0 && l < WALL_THRESHOLD_MM) ? "WALL " : "open ");
                Serial.print("("); Serial.print(l); Serial.print("mm)  R:");
                Serial.print((r > 0 && r < WALL_THRESHOLD_MM) ? "WALL " : "open ");
                Serial.print("("); Serial.print(r); Serial.println("mm)");
                delay(200);
            }
            Serial.read();
            break;
        case 'c':
            Serial.println("CALIBRATION. Set up each situation, then run this command:");
            Serial.println("  A) robot centered in a mock 25cm cell WITH walls -> note means");
            Serial.println("  B) robot centered with walls REMOVED -> note means");
            Serial.println("Threshold = halfway between the WALL mean and the NO-WALL reading.");
            Serial.println("Sampling 50x per sensor (~3s)...");
            sampleStats("FRONT", tofFront, okFront);
            sampleStats("LEFT ", tofLeft, okLeft);
            sampleStats("RIGHT", tofRight, okRight);
            break;
        case 't': {
            Serial.println("Reading all 3 sensors 50 times...");
            unsigned long t0 = millis();
            for (int i = 0; i < 50; i++) {
                if (okFront) readMm(tofFront);
                if (okLeft) readMm(tofLeft);
                if (okRight) readMm(tofRight);
            }
            unsigned long dt = millis() - t0;
            Serial.print("Total "); Serial.print(dt);
            Serial.print("ms -> "); Serial.print(dt / 50.0f);
            Serial.println("ms per full 3-sensor scan");
            break;
        }
        case 'r':
            initSensors();
            break;
        case '\n':
        case '\r':
        case ' ':
            return;
        default:
            Serial.print("Unknown command: ");
            Serial.println(c);
            break;
    }
    printMenu();
}