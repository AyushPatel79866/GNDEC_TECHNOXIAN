#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include "config.h"
#include "settings.h"
#include "sensors.h"

#define TOF_ADDR_FRONT 0x30
#define TOF_ADDR_LEFT  0x31
#define TOF_ADDR_RIGHT 0x32

// HIGH_SPEED drops the per-reading budget from ~33ms to 20ms. Measured
// 119.7ms for a 3-sensor scan at default; expect roughly 70ms here.
// Accuracy cost is a few mm, irrelevant against a 200mm threshold.
#define TOF_TIMING_BUDGET_US 20000

static Adafruit_VL53L0X tofFront;
static Adafruit_VL53L0X tofLeft;
static Adafruit_VL53L0X tofRight;
static bool ok = false;

static int readOne(Adafruit_VL53L0X& s) {
    VL53L0X_RangingMeasurementData_t m;
    s.rangingTest(&m, false);
    if (m.RangeStatus == 4) return -1;
    return (int)m.RangeMilliMeter;
}

static int readRetry(Adafruit_VL53L0X& s) {
    int v = readOne(s);
    if (v < 0) v = readOne(s);
    return v;
}

static void configureFast(Adafruit_VL53L0X& s) {
    s.configSensor(Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED);
    s.setMeasurementTimingBudgetMicroSeconds(TOF_TIMING_BUDGET_US);
}

bool sensorsInit() {
    pinMode(FRONT_XSHUT_PIN, OUTPUT);
    pinMode(LEFT_XSHUT_PIN, OUTPUT);
    pinMode(RIGHT_XSHUT_PIN, OUTPUT);
    digitalWrite(FRONT_XSHUT_PIN, LOW);
    digitalWrite(LEFT_XSHUT_PIN, LOW);
    digitalWrite(RIGHT_XSHUT_PIN, LOW);
    delay(20);

    digitalWrite(FRONT_XSHUT_PIN, HIGH);
    delay(20);
    bool f = tofFront.begin(TOF_ADDR_FRONT);
    if (f) configureFast(tofFront);

    digitalWrite(LEFT_XSHUT_PIN, HIGH);
    delay(20);
    bool l = tofLeft.begin(TOF_ADDR_LEFT);
    if (l) configureFast(tofLeft);

    digitalWrite(RIGHT_XSHUT_PIN, HIGH);
    delay(20);
    bool r = tofRight.begin(TOF_ADDR_RIGHT);
    if (r) configureFast(tofRight);

    ok = f && l && r;
    return ok;
}

bool sensorsOk() { return ok; }

int readFrontMm() { return ok ? readRetry(tofFront) : -1; }
int readLeftMm()  { return ok ? readRetry(tofLeft) : -1; }
int readRightMm() { return ok ? readRetry(tofRight) : -1; }

static int readMedian(Adafruit_VL53L0X& s, int n) {
    if (!ok) return -1;
    if (n > 15) n = 15;
    int v[15];
    int count = 0;
    for (int i = 0; i < n; i++) {
        int d = readRetry(s);
        if (d >= 0) v[count++] = d;
    }
    if (count == 0) return -1;
    for (int i = 1; i < count; i++) {
        int key = v[i], j = i - 1;
        while (j >= 0 && v[j] > key) { v[j + 1] = v[j]; j--; }
        v[j + 1] = key;
    }
    return v[count / 2];
}

int readFrontStable() { return readMedian(tofFront, 9); }
int readLeftStable()  { return readMedian(tofLeft, 9); }
int readRightStable() { return readMedian(tofRight, 9); }

bool wallFront() {
    int d = readFrontMm();
    return (d >= 0 && d < settings.frontWallThresholdMm);
}

bool wallLeft() {
    int d = readLeftMm();
    return (d >= 0 && d < settings.wallThresholdMm);
}

bool wallRight() {
    int d = readRightMm();
    return (d >= 0 && d < settings.wallThresholdMm);
}