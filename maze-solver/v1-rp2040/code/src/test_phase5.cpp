// =====================================================================
// test_phase5.cpp — Phase 5: on-robot menu (2 buttons + OLED).
//   Upload : pio run -e phase5_test -t upload
//   Monitor: pio device monitor    (every screen is mirrored to serial)
//
// WHY THIS EXISTS: the rules forbid reflashing after the maze is revealed.
// So every number that might be wrong at the venue (cell length, wall
// thresholds, cruise PWM, turn gain) must be adjustable HERE, on the robot,
// with no laptop. The menu also starts the runs, so no PC is needed at all.
//
// CONTROLS
//   BTN1 (GP16)      : next item / increase value
//   BTN2 (GP17) tap  : select / decrease value
//   BTN2 hold (0.7s) : back / done
// =====================================================================

#include <Arduino.h>
#include <Wire.h>
#include <stdio.h>
#include "config.h"
#include "settings.h"
#include "ui.h"
#include "motors.h"
#include "encoders.h"
#include "motion.h"

// ---------------------------------------------------------------- main menu
static const char* MODE_NAMES[] = {
    "1 Explore run",
    "2 Speed run",
    "3 Motion test",
    "4 Settings",
    "5 Button test",
};
static const int MODE_COUNT = 5;

// Finals use a random start corner, so it must be selectable on the robot.
static const char* CORNER_NAMES[] = {
    "SW (0,0)",
    "SE (15,0)",
    "NE (15,15)",
    "NW (0,15)",
};
static const int CORNER_COUNT = 4;
static int startCorner = 0;

// ---------------------------------------------------------------- settings
static const char* SETTING_NAMES[] = {
    "TicksPerCell",
    "Side wall mm",
    "Front wall mm",
    "Cruise PWM",
    "TurnKp x10",
    "Reset defaults",
};
static const int SETTING_COUNT = 6;

static long settingGet(int i) {
    switch (i) {
        case 0: return (long)settings.ticksPerCell;
        case 1: return (long)settings.wallThresholdMm;
        case 2: return (long)settings.frontWallThresholdMm;
        case 3: return (long)settings.basePwm;
        case 4: return (long)(turnKp * 10.0f);
        default: return 0;
    }
}

static void settingAdd(int i, int dir) {
    switch (i) {
        case 0:
            settings.ticksPerCell += dir * 10;
            if (settings.ticksPerCell < 200) settings.ticksPerCell = 200;
            if (settings.ticksPerCell > 9000) settings.ticksPerCell = 9000;
            break;
        case 1:
            settings.wallThresholdMm += dir * 5;
            if (settings.wallThresholdMm < 20) settings.wallThresholdMm = 20;
            if (settings.wallThresholdMm > 400) settings.wallThresholdMm = 400;
            break;
        case 2:
            settings.frontWallThresholdMm += dir * 5;
            if (settings.frontWallThresholdMm < 20) settings.frontWallThresholdMm = 20;
            if (settings.frontWallThresholdMm > 400) settings.frontWallThresholdMm = 400;
            break;
        case 3:
            settings.basePwm += dir * 5;
            if (settings.basePwm < MIN_PWM) settings.basePwm = MIN_PWM;
            if (settings.basePwm > 255) settings.basePwm = 255;
            break;
        case 4:
            turnKp += dir * 0.5f;
            if (turnKp < 0.5f) turnKp = 0.5f;
            if (turnKp > 20.0f) turnKp = 20.0f;
            break;
        default:
            break;
    }
}

// ---------------------------------------------------------------- helpers
// Cycle a list with BTN1, choose with a BTN2 tap. Hold BTN2 = cancel (-1).
static int pickFromList(const char* title, const char* const* items,
                        int count, int start) {
    int idx = start;
    bool redraw = true;
    while (true) {
        watchdogKick();
        if (redraw) {
            uiShow(title, items[idx], "BTN1 = next", "BTN2 = select");
            redraw = false;
        }
        if (btn1Pressed()) {
            idx = (idx + 1) % count;
            redraw = true;
        }
        if (btn2Pressed()) {
            if (btn2Held(700)) { uiWaitButtonsReleased(); return -1; }
            uiWaitButtonsReleased();
            return idx;
        }
        delay(5);
    }
}

static void editSetting(int i) {
    if (i == SETTING_COUNT - 1) { // "Reset defaults"
        settingsReset();
        uiShow("SETTINGS", "defaults restored");
        delay(1000);
        return;
    }
    bool redraw = true;
    while (true) {
        watchdogKick();
        if (redraw) {
            char val[24];
            snprintf(val, sizeof(val), "= %ld", settingGet(i));
            uiShow("EDIT", SETTING_NAMES[i], val, "B1 +  B2 -  hold=ok");
            redraw = false;
        }
        if (btn1Pressed()) { settingAdd(i, +1); redraw = true; }
        if (btn2Pressed()) {
            if (btn2Held(700)) { uiWaitButtonsReleased(); return; }
            settingAdd(i, -1);
            redraw = true;
        }
        delay(5);
    }
}

static void settingsMenu() {
    int idx = 0;
    bool redraw = true;
    while (true) {
        watchdogKick();
        if (redraw) {
            char val[24];
            if (idx == SETTING_COUNT - 1) snprintf(val, sizeof(val), "tap BTN2");
            else snprintf(val, sizeof(val), "= %ld", settingGet(idx));
            uiShow("SETTINGS", SETTING_NAMES[idx], val, "B1 next B2 edit");
            redraw = false;
        }
        if (btn1Pressed()) { idx = (idx + 1) % SETTING_COUNT; redraw = true; }
        if (btn2Pressed()) {
            if (btn2Held(700)) { uiWaitButtonsReleased(); return; }
            uiWaitButtonsReleased();
            editSetting(idx);
            redraw = true;
        }
        delay(5);
    }
}

// Wiring check: shows live button states for 10s.
static void buttonTest() {
    unsigned long t0 = millis();
    while (millis() - t0 < 10000) {
        watchdogKick();
        char line[24];
        snprintf(line, sizeof(line), "BTN1=%d  BTN2=%d",
                 (digitalRead(BTN_1_PIN) == LOW) ? 1 : 0,
                 (digitalRead(BTN_2_PIN) == LOW) ? 1 : 0);
        uiShow("BUTTON TEST 10s", line, "1 = pressed");
        delay(150);
    }
}

// Hands-off start: confirm, then 3-2-1 so you can step back from the robot.
static bool confirmAndCountdown(const char* what) {
    uiShow(what, "BTN2 = START", "BTN1 = back");
    while (true) {
        watchdogKick();
        if (btn1Pressed()) return false;
        if (btn2Pressed()) { uiWaitButtonsReleased(); break; }
        delay(5);
    }
    for (int i = 3; i >= 1; i--) {
        char b[8];
        snprintf(b, sizeof(b), "%d", i);
        uiShow(what, "starting in", b);
        delay(700);
    }
    return true;
}

// Proves the menu can trigger real motion: 1 cell + left 90 + right 90.
static void motionTest() {
    if (!confirmAndCountdown("MOTION TEST")) return;

    uiShow("MOTION TEST", "drive 1 cell");
    driveStraightCells(1);
    char line[24];
    snprintf(line, sizeof(line), "%ld mm",
             (long)(((leftTicks() + rightTicks()) / 2) / TICKS_PER_MM));
    uiShow("MOTION TEST", "drove 1 cell", line);
    delay(1200);

    if (!gyroAvailable()) {
        uiShow("MOTION TEST", "no gyro: skip turns");
        delay(1500);
        return;
    }

    uiShow("MOTION TEST", "turn LEFT 90");
    turnLeft90();
    snprintf(line, sizeof(line), "yaw %ld", (long)gyroYaw());
    uiShow("MOTION TEST", "left done", line);
    delay(1000);

    uiShow("MOTION TEST", "turn RIGHT 90");
    turnRight90();
    snprintf(line, sizeof(line), "yaw %ld", (long)gyroYaw());
    uiShow("MOTION TEST", "right done", line);
    delay(1200);
}

// Explore / speed run: pick the start corner, confirm, then hand over to
// the Phase 6 integration (not wired up yet).
static void runStub(const char* what) {
    int c = pickFromList("START CORNER", CORNER_NAMES, CORNER_COUNT, startCorner);
    if (c < 0) return;
    startCorner = c;
    if (!confirmAndCountdown(what)) return;
    uiShow(what, CORNER_NAMES[startCorner], "Phase 6 pending");
    delay(2000);
}

void setup() {
    Serial.begin(115200);
    unsigned long t0 = millis();
    while (!Serial && millis() - t0 < 8000) { delay(10); }
    delay(300);
    watchdogStart();
    Wire.begin();
    Wire.setClock(400000);

    uiInit();
    uiShow("MICROMOUSE", uiHasDisplay() ? "OLED ok" : "OLED MISSING",
           "gyro cal: hold still");

    motorsInit();
    encodersInit();

    bool gyro = false;
    for (int attempt = 1; attempt <= 4 && !gyro; attempt++) {
        gyro = motionInit();
        if (!gyro) delay(300);
    }

    uiShow("MICROMOUSE", gyro ? "gyro OK" : "GYRO FAIL",
           "BTN1 next BTN2 pick");
    delay(1200);
    uiWaitButtonsReleased();
}

void loop() {
    watchdogKick();
    int mode = pickFromList("MAIN MENU", MODE_NAMES, MODE_COUNT, 0);
    switch (mode) {
        case 0: runStub("EXPLORE RUN"); break;
        case 1: runStub("SPEED RUN"); break;
        case 2: motionTest(); break;
        case 3: settingsMenu(); break;
        case 4: buttonTest(); break;
        default: break;
    }
}