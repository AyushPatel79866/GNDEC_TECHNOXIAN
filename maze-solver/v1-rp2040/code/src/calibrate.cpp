#include <Arduino.h>
#include <stdio.h>
#include "config.h"
#include "settings.h"
#include "sensors.h"
#include "motors.h"
#include "encoders.h"
#include "motion.h"
#include "ui.h"
#include "calibrate.h"

/*
 * AUTO-CALIBRATE v2
 *
 * v1 drove a fixed 2000 ticks and demanded the wall get 80mm closer. If the
 * robot moved less than that for ANY reason it just said "robot did not move"
 * and told you nothing. Two changes:
 *
 *   1. CLOSED LOOP. Drive in chunks and keep going until the wall is at least
 *      MIN_TRAVEL_MM closer, or we run out of room / patience. A slow or
 *      short chunk is no longer fatal.
 *   2. EVERY FAILURE SHOWS ITS NUMBERS. d1, d2, ticks. You can read the cause
 *      straight off the OLED instead of guessing.
 */

#define CAL_CHUNK_TICKS   800     // one bite of travel
#define CAL_MAX_TICKS   20000     // give up after this much total travel
#define MIN_TRAVEL_MM     120     // need this much closing for a good ratio
#define SAFE_STOP_MM       70     // never creep nearer than this to the wall

static bool waitStart(const char* l1, const char* l2, const char* l3) {
    uiShow(l1, l2, l3, "B2=go  B1=cancel");
    while (true) {
        watchdogKick();
        if (btn1Pressed()) { uiWaitButtonsReleased(); return false; }
        if (btn2Pressed()) { uiWaitButtonsReleased(); return true; }
        delay(5);
    }
}

// Failure screen that actually tells you what the robot saw.
static void failWith(const char* why, const char* detail) {
    stopMotors();
    uiShow("CALIBRATION FAIL", why, detail, "nothing changed");
    unsigned long t0 = millis();
    while (millis() - t0 < 6000) { watchdogKick(); delay(10); }
    uiWaitButtonsReleased();
}

static void failNums(const char* why, int d1, int d2, long ticks) {
    char detail[24];
    snprintf(detail, sizeof(detail), "d1%d d2%d t%ld", d1, d2, ticks);
    failWith(why, detail);
}

static bool measureTicksPerMm(float* out) {
    if (!waitStart("CAL 1/2 ENCODER", "face a wall,", "400mm+ clear")) return false;

    uiShow("CAL 1/2", "reading wall...");
    int d1 = readFrontStable();
    if (d1 < 0)   { failNums("no wall seen", d1, 0, 0); return false; }
    if (d1 < 250) { failNums("need more room", d1, 0, 0); return false; }

    int32_t total = 0;
    int d2 = d1;
    int moved = 0;

    // Keep taking bites until the wall is MIN_TRAVEL_MM closer.
    while (total < CAL_MAX_TICKS) {
        watchdogKick();

        // driveStraightTicks() calls resetEncoders() itself, so the tick count
        // it leaves behind belongs to THIS chunk only. Accumulate it.
        driveStraightTicks(CAL_CHUNK_TICKS);
        stopMotors();
        delay(350);                       // let the chassis stop rocking

        int32_t chunk = (leftTicks() + rightTicks()) / 2;
        total += chunk;

        char a[24], b[24];
        snprintf(a, sizeof(a), "ticks %ld", (long)total);
        snprintf(b, sizeof(b), "front %dmm", d2);
        uiShow("CAL 1/2 running", a, b);

        if (chunk < 50) { failNums("encoders not counting", d1, d2, (long)total); return false; }

        d2 = readFrontStable();
        if (d2 < 0) { failNums("lost the wall", d1, d2, (long)total); return false; }

        moved = d1 - d2;
        if (moved >= MIN_TRAVEL_MM) break;   // got what we need
        if (d2 <= SAFE_STOP_MM) break;       // out of room, use what we have
    }

    if (moved < 60)  { failNums("robot barely moved", d1, d2, (long)total); return false; }
    if (total < 300) { failNums("tick count too low", d1, d2, (long)total); return false; }

    float tpm = (float)total / (float)moved;
    if (tpm < 2.0f || tpm > 40.0f) { failNums("ratio out of range", d1, d2, (long)total); return false; }

    char a[24], b[24];
    snprintf(a, sizeof(a), "moved %dmm", moved);
    snprintf(b, sizeof(b), "ticks/mm %d.%02d", (int)tpm, (int)((tpm - (int)tpm) * 100));
    uiShow("CAL 1/2 OK", a, b);
    delay(2500);

    *out = tpm;
    return true;
}

static bool measureCellPitch(int* out) {
    if (!waitStart("CAL 2/2 CELL", "centre robot in a", "cell, BOTH walls")) return false;

    uiShow("CAL 2/2", "measuring...");
    int l = readLeftStable();
    int r = readRightStable();

    char detail[24];
    snprintf(detail, sizeof(detail), "L%d R%d", l, r);

    if (l < 0 || r < 0)     { failWith("side wall missing", detail); return false; }
    if (l > 400 || r > 400) { failWith("side wall too far", detail); return false; }

    int clearSpan = l + r + settings.robotWidthMm;
    int pitch = clearSpan + settings.wallThickMm;
    if (pitch < 120 || pitch > 450) { failWith("pitch out of range", detail); return false; }

    char b[24];
    snprintf(b, sizeof(b), "cell pitch %dmm", pitch);
    uiShow("CAL 2/2 OK", detail, b);
    delay(2500);

    // We use the SUM, so being off-centre does not skew the result. A big
    // imbalance usually means the robot is crooked, so just warn.
    int diff = (l > r) ? (l - r) : (r - l);
    if (diff > 60) {
        uiShow("NOTE", "robot looks crooked", "result still valid");
        delay(2000);
    }

    *out = pitch;
    return true;
}

void autoCalibrate() {
    float tpm = settings.ticksPerMm;
    int pitch = settings.cellPitchMm;

    if (!measureTicksPerMm(&tpm)) return;
    if (!measureCellPitch(&pitch)) return;

    settingsDeriveFromGeometry(pitch, tpm);

    char a[24], b[24], c[24];
    snprintf(a, sizeof(a), "cell %dmm", settings.cellPitchMm);
    snprintf(b, sizeof(b), "ticks/cell %ld", (long)settings.ticksPerCell);
    snprintf(c, sizeof(c), "wall<%d stop%d", settings.wallThresholdMm, settings.frontStopMm);
    uiShow("CALIBRATED", a, b, c);
    delay(4000);

    if (settingsPersistenceAvailable()) {
        uiShow("SAVE TO FLASH?", "B2=save B1=skip");
        while (true) {
            watchdogKick();
            if (btn1Pressed()) { uiWaitButtonsReleased(); break; }
            if (btn2Pressed()) {
                uiWaitButtonsReleased();
                bool sv = settingsSave();
                uiShow("SETTINGS", sv ? "saved to flash" : "SAVE FAILED");
                delay(2000);
                break;
            }
            delay(5);
        }
    }
    uiWaitButtonsReleased();
}