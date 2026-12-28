// =====================================================================
// main.cpp - Phase 7.1: COMPETITION FIRMWARE (self-calibrating,
//                        runtime-selectable maze size and goal)
//   Upload : pio run -e pico -t upload
//
// WHY MAZE DIMENSIONS DO NOT MATTER
//   1. Auto-calibrate MEASURES ticks/mm and cell pitch on the actual maze.
//   2. Maze size and goal are RUNTIME settings, so a 3x3 practice maze and
//      the 16x16 competition maze run the same binary. This matters because
//      you cannot reflash after the maze is revealed.
//   3. moveOneCell() re-anchors to the physical wall after every cell, so
//      odometry error cannot accumulate over a run.
//   4. Turns use the gyro, which is geometry-independent by nature.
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
#include "flood.h"
#include "sensors.h"
#include "motors.h"
#include "encoders.h"
#include "motion.h"
#include "ui.h"
#include "calibrate.h"

// ---------------------------------------------------------------- maze state
static struct wall_maze wm;
static struct dist_maze dm;
static struct stack st;
static struct coor pos;
static struct coor startCoor;
static int heading = NORTH;
static bool mapped = false;

// ------------------------------------------------- start corners (runtime)
// Finals use a random start corner, and the corner coordinates depend on the
// maze size, so these are rebuilt whenever the maze size changes.
#define CORNER_COUNT 4
static char cornerLabel[CORNER_COUNT][22];
static const char* CORNER_PTR[CORNER_COUNT];
static int CORNER_X[CORNER_COUNT];
static int CORNER_Y[CORNER_COUNT];
static int CORNER_DIR[CORNER_COUNT];
static int startCorner = 0;

static void buildCorners() {
    int n = settings.mazeN;
    static const char* dirName[4] = { "N", "E", "S", "W" };

    CORNER_X[0] = 0;     CORNER_Y[0] = 0;     CORNER_DIR[0] = NORTH; // SW
    CORNER_X[1] = n - 1; CORNER_Y[1] = 0;     CORNER_DIR[1] = NORTH; // SE
    CORNER_X[2] = n - 1; CORNER_Y[2] = n - 1; CORNER_DIR[2] = SOUTH; // NE
    CORNER_X[3] = 0;     CORNER_Y[3] = n - 1; CORNER_DIR[3] = SOUTH; // NW

    static const char* tag[CORNER_COUNT] = { "SW", "SE", "NE", "NW" };
    for (int i = 0; i < CORNER_COUNT; i++) {
        snprintf(cornerLabel[i], sizeof(cornerLabel[i]), "%s (%d,%d) fc %s",
                 tag[i], CORNER_X[i], CORNER_Y[i], dirName[CORNER_DIR[i]]);
        CORNER_PTR[i] = cornerLabel[i];
    }
    if (startCorner >= CORNER_COUNT) startCorner = 0;
}

// Push the layout into the brain and rebuild the corner list together, so the
// two can never disagree.
static void applyMazeLayout() {
    settingsApplyMazeLayout();
    buildCorners();
    mapped = false; // any previous map belongs to a different maze
}
static const char* const MODE_NAMES[] = {
    "1 AUTO-CALIBRATE",
    "2 EXPLORE run",
    "3 SPEED run",
    "4 Return to start",
    "5 Motion test",
    "6 Sensor check",
    "7 Settings"
};
#define MODE_COUNT 7
static_assert(sizeof(MODE_NAMES)/sizeof(MODE_NAMES[0]) == MODE_COUNT,
              "MODE_NAMES out of sync with MODE_COUNT");
// ---------------------------------------------------------------- menus
static const char* SETTING_NAMES[] = {
    "Cell pitch mm",   // 0 - editing this re-derives everything
    "TicksPerCell",    // 1
    "Side wall mm",    // 2
    "Front wall mm",   // 3
    "Front stop mm",   // 4
    "Robot width mm",  // 5 - robot constant
    "Wall thick mm",   // 6
    "Front offset mm", // 7 - robot constant
    "Cruise PWM",      // 8
    "TurnKp x10",      // 9
    "TurnKd x100",     // 10 - NEW. 15 means 0.15
    "Maze size N",     // 11 - 3 for practice, 16 for competition
    "Goal 1 cell?",    // 12 - 1 = single cell, 0 = 2x2 centre
    "Goal X",          // 13
    "Goal Y",          // 14
    "SAVE to flash",   // 15
    "Reset defaults",  // 16
};
static const int SETTING_COUNT = 17;
#define SETTING_SAVE  15
#define SETTING_RESET 16

// A wrong index here is silent at runtime and very confusing to debug,
// so let the compiler catch it instead.
static_assert(sizeof(SETTING_NAMES) / sizeof(SETTING_NAMES[0]) == SETTING_COUNT,
              "SETTING_NAMES length must equal SETTING_COUNT");

static long settingGet(int i) {
    switch (i) {
        case 0:  return (long)settings.cellPitchMm;
        case 1:  return (long)settings.ticksPerCell;
        case 2:  return (long)settings.wallThresholdMm;
        case 3:  return (long)settings.frontWallThresholdMm;
        case 4:  return (long)settings.frontStopMm;
        case 5:  return (long)settings.robotWidthMm;
        case 6:  return (long)settings.wallThickMm;
        case 7:  return (long)settings.frontOffsetMm;
        case 8:  return (long)settings.basePwm;
        case 9:  return (long)(turnKp * 10.0f + 0.5f);
        case 10: return (long)(turnKd * 100.0f + 0.5f);
        case 11: return (long)settings.mazeN;
        case 12: return (long)settings.goalSingle;
        case 13: return (long)settings.goalX;
        case 14: return (long)settings.goalY;
        default: return 0;
    }
}

static void settingAdd(int i, int dir) {
    switch (i) {
        case 0:
            // One number retunes the whole robot.
            settingsDeriveFromGeometry(settings.cellPitchMm + dir * 5,
                                       settings.ticksPerMm);
            break;
        case 1:
            settings.ticksPerCell += dir * 10;
            if (settings.ticksPerCell < 200) settings.ticksPerCell = 200;
            if (settings.ticksPerCell > 20000) settings.ticksPerCell = 20000;
            break;
        case 2:
            settings.wallThresholdMm += dir * 5;
            if (settings.wallThresholdMm < 20) settings.wallThresholdMm = 20;
            if (settings.wallThresholdMm > 500) settings.wallThresholdMm = 500;
            break;
        case 3:
            settings.frontWallThresholdMm += dir * 5;
            if (settings.frontWallThresholdMm < 20) settings.frontWallThresholdMm = 20;
            if (settings.frontWallThresholdMm > 600) settings.frontWallThresholdMm = 600;
            break;
        case 4:
            settings.frontStopMm += dir * 5;
            if (settings.frontStopMm < 30) settings.frontStopMm = 30;
            if (settings.frontStopMm > 200) settings.frontStopMm = 200;
            break;
        case 5:
            settings.robotWidthMm += dir;
            if (settings.robotWidthMm < 30) settings.robotWidthMm = 30;
            if (settings.robotWidthMm > 200) settings.robotWidthMm = 200;
            break;
        case 6:
            settings.wallThickMm += dir;
            if (settings.wallThickMm < 1) settings.wallThickMm = 1;
            if (settings.wallThickMm > 60) settings.wallThickMm = 60;
            break;
        case 7:
            settings.frontOffsetMm += dir;
            if (settings.frontOffsetMm < -50) settings.frontOffsetMm = -50;
            if (settings.frontOffsetMm > 100) settings.frontOffsetMm = 100;
            break;
        case 8:
            settings.basePwm += dir * 5;
            if (settings.basePwm < MIN_PWM) settings.basePwm = MIN_PWM;
            if (settings.basePwm > 255) settings.basePwm = 255;
            break;
                case 9:
            turnKp += dir * 0.5f;
            if (turnKp < 0.5f) turnKp = 0.5f;
            if (turnKp > 20.0f) turnKp = 20.0f;
            settings.turnKp = turnKp;
            break;
        case 10:
            turnKd += dir * 0.01f;
            if (turnKd < 0.0f) turnKd = 0.0f;   // 0 disables D entirely
            if (turnKd > 2.0f) turnKd = 2.0f;
            settings.turnKd = turnKd;
            break;
        case 11:
            settings.mazeN += dir;
            if (settings.mazeN < 2) settings.mazeN = 2;
            if (settings.mazeN > MAZE_SIZE) settings.mazeN = MAZE_SIZE;
            applyMazeLayout();
            break;
        case 12:
            settings.goalSingle = settings.goalSingle ? 0 : 1;
            applyMazeLayout();
            break;
        case 13:
            settings.goalX += dir;
            applyMazeLayout(); // clamps into range for us
            break;
        case 14:
            settings.goalY += dir;
            applyMazeLayout();
            break;
        default:
            break;
    }
}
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
        if (btn1Pressed()) { idx = (idx + 1) % count; redraw = true; }
        if (btn2Pressed()) {
            if (btn2Held(700)) { uiWaitButtonsReleased(); return -1; }
            uiWaitButtonsReleased();
            return idx;
        }
        delay(5);
    }
}

static void editSetting(int i) {
    if (i == SETTING_RESET) {
        settingsReset();
        applyMazeLayout();
        uiShow("SETTINGS", "defaults restored");
        delay(1200);
        return;
    }
    if (i == SETTING_SAVE) {
        bool sv = settingsSave();
        uiShow("SETTINGS", sv ? "saved to flash" : "not supported");
        delay(1500);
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
            if (idx >= SETTING_SAVE) snprintf(val, sizeof(val), "tap BTN2");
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

// Live distances + wall booleans, and a scan-rate readout.
static void sensorCheck() {
    unsigned long t0 = millis();
    unsigned long scans = 0;
    unsigned long tScan = millis();
    while (millis() - t0 < 15000) {
        watchdogKick();
        int f = readFrontMm(), l = readLeftMm(), r = readRightMm();
        scans++;
        char a[24], b[24], c[24];
        snprintf(a, sizeof(a), "F%d L%d R%d", f, l, r);
        snprintf(b, sizeof(b), "wall F%d L%d R%d",
                 wallFront() ? 1 : 0, wallLeft() ? 1 : 0, wallRight() ? 1 : 0);
        snprintf(c, sizeof(c), "%lums/scan",
                 (unsigned long)((millis() - tScan) / (scans ? scans : 1)));
        uiShow("SENSOR CHECK", a, b, c);
    }
}

// ---------------------------------------------------------------- body
// (the functions flood.cpp declares extern and calls)

// Creep until the front sensor reads targetMm. THIS is the odometry re-sync:
// position becomes a function of the real wall, not of tick counts.
static void alignToFrontWall(int targetMm) {
    const int tol = 8;
    const int pwm = MIN_PWM + 10;
    unsigned long t0 = millis();
    while (millis() - t0 < 1500) { // bounded: never creeps forever
        watchdogKick();
        int d = readFrontMm();
        if (d < 0) break;                    // lost the wall: leave as-is
        int err = d - targetMm;              // + = too far away
        if (err > -tol && err < tol) break;  // close enough
        if (err > 0) driveMotors(pwm, pwm);
        else driveMotors(-pwm, -pwm);
        delay(35);
        stopMotors();
        delay(50);                           // settle before re-reading
    }
    stopMotors();
}

void moveOneCell() {
    watchdogKick();

    // Is there a wall ahead of us BEFORE we start moving?
    bool frontWall = false;
    if (sensorsOk()) {
        int d0 = readFrontMm();
        frontWall = (d0 >= 0 && d0 < settings.frontWallThresholdMm);
    }

    if (!frontWall) {
        // Open corridor: nothing to hit, go at full speed in one shot.
        driveStraightTicks(settings.ticksPerCell);
    } else {
        // Wall ahead: creep in quarter-cell chunks and check the gap between
        // each one. Slower, but it is physically incapable of ramming.
        int32_t chunk = settings.ticksPerCell / 4;
        if (chunk < 50) chunk = 50;
        int32_t done = 0;
        while (done < settings.ticksPerCell) {
            watchdogKick();
            int d = readFrontMm();
            if (d >= 0 && d <= settings.frontStopMm) break;   // close enough
            int32_t step = settings.ticksPerCell - done;
            if (step > chunk) step = chunk;
            driveStraightTicks(step);
            stopMotors();
            done += step;
            delay(40);                                        // let it settle
        }
    }

    // Final precise alignment against the wall (the odometry re-sync).
    if (sensorsOk()) {
        int d = readFrontMm();
        if (d >= 0 && d < settings.frontWallThresholdMm) {
            alignToFrontWall(settings.frontStopMm);
        }
    }
}
void leftTurn()  { turnLeft90(); }
void rightTurn() { turnRight90(); }
void uTurn()     { turnAround(); }

void showCoor(int x, int y) {
    char line[24];
    snprintf(line, sizeof(line), "cell %d,%d", x, y);
    uiShow("RUNNING", line);
}

// ---------------------------------------------------------------- runs
static bool prepareStart(const char* what) {
    int c = pickFromList("START CORNER", CORNER_PTR, CORNER_COUNT, startCorner);
    if (c < 0) return false;
    startCorner = c;
    if (!confirmAndCountdown(what)) return false;

    init_coor(&startCoor, CORNER_X[startCorner], CORNER_Y[startCorner]);
    pos = startCoor;
    heading = CORNER_DIR[startCorner];
    resetYaw();
    return true;
}

static void exploreRun() {
    if (!prepareStart("EXPLORE RUN")) return;

    init_wall_maze(&wm);
    init_distance_maze(&dm, &startCoor, 1); // 1 = flood toward the goal
    st.index = 0;

    scanWalls(&wm, &pos, heading);          // scan start cell BEFORE moving
    wm.cells[pos.x][pos.y].visited = true;

    heading = floodFill(&dm, &pos, &wm, 0, heading, &st);
    stopMotors();

    if (heading == UNKNOWN) {
        uiShow("EXPLORE", "NO PATH FOUND", "check maze size");
    } else {
        char line[24];
        snprintf(line, sizeof(line), "at %d,%d", pos.x, pos.y);
        uiShow("EXPLORE DONE", "reached goal", line);
        mapped = true;
    }
    delay(2500);
    uiWaitButtonsReleased();
}

static void returnRun() {
    if (!mapped) {
        uiShow("RETURN", "explore first!");
        delay(1800);
        return;
    }
    if (!confirmAndCountdown("RETURN TO START")) return;

    init_distance_maze(&dm, &startCoor, 0); // 0 = flood toward startCoor
    st.index = 0;
    heading = logicalFlood(&dm, &pos, &wm, 1, heading, &st);
    if (heading == UNKNOWN) {
        uiShow("RETURN", "no known path");
        delay(2000);
        return;
    }
    shortestPath(&dm, &pos, &wm, 1, heading, &st);
    stopMotors();

    // shortestPath does not report the final heading, so re-place by hand.
    heading = CORNER_DIR[startCorner];
    uiShow("BACK AT START", "re-place robot", "facing start dir");
    delay(2500);
    uiWaitButtonsReleased();
}

static void speedRun() {
    if (!mapped) {
        uiShow("SPEED RUN", "explore first!");
        delay(1800);
        return;
    }
    if (!prepareStart("SPEED RUN")) return;

    init_distance_maze(&dm, &startCoor, 1);
    st.index = 0;
    heading = logicalFlood(&dm, &pos, &wm, 1, heading, &st);
    if (heading == UNKNOWN) {
        uiShow("SPEED RUN", "no known path", "re-explore");
        delay(2000);
        return;
    }

    unsigned long t0 = millis();
    shortestPath(&dm, &pos, &wm, 1, heading, &st);
    stopMotors();
    unsigned long secs = (millis() - t0) / 1000;

    char line[24];
    snprintf(line, sizeof(line), "%lu s", secs);
    uiShow("SPEED RUN DONE", line);
    delay(2500);
    uiWaitButtonsReleased();
}

// One cell + left 90 + right 90: the pre-run health check.
static void motionTest() {
    if (!confirmAndCountdown("MOTION TEST")) return;
    uiShow("MOTION TEST", "drive 1 cell");
    resetEncoders();
    moveOneCell();
    int32_t ticks = (leftTicks() + rightTicks()) / 2;
    char line[24], line2[24];
    snprintf(line, sizeof(line), "%ld mm",
             (long)(ticks / (settings.ticksPerMm > 0.1f ? settings.ticksPerMm : 1.0f)));
    snprintf(line2, sizeof(line2), "front %dmm", readFrontMm());
    uiShow("MOTION TEST", "cell done", line, line2);
    delay(2500);
    if (gyroAvailable()) {
        turnLeft90();
        delay(400);
        turnRight90();
    }
    uiShow("MOTION TEST", "done");
    delay(1500);
    uiWaitButtonsReleased();
}

// ---------------------------------------------------------------- setup/loop
void setup() {
    Serial.begin(115200);
    unsigned long t0 = millis();
    while (!Serial && millis() - t0 < 8000) { delay(10); }
    delay(300);
    watchdogStart(); // 3s hang -> reboot -> motors stop

    Wire.begin();
    Wire.setClock(400000);

    uiInit();
    uiShow("MICROMOUSE", "booting...");

    // Compiled-in defaults first, then override with anything calibrated at
    // the venue and saved to flash. Survives a battery swap.
    settingsReset();
    bool restored = settingsLoad();
    // settings is the source of truth on boot; push the gains into the
// globals that turnDegrees() actually reads.
turnKp = settings.turnKp;
turnKd = settings.turnKd;
    applyMazeLayout();

    motorsInit();
    encodersInit();

    bool tof = sensorsInit();
    uiShow("MICROMOUSE", tof ? "ToF OK" : "ToF FAIL", "gyro cal: hold still");

    bool gyro = false;
    for (int attempt = 1; attempt <= 4 && !gyro; attempt++) {
        gyro = motionInit();
        if (!gyro) delay(300);
    }

    char line[24], line2[24], line3[24];
    snprintf(line, sizeof(line), "ToF %s gyro %s", tof ? "ok" : "BAD",
             gyro ? "ok" : "BAD");
    snprintf(line2, sizeof(line2), "cell %dmm %s", settings.cellPitchMm,
             restored ? "saved" : "default");
    if (settings.goalSingle) {
        snprintf(line3, sizeof(line3), "maze %d goal %d,%d", settings.mazeN,
                 settings.goalX, settings.goalY);
    } else {
        snprintf(line3, sizeof(line3), "maze %d goal 2x2", settings.mazeN);
    }
    uiShow("READY", line, line2, line3);
    delay(2500);
    uiWaitButtonsReleased();
}

void loop() {
    watchdogKick();
    int mode = pickFromList("MAIN MENU", MODE_NAMES, MODE_COUNT, 0);
    switch (mode) {
        case 0: autoCalibrate(); break;
        case 1: exploreRun(); break;
        case 2: speedRun(); break;
        case 3: returnRun(); break;
        case 4: motionTest(); break;
        case 5: sensorCheck(); break;
        case 6: settingsMenu(); break;
        default: break;
    }
}