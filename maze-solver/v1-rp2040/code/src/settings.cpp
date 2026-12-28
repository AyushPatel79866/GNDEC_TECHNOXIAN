#include "config.h"
#include "settings.h"
#include "flood.h"
// ---- turn gains (mirrored from motion.cpp so they persist) ----
float   turnKp;
float   turnKd;
#if __has_include(<EEPROM.h>)
#include <EEPROM.h>
#define HAVE_EEPROM 1
#else
#define HAVE_EEPROM 0
#endif

// Bumped to "MM08" because the struct grew four maze-layout fields. An old
// "MM07" blob in flash is now correctly rejected instead of being read back
// with garbage in the new members.
// Bumped to "MM09": the struct gained turnKp and turnKd.
#define SETTINGS_MAGIC 0x4D4D3039UL

Settings settings;

void settingsReset() {
    settings.ticksPerCell = (int32_t)TICKS_PER_CELL;
    settings.ticksPerMm = TICKS_PER_MM;
    settings.cellPitchMm = CELL_SIZE_MM;
    settings.wallThresholdMm = WALL_THRESHOLD_MM;
    settings.frontWallThresholdMm = FRONT_WALL_THRESHOLD_MM;
    settings.frontStopMm = FRONT_STOP_MM;
    settings.robotWidthMm = ROBOT_WIDTH_MM;
    settings.wallThickMm = WALL_THICKNESS_MM;
    settings.frontOffsetMm = FRONT_SENSOR_OFFSET_MM;
    settings.basePwm = BASE_PWM;
    settings.turnKp = TURN_KP;
    settings.turnKd = TURN_KD;

    // Competition defaults: full 16x16 with the 4-cell centre goal.
    settings.mazeN = MAZE_SIZE;
    settings.goalSingle = 0;
    settings.goalX = MAZE_SIZE / 2;
    settings.goalY = MAZE_SIZE / 2;
}

void settingsApplyMazeLayout() {
    int n = settings.mazeN;
    if (n < 2) n = 2;
    if (n > MAZE_SIZE) n = MAZE_SIZE;
    settings.mazeN = n;

    if (settings.goalSingle) {
        int gx = settings.goalX;
        int gy = settings.goalY;
        if (gx < 0) gx = 0;
        if (gy < 0) gy = 0;
        if (gx > n - 1) gx = n - 1;
        if (gy > n - 1) gy = n - 1;
        settings.goalX = gx;
        settings.goalY = gy;
        setMazeGeometry(n, gx, gy, gx, gy);
    } else {
        // Standard micromouse goal: the 2x2 block at the centre.
        setMazeGeometry(n, n / 2 - 1, n / 2 - 1, n / 2, n / 2);
    }
}

/*
 * Every maze number follows from ONE measurement: the cell pitch.
 *   front stop      = half a cell - half a wall - sensor offset
 *   front threshold = front stop + half a cell
 *   side threshold  = midway between the worst-case WALL reading and the
 *                     closest possible OPEN reading
 */
void settingsDeriveFromGeometry(int cellPitchMm, float ticksPerMm) {
    if (cellPitchMm < 120) cellPitchMm = 120;
    if (cellPitchMm > 450) cellPitchMm = 450;

    settings.cellPitchMm = cellPitchMm;
    settings.ticksPerMm = ticksPerMm;
    settings.ticksPerCell = (int32_t)(cellPitchMm * ticksPerMm + 0.5f);

    int clearSpan = cellPitchMm - settings.wallThickMm;
    int maxWall = clearSpan - settings.robotWidthMm;
    int minOpen = maxWall / 2 + settings.wallThickMm + clearSpan;

    settings.frontStopMm = cellPitchMm / 2 - settings.wallThickMm / 2
                           - settings.frontOffsetMm;
    settings.frontWallThresholdMm = settings.frontStopMm + cellPitchMm / 2;
    settings.wallThresholdMm = (maxWall + minOpen) / 2;

    if (settings.frontStopMm < 30) settings.frontStopMm = 30;
    if (settings.wallThresholdMm < 40) settings.wallThresholdMm = 40;
}

bool settingsPersistenceAvailable() { return HAVE_EEPROM; }

bool settingsSave() {
#if HAVE_EEPROM
    EEPROM.begin(512);
    uint32_t magic = SETTINGS_MAGIC;
    EEPROM.put(0, magic);
    EEPROM.put((int)sizeof(magic), settings);
    bool ok = EEPROM.commit();
    EEPROM.end();
    return ok;
#else
    return false;
#endif
}

bool settingsLoad() {
#if HAVE_EEPROM
    EEPROM.begin(512);
    uint32_t magic = 0;
    EEPROM.get(0, magic);
    if (magic != SETTINGS_MAGIC) { EEPROM.end(); return false; }
    Settings tmp;
    EEPROM.get((int)sizeof(magic), tmp);
    EEPROM.end();
    if (tmp.ticksPerCell < 200 || tmp.ticksPerCell > 20000) return false;
    if (tmp.cellPitchMm < 100 || tmp.cellPitchMm > 500) return false;
    if (tmp.mazeN < 2 || tmp.mazeN > MAZE_SIZE) return false;
    if (tmp.turnKp < 0.1f || tmp.turnKp > 30.0f) return false;
if (tmp.turnKd < 0.0f || tmp.turnKd > 5.0f)  return false;
    settings = tmp;
    return true;
#else
    return false;
#endif
}