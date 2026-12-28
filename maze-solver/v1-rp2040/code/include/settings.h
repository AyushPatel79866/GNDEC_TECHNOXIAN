#ifndef SETTINGS_H_
#define SETTINGS_H_

#include <Arduino.h>

/*
 * Three kinds of numbers live here:
 *   ROBOT constants - properties of the machine. Ruler-measured once, never
 *                     change between venues.
 *   MAZE values     - properties of whatever maze you are standing in.
 *                     DERIVED by Auto-calibrate, never typed in.
 *   MAZE LAYOUT     - how many cells and where the goal is. Set by hand,
 *                     because no sensor can tell you the size of a maze you
 *                     have not explored yet.
 */
struct Settings {
    // ---- maze-derived (Auto-calibrate writes these) ----
    int32_t ticksPerCell;
    float   ticksPerMm;
    int     cellPitchMm;          // centre-to-centre cell spacing
    int     wallThresholdMm;
    int     frontWallThresholdMm;
    int     frontStopMm;

    // ---- robot constants ----
    int     robotWidthMm;         // left ToF lens face to right ToF lens face
    int     wallThickMm;
    int     frontOffsetMm;        // front ToF lens to centre of rotation

    // ---- tuning ----
    int     basePwm;

    // ---- maze layout ----
    int     mazeN;                // active maze is mazeN x mazeN cells
    int     goalSingle;           // 1 = single goal cell, 0 = 2x2 centre
    int     goalX;                // used when goalSingle == 1
    int     goalY;
    float turnKp;      // ADD
    float turnKd;  
};

extern Settings settings;

void settingsReset();
bool settingsSave();
bool settingsLoad();
bool settingsPersistenceAvailable();
void settingsDeriveFromGeometry(int cellPitchMm, float ticksPerMm);

// Push settings.mazeN / goal* into the flood-fill brain. Call after changing
// any of them, and once at boot.
void settingsApplyMazeLayout();

#endif /* SETTINGS_H_ */