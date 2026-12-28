#ifndef SENSORS_H_
#define SENSORS_H_

#include <Arduino.h>

bool sensorsInit();
bool sensorsOk();

// Raw distances in mm, or -1 when out of range / invalid (= no wall).
int readFrontMm();
int readLeftMm();
int readRightMm();

// Median-of-9: slower but outlier-free. Calibration only.
int readFrontStable();
int readLeftStable();
int readRightStable();

// Wall booleans using the RUNTIME thresholds (what the brain calls).
bool wallFront();
bool wallLeft();
bool wallRight();

#endif /* SENSORS_H_ */