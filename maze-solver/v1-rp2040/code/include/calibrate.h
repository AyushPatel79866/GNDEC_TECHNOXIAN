#ifndef CALIBRATE_H_
#define CALIBRATE_H_

// Measures ticks/mm against a wall, then cell pitch from the side walls, then
// derives every maze-dependent setting. Button-driven, no laptop needed.
void autoCalibrate();

#endif /* CALIBRATE_H_ */