/*
 * encoders.h — Quadrature wheel encoders (2x decoding, interrupt on C1 CHANGE).
 *
 * Sign convention: positive ticks = wheel moving robot-forward.
 * Wiring polarity is corrected via LEFT/RIGHT_ENC_INVERT in config.h.
 */

#ifndef ENCODERS_H_
#define ENCODERS_H_

#include <Arduino.h>

void encodersInit();
void resetEncoders();

int32_t leftTicks();   // signed
int32_t rightTicks();  // signed

#endif /* ENCODERS_H_ */