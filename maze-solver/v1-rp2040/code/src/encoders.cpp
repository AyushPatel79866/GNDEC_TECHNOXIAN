#include <Arduino.h>
#include "config.h"
#include "encoders.h"

static volatile int32_t gLeftCount = 0;
static volatile int32_t gRightCount = 0;

static void leftEncoderISR() {
    if (digitalRead(LEFT_ENC_C1) == digitalRead(LEFT_ENC_C2)) gLeftCount++;
    else gLeftCount--;
}

static void rightEncoderISR() {
    if (digitalRead(RIGHT_ENC_C1) == digitalRead(RIGHT_ENC_C2)) gRightCount++;
    else gRightCount--;
}

void encodersInit() {
    pinMode(LEFT_ENC_C1, INPUT_PULLUP);
    pinMode(LEFT_ENC_C2, INPUT_PULLUP);
    pinMode(RIGHT_ENC_C1, INPUT_PULLUP);
    pinMode(RIGHT_ENC_C2, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(LEFT_ENC_C1), leftEncoderISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_C1), rightEncoderISR, CHANGE);
    resetEncoders();
}

void resetEncoders() {
    noInterrupts();
    gLeftCount = 0;
    gRightCount = 0;
    interrupts();
}

int32_t leftTicks() {
    noInterrupts();
    int32_t v = gLeftCount;
    interrupts();
#if LEFT_ENC_INVERT
    v = -v;
#endif
    return v;
}

int32_t rightTicks() {
    noInterrupts();
    int32_t v = gRightCount;
    interrupts();
#if RIGHT_ENC_INVERT
    v = -v;
#endif
    return v;
}