// Minimal Arduino.h stub for host-side testing/syntax-checking.
// Used by host_test/sim.cpp (brain simulation) and for g++ -fsyntax-only
// checks of hardware-facing modules. NOT used on the robot.
#pragma once
#include <cstdint>
#include <cstdlib>

#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define LOW 0
#define HIGH 1
#define CHANGE 2
#define RISING 3
#define FALLING 4

inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return 0; }
inline void analogWrite(int, int) {}
inline void delay(unsigned long) {}
inline void delayMicroseconds(unsigned int) {}
inline unsigned long millis() { return 0; }
inline unsigned long micros() { return 0; }
inline int digitalPinToInterrupt(int pin) { return pin; }
inline void attachInterrupt(int, void (*)(), int) {}
inline void noInterrupts() {}
inline void interrupts() {}

struct HostSerial {
    void begin(unsigned long) {}
    int available() { return 0; }
    int read() { return -1; }
    template <typename T> void print(const T&) {}
    template <typename T> void println(const T&) {}
    void println() {}
};
inline HostSerial Serial;
