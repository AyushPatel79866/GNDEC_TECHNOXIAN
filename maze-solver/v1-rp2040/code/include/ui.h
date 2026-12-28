/*
 * ui.h — On-robot user interface: 2 buttons + optional SSD1306 OLED.
 *
 * The OLED is auto-detected at 0x3C. If it is missing, every screen is still
 * mirrored to Serial, so the same menu code works with or without a display.
 *
 * Buttons are active-LOW with internal pull-ups (BTN_1_PIN / BTN_2_PIN).
 */

#ifndef UI_H_
#define UI_H_

#include <Arduino.h>

void uiInit();
bool uiHasDisplay();

// Draw up to 4 short lines (pass nullptr for unused lines).
void uiShow(const char* l1,
            const char* l2 = nullptr,
            const char* l3 = nullptr,
            const char* l4 = nullptr);

// Debounced, edge-triggered: true exactly once per physical press.
bool btn1Pressed();
bool btn2Pressed();

// True if BTN2 is STILL held down for `ms` after its press was detected.
// Call right after btn2Pressed() returns true to distinguish tap vs hold.
bool btn2Held(unsigned int ms);

void uiWaitButtonsReleased();

#endif /* UI_H_ */