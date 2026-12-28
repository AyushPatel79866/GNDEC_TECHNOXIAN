#ifndef DISPLAY_H
#define DISPLAY_H

#include <Adafruit_SSD1306.h>
#include <Wire.h>

extern Adafruit_SSD1306 display;

void initDisplay();
void updateDisplay(float v0, float i0, float v1, float i1, const String& l, const String& r, const String& f, bool charging);
void displayStatus(const String& header, const String& line1, const String& line2, const String& line3 = "");

#endif