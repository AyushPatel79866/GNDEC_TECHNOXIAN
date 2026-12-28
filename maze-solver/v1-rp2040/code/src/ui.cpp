#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "config.h"
#include "ui.h"
#include "motion.h" // watchdogKick()

#define OLED_ADDR    0x3C
#define DEBOUNCE_MS  25

static Adafruit_SSD1306 display(128, 64, &Wire, -1);
static bool haveDisplay = false;

static bool last1 = false, last2 = false;
static unsigned long tLast1 = 0, tLast2 = 0;

void uiInit() {
    pinMode(BTN_1_PIN, INPUT_PULLUP);
    pinMode(BTN_2_PIN, INPUT_PULLUP);

    // Probe for the OLED first: display.begin() on a missing device can hang.
    Wire.beginTransmission(OLED_ADDR);
    haveDisplay = (Wire.endTransmission() == 0);
    if (haveDisplay) {
        haveDisplay = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
    }
    if (haveDisplay) {
        display.clearDisplay();
        display.setTextColor(SSD1306_WHITE);
        display.setTextSize(1);
        display.display();
    }
}

bool uiHasDisplay() {
    return haveDisplay;
}

void uiShow(const char* l1, const char* l2, const char* l3, const char* l4) {
    if (haveDisplay) {
        display.clearDisplay();
        display.setTextColor(SSD1306_WHITE);
        display.setTextSize(1);
        const char* lines[4] = {l1, l2, l3, l4};
        for (int i = 0; i < 4; i++) {
            if (lines[i] == nullptr) continue;
            display.setCursor(0, i * 14);
            display.print(lines[i]);
        }
        display.display();
    }
    // Always mirror to serial: works with no OLED, and gives a run log.
    Serial.print("[UI] ");
    if (l1) Serial.print(l1);
    if (l2) { Serial.print(" | "); Serial.print(l2); }
    if (l3) { Serial.print(" | "); Serial.print(l3); }
    if (l4) { Serial.print(" | "); Serial.print(l4); }
    Serial.println();
}

static bool edgePressed(int pin, bool& lastState, unsigned long& tLast) {
    bool now = (digitalRead(pin) == LOW); // active LOW
    unsigned long ms = millis();
    if (now != lastState && (ms - tLast) > DEBOUNCE_MS) {
        tLast = ms;
        lastState = now;
        return now; // true only on the press edge
    }
    return false;
}

bool btn1Pressed() { return edgePressed(BTN_1_PIN, last1, tLast1); }
bool btn2Pressed() { return edgePressed(BTN_2_PIN, last2, tLast2); }

bool btn2Held(unsigned int ms) {
    if (digitalRead(BTN_2_PIN) != LOW) return false;
    unsigned long t0 = millis();
    while (digitalRead(BTN_2_PIN) == LOW) {
        watchdogKick();
        if (millis() - t0 >= ms) return true;
    }
    return false;
}

void uiWaitButtonsReleased() {
    while (digitalRead(BTN_1_PIN) == LOW || digitalRead(BTN_2_PIN) == LOW) {
        watchdogKick();
        delay(5);
    }
    last1 = false;
    last2 = false;
    delay(DEBOUNCE_MS);
}