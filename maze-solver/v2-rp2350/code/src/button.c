#include <Arduino.h>
#include "button.h"
#include "config.h"

void button_init() {
    pinMode(BUTTON_1_PIN, INPUT_PULLUP);
    pinMode(BUTTON_2_PIN, INPUT_PULLUP);
    pinMode(BUTTON_3_PIN, INPUT_PULLUP);
}

int button1_pressed() {
    return digitalRead(BUTTON_1_PIN) == LOW;  // Active low
}

int button2_pressed() {
    return digitalRead(BUTTON_2_PIN) == LOW;  // Active low
}

int button3_pressed() {
    return digitalRead(BUTTON_3_PIN) == LOW;  // Active low
}

int button_pressed() {
    return button1_pressed();  // Default to Button 1
}

/*

how to test

in main.cpp
#include "button.h"

void setup() {
    Serial.begin(115200);
    button_init();
}

void loop() {
    if (button_pressed()) {
        Serial.println("Button Pressed!");
        delay(300); // crude debounce
    }
}

*/