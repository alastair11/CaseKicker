#include "ButtonActions.h"

//************************************************************************
// The interrupt only records what happened; printing and acting on it happen in idle(), in the
// main loop. (Printing from inside an interrupt can hang the ESP32.)
// Everything shared with the interrupt is volatile so the main loop always re-reads it.
volatile unsigned long last_button_time = 0;  // last accepted press or release, ms

const int BUTTON_PIN = 1;

volatile bool shortPressFound = false;
volatile bool buttonDown = false;
volatile bool ignorePress = false;  // the next release ends a long press, so it isn't a short press

void IRAM_ATTR press() {
  unsigned long now = millis();
  if (now - last_button_time < 50) {
    return;  // contact bounce
  }
  last_button_time = now;
  if (!buttonDown) {
    buttonDown = true;
  } else {
    if (ignorePress) {
      ignorePress = false;
    } else {
      shortPressFound = true;
    }
    buttonDown = false;
  }
}

void ButtonActions:: setup() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(BUTTON_PIN, press, CHANGE);
}

void ButtonActions::idle() {
  unsigned long now = millis();
  int value = digitalRead(BUTTON_PIN);
  if (value == 0 && !ignorePress && now - last_button_time > 750) {
    Serial.println("Long Press");
    ignorePress = true;
    longPressFn();
  }
  if (value == 1) {
    buttonDown = false;
  }

  if (shortPressFound) {
    shortPressFound = false;
    Serial.println("Short Press");
    shortPressFn();
  }
}
