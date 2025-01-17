#include "ButtonActions.h"

//************************************************************************
//variables to keep track of the timing of recent interrupts
unsigned long button_time = 0;  
unsigned long last_button_time = 0;

const int BUTTON_PIN = 1;

bool shortPressFound = false;
bool longPressFound = false;
bool buttonDown = false;
bool ignorePress = false;
int value;
void IRAM_ATTR press() {
  button_time = millis();
  if (button_time - last_button_time < 50)
  {
    return;
  }
  Serial.println("press: ");
  last_button_time = button_time;
  if (!buttonDown) {
    buttonDown = true;
  } else {
    Serial.println("release");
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
  button_time = millis();
  value = digitalRead(BUTTON_PIN);
  if (value == 0 && !ignorePress && button_time - last_button_time > 750) {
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