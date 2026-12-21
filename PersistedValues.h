#ifndef PERSISTED_VALUES
#define PERSISTED_VALUES

// include library to read and write from flash memory
#include <EEPROM.h>
#include "Presses.h"

class PersistedValues {
public:
  PersistedValues() {
    
  };

  void setup() {
    EEPROM.begin(EEPROM_SIZE);
    EEPROM.get(TRIGGER_ANGLE_ADDR, triggerAngle);
    EEPROM.get(TOTAL_COUNT_ADDR, totalCount);
    EEPROM.get(BOTTOM_ANGLE_ADDR, bottomAngle);
    EEPROM.get(DWELL_TIME_ADDR, dwellTime);
    EEPROM.get(DEPLOY_ANGLE_ADDR, deployAngle);
    EEPROM.get(ANGLE_SCHEME_ADDR, angleScheme);
    EEPROM.get(PRESS_MODEL_ADDR, pressModel);

    if (pressModel >= (uint32_t) NUM_PRESS_MODELS) {
      // Never chosen (new unit, or updated from firmware with the press fixed at compile time).
      pressModel = DEFAULT_PRESS_MODEL;
      EEPROM.put(PRESS_MODEL_ADDR, pressModel);
      EEPROM.commit();
    }

    if (totalCount == 0xFFFFFFFF) {
      resetValues();
      setTotalCount(0);
    } else if (angleScheme == ANGLE_SCHEME_ARM_UP) {
      // Firmware 1.1-1.3 (and 2.0) measure angles from the arm-up position, so its saved angles
      // mean something else here: go back to the press's starting angles, keep everything else.
      Serial.println("Saved angles were from arm-up firmware: using the press's starting angles");
      resetPressAngles();
    } else if (angleScheme != ANGLE_SCHEME_FIXED) {
      // Firmware 1.0 saved fixed angles already (it didn't record the scheme): keep them.
      saveAngleScheme();
    }
  }

  // Kick and re-arm angles back to the press's starting values.
  void resetPressAngles() {
    setTriggerAngle(getPress().defaultTrigger);
    setBottomAngle(DEFAULT_BOTTOM_ANGLE);
    saveAngleScheme();
  }

  void resetValues() {
    EEPROM.put(TOTAL_COUNT_ADDR, 0);
    EEPROM.commit();

    setDeployAngle(getPress().defaultDeploy);
    resetPressAngles();
    setDwellTime(1000);
  }

  // The press model is kept by a factory reset: it describes the hardware, not a preference.
  const PressModel& getPress() {
    return PRESS_MODELS[pressModel];
  }

  int getPressModel() {
    return pressModel;
  }

  void setPressModel(int model) {
    if (model < 0 || model >= NUM_PRESS_MODELS) {
      return;
    }
    pressModel = model;
    Serial.printf("Press Model Saved: %s\n", getPress().name);
    EEPROM.put(PRESS_MODEL_ADDR, pressModel);
    EEPROM.commit();
    setDeployAngle(getPress().defaultDeploy);
    resetPressAngles();
  }

  void setTriggerAngle(float triggerAngle) {
    this->triggerAngle = triggerAngle;
    Serial.printf("New Trigger Angle Saved: %.4f\n", triggerAngle);
    EEPROM.put(TRIGGER_ANGLE_ADDR, triggerAngle);
    EEPROM.commit();
  }

  void setBottomAngle(float bottomAngle) {
    this->bottomAngle = bottomAngle;
    Serial.printf("New Bottom Angle Saved: %.4f\n", bottomAngle);
    EEPROM.put(BOTTOM_ANGLE_ADDR, bottomAngle);
    EEPROM.commit();
  }

  void setDeployAngle(int deployAngle) {
    this->deployAngle = deployAngle;
    EEPROM.put(DEPLOY_ANGLE_ADDR, deployAngle);
    EEPROM.commit();
  }

  void setDwellTime(unsigned int dwellTime) {
    this->dwellTime = dwellTime;
    EEPROM.put(DWELL_TIME_ADDR, dwellTime);
    EEPROM.commit();
  }

  void setTotalCount(int totalCount) {
    this->totalCount = totalCount;
    EEPROM.put(TOTAL_COUNT_ADDR, totalCount);
    EEPROM.commit();
  }

  void increaseTotalCount() {
    totalCount++;
    EEPROM.put(TOTAL_COUNT_ADDR, totalCount);
    EEPROM.commit();
  }

  float getTriggerAngle() {
    return triggerAngle;
  }

  float getBottomAngle() {
    return bottomAngle;
  }

  int getDeployAngle() {
    return deployAngle;
  }

  unsigned int getDwellTime() {
    return dwellTime;
  }

  unsigned int getTotalCount() {
    return totalCount;
  }

private:
  // Which way the saved trigger/bottom angles were measured.
  static const uint32_t ANGLE_SCHEME_FIXED = 0xA4A00001;  // sensor tilt, sensor on the back of the arm
  static const uint32_t ANGLE_SCHEME_ARM_UP = 0xA4A00002; // from the arm-up position (1.1-1.3, 2.0)

  void saveAngleScheme() {
    angleScheme = ANGLE_SCHEME_FIXED;
    EEPROM.put(ANGLE_SCHEME_ADDR, angleScheme);
    EEPROM.commit();
  }

  float triggerAngle;
  float bottomAngle;
  int deployAngle;
  unsigned int dwellTime;
  unsigned int totalCount;
  uint32_t angleScheme;  // which way the saved trigger/bottom angles were measured
  uint32_t pressModel;   // index into PRESS_MODELS

  const unsigned int TRIGGER_ANGLE_ADDR = 0x0;
  const unsigned int TOTAL_COUNT_ADDR = TRIGGER_ANGLE_ADDR + sizeof(triggerAngle);
  const unsigned int BOTTOM_ANGLE_ADDR = TOTAL_COUNT_ADDR + sizeof(totalCount); 
  const unsigned int DEPLOY_ANGLE_ADDR = BOTTOM_ANGLE_ADDR + sizeof(bottomAngle);
  const unsigned int DWELL_TIME_ADDR = DEPLOY_ANGLE_ADDR + sizeof(deployAngle);
  // New values go on the end so settings already saved on a device keep their addresses.
  const unsigned int ANGLE_SCHEME_ADDR = DWELL_TIME_ADDR + sizeof(dwellTime);
  const unsigned int PRESS_MODEL_ADDR = ANGLE_SCHEME_ADDR + sizeof(angleScheme);
  const unsigned int EEPROM_SIZE = PRESS_MODEL_ADDR + sizeof(pressModel);
};

#endif // BUTTON_ACTIONS

