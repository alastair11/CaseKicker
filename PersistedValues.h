#ifndef PERSISTED_VALUES
#define PERSISTED_VALUES

// include library to read and write from flash memory
#include <EEPROM.h>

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

    if (totalCount == 0xFFFFFFFF) {
      resetValues();
      setTotalCount(0);
    }
  }

  void resetValues() {
    setTriggerAngle(110); 
    setBottomAngle(20);
    setDeployAngle(125);
    setDwellTime(200);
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
  float triggerAngle;
  float bottomAngle;
  int deployAngle;
  unsigned int dwellTime;
  unsigned int totalCount;

  const unsigned int TRIGGER_ANGLE_ADDR = 0x0;
  const unsigned int TOTAL_COUNT_ADDR = TRIGGER_ANGLE_ADDR + sizeof(triggerAngle);
  const unsigned int BOTTOM_ANGLE_ADDR = TOTAL_COUNT_ADDR + sizeof(totalCount); 
  const unsigned int DEPLOY_ANGLE_ADDR = BOTTOM_ANGLE_ADDR + sizeof(bottomAngle);
  const unsigned int DWELL_TIME_ADDR = DEPLOY_ANGLE_ADDR + sizeof(deployAngle);
  const unsigned int EEPROM_SIZE = DWELL_TIME_ADDR + sizeof(dwellTime);
};

#endif // BUTTON_ACTIONS

