#include <ESP32Servo.h>

#include <Adafruit_NeoPixel.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#include "Mpu.h"
#include "Pages.h"
#include "ButtonActions.h"
#include "PersistedValues.h"
#include "BleLink.h"
#include <esp_ota_ops.h>

// Bump this for every release. The app reads it from the kicker, and finds the same text inside an
// update file to check that the file is Case Kicker firmware.
#define FIRMWARE_VERSION "1.2.0"
const char FIRMWARE_ID[] = "CASEKICKER-FW:" FIRMWARE_VERSION ";";

#define PIN_WS2812B 21  // The ESP32 pin GPIO16 connected to WS2812B
#define NUM_PIXELS 1    // The number of LEDs (pixels) on WS2812B LED strip

Adafruit_NeoPixel ws2812b(NUM_PIXELS, PIN_WS2812B, NEO_GRB + NEO_KHZ800);

#define SCREEN_WIDTH 128 // OLED display width, in pixels
#define SCREEN_HEIGHT 64 // OLED display height, in pixels
#define OLED_RESET     -1 // Reset pin # (or -1 if sharing Arduino reset pin)
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire1, OLED_RESET);

Mpu mpu(errorFn);
ButtonActions buttonActions(shortPress, longPress);
Servo servo;  
PersistedValues values;
BleLink ble;

Page pages[] = {
  {.name = "Main Page", .drawFn = drawDefaultScreen, .executeFn = turnOff },
  {.name = "Bluetooth", .drawFn = drawBluetooth, .executeFn = toggleBluetooth },
  {.name = "Trigger Angle", .drawFn = drawTriggerAngleScreen, .executeFn = saveNewAngleFn },
  {.name = "Bottom Angle", .drawFn = drawBottomAngleScreen, .executeFn = saveBottomAngleFn },
  {.name = "Deploy Angle", .drawFn = drawDeployScreen, .executeFn = saveDeployAngleFn },
  {.name = "Deploy Time", .drawFn = drawDwellTimeScreen, .executeFn = saveDwellTimeFn },
  {.name = "Factory Reset", .drawFn = drawFactoryReset, .executeFn = factoryReset },
  {.name = "Odometer", .drawFn = drawOdometer, .executeFn = stub },
  {.name = "Error", .drawFn = drawError, .executeFn = reset }, // Keep this last...
  {.name = "Off", .drawFn = drawOff, .executeFn = turnOn }
};

const int numPages = sizeof(pages) / sizeof(Page);
int currentPageNum = 0;
Page& currentPage = pages[currentPageNum];

int pos = 0;  // variable to store the servo position

// Recommended PWM GPIO pins on the ESP32 include 2,4,12-19,21-23,25-27,32-33
const int SERVO_PIN = 2;
const int SERVO_MIN = 800;
const int SERVO_MAX = 2400;

const int ARM_UNDEPLOY_POS = 4;
const int LESS_THAN = 0;
const int GREATER_THAN = 1;

const unsigned long print_ms = 100; //print angles every "print_ms" milliseconds
unsigned long now_ms, last_ms = 0; //millis() timers
unsigned long indicatorTime = 0;

int totalKnocks = 0;
bool goingDown = true;
int menuAngle = 0;
bool errorFound = false;
bool on = true;
bool restartCycle = false;  // set when the angles change, so loop() starts again with the new ones
bool kicking = false;       // the kicker arm is out

void resetKnocks() {
  totalKnocks = 0;
}

//************************************************************************

void setup() {
  Serial.begin(115200);
  
  // Allow allocation of all timers
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  servo.setPeriodHertz(50);                       // standard 50 hz servo
  servo.attach(SERVO_PIN, SERVO_MIN, SERVO_MAX);  // attaches the servo on pin 18 to the servo object
  // using default min/max of 1000us and 2000us
  // different servos may require different min/max settings
  // for an accurate 0 to 180 sweep

  values.setup();

  // The screen comes up first so it can show the calibration message.
  Wire1.begin(8, 9);
  ws2812b.begin();
  ws2812b.clear();

  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) { 
    Serial.println(F("SSD1306 allocation failed"));
    for(;;); // Don't proceed, loop forever
  }
  drawCalibrating(false);
  orange();

  // Gyro calibration, then the arm-up reference all arm angles are measured from. If the arm won't
  // keep still, ask for that and try again; on the third try take the position as it is.
  mpu.setup();
  ArmCapture capture = mpu.captureArmUp(false);
  for (int tries = 1; capture == ARM_MOVING && tries < 3; tries++) {
    Serial.println("Arm moving during calibration, trying again");
    drawCalibrating(true);
    capture = mpu.captureArmUp(tries == 2);
  }
  if (capture == ARM_CAPTURED) {
    Serial.println("Arm up position captured");
  } else {
    Serial.println("Arm up position NOT captured: sensor not responding");
  }
  buttonActions.setup();

  servo.attach(SERVO_PIN, SERVO_MIN, SERVO_MAX);
  setServoPosition(ARM_UNDEPLOY_POS);
  loopForMs(values.getDwellTime());
  Serial.println("UNDEPLOY");

  Serial.printf("New Trigger Angle Loaded: %.4f\n", values.getTriggerAngle());
  Serial.printf("Total Count: %d\n", values.getTotalCount());
  Serial.println(FIRMWARE_ID);
  markFirmwareGood();
}

// After a Bluetooth update the new firmware is on trial: if it crashes or hangs before getting here,
// the next restart goes back to the previous firmware. Reaching the end of setup() keeps it.
extern "C" bool verifyRollbackLater() {
  return true;  // tells the Arduino core to leave the decision to markFirmwareGood()
}

void markFirmwareGood() {
  const esp_partition_t* running = esp_ota_get_running_partition();
  esp_ota_img_states_t state;
  if (esp_ota_get_state_partition(running, &state) == ESP_OK && state == ESP_OTA_IMG_PENDING_VERIFY) {
    esp_ota_mark_app_valid_cancel_rollback();
    Serial.println("New firmware confirmed");
  }
}

// Swings the kicker arm out and back. The sensor keeps being read throughout (so the arm angle stays
// current), but the buttons and firmware updates wait until the kick is over.
void knockCase() {
  Serial.println("DEPLOY");
  totalKnocks++;
  kicking = true;

  values.increaseTotalCount();
  const int stepSize = 5;

  if (values.getDwellTime() > 990) {
    // Full speed: straight out
    setServoPosition(values.getDeployAngle());
    loopForMs(values.getDeployAngle() * 2);
  } else {
    // Slower: out in 5-degree steps, a little longer per step the lower the speed
    int stepTime = stepSize * 2 + (int) (40.0f * ((1000.0f - values.getDwellTime()) / 1000.0f));
    Serial.printf("Speed %d%%, %d ms per step\n", values.getDwellTime() / 10, stepTime);
    for (int pos = stepSize; pos <= values.getDeployAngle(); pos += stepSize) {
      setServoPosition(pos);
      loopForMs(stepTime);
    }
    setServoPosition(values.getDeployAngle());
    loopForMs(stepTime);
  }
  setServoPosition(ARM_UNDEPLOY_POS);
  kicking = false;
  Serial.println("UNDEPLOY");
}

const unsigned long DRAW_MS = 100;  // screen redraws 10 times a second; each one takes about 25 ms
unsigned long lastDrawMs = 0;

// One pass of everything that runs while waiting: sensor, buttons, Bluetooth and the screen.
void readMpu() {
  mpu.readMpu();
  if (!kicking) {
    buttonActions.idle();
  }
  bleIdle();
  menuAngle = abs((int) ((mpu.normalisedPitch / 130) * 100));
  if (millis() - lastDrawMs >= DRAW_MS) {
    lastDrawMs = millis();
    drawPage();
  }
}

void setColour(int r, int g, int b) {
  ws2812b.setPixelColor(0, ws2812b.Color(r, g, b));
  ws2812b.show();
}

void off() {
  setColour(0, 0, 0);
}

void orange() {
  setColour(250, 112, 0);
}

void red() {
  setColour(255, 0, 0);
}

void green() {
  setColour(0, 255, 0);
}

void blue() {
  setColour(0, 0, 255);
}

// Waits for the arm to pass an angle. Never finishes while the sensor is in error, so a disconnected
// sensor can't re-arm or kick.
void waitForPitch(float degs, int compare) {
  if (LESS_THAN == compare) {
    do {
      readMpu();
    } while (!restartCycle && (errorFound || mpu.normalisedPitch < degs));

  } else {
    do {
      readMpu();
    } while (!restartCycle && (errorFound || mpu.normalisedPitch > degs));
  }
}

void loop() {
  if (on) {
    blue();
    waitForPitch(values.getBottomAngle()+1, GREATER_THAN);
    if (restartCycle) {
      restartCycle = false;
      return;
    }
    red();
    goingDown = false;
    waitForPitch(values.getTriggerAngle()-1, LESS_THAN);
    if (restartCycle) {
      restartCycle = false;
      return;
    }
    if (!on) {
      return;
    }
    goingDown = true;
    Serial.println("DEPLOY");
    green();
    knockCase();
  } else {
    readMpu();
  }
}

void loopForMs(unsigned long sleepMs) {
  unsigned long start = millis();
  while (millis() - start < sleepMs) {
    readMpu();
  }
}

void drawDefaultScreen() {
  display.setTextSize(1);             // Normal 1:1 pixel scale
  display.setTextColor(WHITE);        // Draw white text
  display.setCursor(0,0);             // Start at top-left corner
  // Yellow
  display.println("Press the menu button to changes pages.");

  // Blue
  if (indicatorTime > 0) {
    display.setTextColor(BLACK, WHITE); 
  }
  display.setTextSize(2);
  display.print(F("Rnds:"));
  display.print(totalKnocks);
  display.setTextColor(WHITE);

  float progress = (mpu.normalisedPitch - values.getBottomAngle()) / (values.getTriggerAngle() - values.getBottomAngle());
  if (progress > 1.0) {
    progress = 1.0;
  } else if (progress < 0) {
    progress = 0.0;
  }

  const int barWidth = display.width() - 10;
  const int barHeight = 15; 
  const int barX = 5;
  const int barY = display.height() - 25;
  display.fillRect(barX, barY, barWidth * progress, barHeight, INVERSE);
  display.drawRect(barX-2, barY-2, barWidth+4, barHeight+4, INVERSE);

  display.setTextSize(1);
  display.setTextColor(INVERSE);
  display.setCursor((barWidth) / 2, barY + 3);
  display.printf("%.0f%%", progress * 100);

  display.setTextSize(2);
  display.setCursor((barWidth / 2) + 30, barY - 1); 
  if (goingDown) {
    display.write( 25 );
  } else {
    display.write( 24 ); // up
  }
  
  display.display();
}

void drawTriggerAngleScreen() {
  display.setTextSize(1);             // Normal 1:1 pixel scale
  display.setTextColor(INVERSE);        // Draw white text
  display.setCursor(0,0);             // Start at top-left corner
  // Yellow
  display.println("----TRIGGER ANGLE----");
  display.println("Hold menu button save");
  display.println("Current Angle: ");
  display.setTextSize(2);
  display.printf("%03.0f\n", mpu.normalisedPitch);
  display.setTextSize(1);  
  display.println("Saved Trigger Angle: ");
  display.setTextSize(2);
  if (indicatorTime > 0) {
    display.setTextColor(BLACK, WHITE); 
  }
  display.printf("%03.0f\n", values.getTriggerAngle());
}

void saveNewAngleFn() {
  values.setTriggerAngle(mpu.normalisedPitch);
  wiggle();
}

void drawBottomAngleScreen() {
  display.setTextSize(1);             // Normal 1:1 pixel scale
  display.setTextColor(INVERSE);        // Draw white text
  display.setCursor(0,0);             // Start at top-left corner
  // Yellow
  display.println("----BOTTOM ANGLE-----");
  display.println("Hold menu button save");
  display.println("Current Angle: ");
  display.setTextSize(2);
  display.printf("%03.0f\n", mpu.normalisedPitch);
  display.setTextSize(1);  
  display.println("Saved Bottom Angle: ");
  display.setTextSize(2);
  if (indicatorTime > 0) {
    display.setTextColor(BLACK, WHITE); 
  }
  display.printf("%03.0f\n", values.getBottomAngle());
}

void saveBottomAngleFn() {
  values.setBottomAngle(mpu.normalisedPitch);
  wiggle();
}

int deployAngle() {
  int angle = menuAngle * 3;
  if (angle > values.getPress().maxDeploy) {
    angle = values.getPress().maxDeploy;
  }
  return (int) angle;
}

void drawDeployScreen() {
  display.setTextSize(1);             // Normal 1:1 pixel scale
  display.setTextColor(INVERSE);        // Draw white text
  display.setCursor(0,0);             // Start at top-left corner
  // Yellow
  display.println("----DEPLOY ANGLE-----");
  display.println("Hold menu button save");
  display.println("New Deploy Angle: ");
  display.setTextSize(2);
  display.printf("%d\n", deployAngle());
  display.setTextSize(1);  
  display.println("Saved Deploy Angle: ");
  display.setTextSize(2);
  if (indicatorTime > 0) {
    display.setTextColor(BLACK, WHITE); 
  }
  display.printf("%d\n", values.getDeployAngle());
}

void saveDeployAngleFn() {
  values.setDeployAngle(deployAngle());
  wiggle();
}

void drawDwellTimeScreen() {
  float progress = (mpu.normalisedPitch - values.getBottomAngle()) / (values.getTriggerAngle() - values.getBottomAngle());
  if (progress > 1.0) {
    progress = 1.0;
  } else if (progress < 0) {
    progress = 0.0;
  }

  display.setTextSize(1);             // Normal 1:1 pixel scale
  display.setTextColor(INVERSE);        // Draw white text
  display.setCursor(0,0);             // Start at top-left corner
  // Yellow
  display.println("--------SPEED--------");
  display.println("Hold menu button save");
  display.println("New Speed (%): ");
  display.setTextSize(2);
  display.printf("%.0f%%\n", progress * 100);
  display.setTextSize(1);  
  display.println("Saved Speed: (%)");
  display.setTextSize(2);
  if (indicatorTime > 0) {
    display.setTextColor(BLACK, WHITE); 
  }
  display.printf("%.0f%%\n", values.getDwellTime() / 10.0f);
}

void saveDwellTimeFn() {
  float progress = (mpu.normalisedPitch - values.getBottomAngle()) / (values.getTriggerAngle() - values.getBottomAngle());
  if (progress > 1.0) {
    progress = 1.0;
  } else if (progress < 0) {
    progress = 0.0;
  }

  values.setDwellTime( (int) (progress * 1000));
  wiggle();
}

void drawOdometer() {
  display.setTextSize(1);             // Normal 1:1 pixel scale
  display.setTextColor(INVERSE);        // Draw white text
  display.setCursor(0,0);             // Start at top-left corner
  // Yellow        
  display.println("---LIFETIME ROUNDS---");
  display.println("Total over all time");
  display.println();
  display.setTextSize(2);
  display.printf("%lu\n", values.getTotalCount());
}

void drawFactoryReset() {
  display.setTextSize(1);             // Normal 1:1 pixel scale
  display.setTextColor(INVERSE);        // Draw white text
  display.setCursor(0,0);             // Start at top-left corner
  // Yellow        
   if (indicatorTime > 0) {
    display.setTextColor(BLACK, WHITE); 
  }
  display.println("----FACTORY RESET----");
  display.println();
  display.println("Hold menu button to\nreset all settings\nback to factory\ndefauls.");
}

void factoryReset() {
  values.resetValues();
  restartCycle = true;
}

void drawCalibrating(bool wasMoving) {
  display.clearDisplay();
  display.setTextColor(WHITE);
  display.setTextSize(1);             // top (yellow) band
  display.setCursor(0, 0);
  display.println(wasMoving ? "Arm moved. Again..." : "Calibrating...");
  display.setTextSize(2);
  display.setCursor(0, 18);
  display.println("Leave arm");
  display.println("   UP!");
  display.setTextSize(1);
  display.println("and keep it still.");
  display.display();
}

void stub(){}

//************************************************************************
// Bluetooth (web app)

const unsigned long BLE_STATUS_MS = 50;      // live arm angle to the app, 20 times a second
const unsigned long BLE_SETTINGS_MS = 1000;  // refresh the readable settings
unsigned long lastBleStatusMs = 0;
unsigned long lastBleSettingsMs = 0;
unsigned int bleCommandCount = 0;  // lets the app see that its command has been handled

void drawBluetooth() {
  display.setTextSize(1);             // Normal 1:1 pixel scale
  display.setTextColor(INVERSE);        // Draw white text
  display.setCursor(0,0);             // Start at top-left corner
  // Yellow
  display.println("------BLUETOOTH------");
  display.println("Hold button to turn");
  display.println("Bluetooth on or off.");
  display.setTextSize(2);
  if (indicatorTime > 0) {
    display.setTextColor(BLACK, WHITE); 
  }
  if (!ble.isOn()) {
    display.println("OFF");
  } else if (ble.isConnected()) {
    display.println("CONNECTED");
  } else {
    display.println("ON");
  }
  display.setTextColor(INVERSE);
  display.setTextSize(1);
  if (ble.isOn()) {
    display.println(ble.getName());
    // Where to find the app (21 characters fit on a line, so the address takes two)
    display.println("alastair11.github.io");
    display.print("/CaseKicker");
  }
}

void toggleBluetooth() {
  if (ble.isOn()) {
    ble.turnOff();
  } else {
    ble.turnOn();
    lastBleSettingsMs = 0;  // publish settings straight away
  }
}

void buildSettingsJson(char* out, size_t size) {
  int n = snprintf(out, size,
    "{\"seq\":%u,\"up\":%.1f,\"press\":%d,\"trigger\":%.1f,\"bottom\":%.1f,\"deploy\":%d,"
    "\"maxDeploy\":%d,\"speed\":%u,\"total\":%u,\"kicks\":%d,\"fw\":\"%s\",\"fwMax\":%u,\"presses\":[",
    bleCommandCount, ARM_UP_ANGLE, values.getPressModel(), values.getTriggerAngle(), values.getBottomAngle(),
    values.getDeployAngle(), values.getPress().maxDeploy, values.getDwellTime() / 10, values.getTotalCount(),
    totalKnocks, FIRMWARE_VERSION, firmwareSlotSize());
  for (int i = 0; i < NUM_PRESS_MODELS && n < (int) size; i++) {
    n += snprintf(out + n, size - n, "%s\"%s\"", i ? "," : "", PRESS_MODELS[i].name);
  }
  if (n < (int) size) {
    snprintf(out + n, size - n, "]}");
  }
}

// Finds "key": <number> in a flat JSON object. Returns false if the key is not there.
bool jsonNumber(const char* json, const char* key, float& out) {
  char pattern[24];
  snprintf(pattern, sizeof(pattern), "\"%s\"", key);
  const char* p = strstr(json, pattern);
  if (!p) {
    return false;
  }
  p += strlen(pattern);
  while (*p == ' ' || *p == ':') p++;
  char* end;
  float v = strtof(p, &end);
  if (end == p) {
    return false;
  }
  out = v;
  return true;
}

void applyBleCommand(const char* json) {
  Serial.printf("App command: %s\n", json);
  float v;
  if (jsonNumber(json, "press", v)) {
    values.setPressModel((int) v);
  }

  // Trigger must stay above bottom (the arm comes down past bottom, then back up past trigger).
  float trigger = values.getTriggerAngle();
  float bottom = values.getBottomAngle();
  if (jsonNumber(json, "trigger", v)) trigger = constrain(v, -90.0f, 270.0f);
  if (jsonNumber(json, "bottom", v)) bottom = constrain(v, -90.0f, 270.0f);
  if (trigger != values.getTriggerAngle() || bottom != values.getBottomAngle()) {
    if (trigger > bottom + 5) {
      values.setTriggerAngle(trigger);
      values.setBottomAngle(bottom);
      restartCycle = true;  // start waiting again with the new angles
    } else {
      Serial.println("Ignored: trigger must be at least 5 degrees above bottom");
    }
  }

  if (jsonNumber(json, "deploy", v)) {
    values.setDeployAngle(constrain((int) v, 0, values.getPress().maxDeploy));
  }
  if (jsonNumber(json, "speed", v)) {
    values.setDwellTime(constrain((int) v, 0, 100) * 10);
  }
  bleCommandCount++;
  lastBleSettingsMs = 0;  // publish the new settings straight away
}

void bleIdle() {
  if (!ble.isOn()) {
    return;
  }
  if (!kicking && ble.updateState() == UPDATE_WAITING) {
    runFirmwareUpdate();  // only returns if the update did not happen
    lastBleSettingsMs = 0;
  }

  char buf[512];
  if (ble.takeCommand(buf, BleLink::MAX_COMMAND)) {
    applyBleCommand(buf);
  }

  unsigned long now = millis();
  if (lastBleSettingsMs == 0 || now - lastBleSettingsMs >= BLE_SETTINGS_MS) {
    lastBleSettingsMs = now;
    buildSettingsJson(buf, sizeof(buf));
    ble.setSettingsJson(buf);
  }
  if (now - lastBleStatusMs >= BLE_STATUS_MS) {
    lastBleStatusMs = now;
    uint8_t flags = (!goingDown ? 1 : 0) | (mpu.axisKnown ? 2 : 0) | (on ? 4 : 0);
    ble.notifyStatus(mpu.normalisedPitch, flags, (uint16_t) totalKnocks);
  }
}

//************************************************************************
// Firmware update over Bluetooth

const unsigned long UPDATE_APPROVE_MS = 60000;  // time to hold the button before the request lapses
const unsigned long UPDATE_STALL_MS = 20000;    // give up if no data arrives for this long
enum UpdateButton { NO_BUTTON, SHORT_BUTTON, LONG_BUTTON };
bool updating = false;                 // the buttons go to the update screens, not the menu
UpdateButton updateButton = NO_BUTTON;

uint32_t firmwareSlotSize() {
  const esp_partition_t* slot = esp_ota_get_next_update_partition(NULL);
  return slot ? slot->size : 0;
}

void drawUpdateHeader() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);
  display.setCursor(0, 0);
  display.println("---FIRMWARE UPDATE---");
}

void drawUpdateApproval(unsigned long msLeft) {
  drawUpdateHeader();
  display.println("The app wants to");
  display.printf("install %u KB.\n", (unsigned) (ble.updateSize() / 1024));
  display.println();
  display.println("Hold button: install");
  display.println("Press button: cancel");
  display.println();
  display.printf("Cancels in %lus", msLeft / 1000);
  display.display();
}

void drawUpdateProgress() {
  drawUpdateHeader();
  display.println("Installing...");
  display.println("Keep the app open");
  display.println("and the power on.");
  display.println("Press button: cancel");
  float progress = ble.updateSize() ? (float) ble.updateReceived() / ble.updateSize() : 0;
  const int barX = 5, barY = 42, barWidth = display.width() - 10, barHeight = 10;  // frame ends at y=54
  display.fillRect(barX, barY, barWidth * progress, barHeight, INVERSE);
  display.drawRect(barX - 2, barY - 2, barWidth + 4, barHeight + 4, INVERSE);
  display.setTextColor(INVERSE);
  display.setCursor(barWidth / 2 - 6, barY + 2);
  display.printf("%.0f%%", progress * 100);

  // "312 of 665 KB", centred on the bottom line
  char kbText[22];
  int len = snprintf(kbText, sizeof(kbText), "%u of %u KB",
                     (unsigned) (ble.updateReceived() / 1024), (unsigned) (ble.updateSize() / 1024));
  display.setTextColor(WHITE);
  display.setCursor((display.width() - len * 6) / 2, 56);
  display.print(kbText);
  display.display();
}

void drawUpdateMessage(const char* line1, const char* line2, const char* line3) {
  drawUpdateHeader();
  display.println();
  display.setTextSize(2);
  display.println(line1);
  display.setTextSize(1);
  display.println();
  display.println(line2);
  display.println(line3);
  display.display();
}

const char* updateErrorText(UpdateError e) {
  switch (e) {
    case UPDATE_DECLINED:     return "Cancelled.";
    case UPDATE_TIMED_OUT:    return "Timed out.";
    case UPDATE_TOO_BIG:      return "File too big.";
    case UPDATE_WRITE_FAILED: return "Couldn't write it.";
    case UPDATE_CHECK_FAILED: return "File not valid.";
    case UPDATE_CANCELLED:    return "Cancelled in app.";
    case UPDATE_DISCONNECTED: return "App disconnected.";
    default:                  return "Transfer error.";
  }
}

// Keeps the angle filter running so the arm reading is right straight after an update is abandoned.
void updateIdle() {
  mpu.readMpu();
  buttonActions.idle();
  delay(2);
}

// Runs the whole update: approval on the kicker, receiving, checking, restart.
// Kicking stops while it runs. Returns only if the update did not happen.
void runFirmwareUpdate() {
  Serial.printf("Firmware update requested: %u bytes\n", ble.updateSize());
  if (on) {
    setServoPosition(ARM_UNDEPLOY_POS);
  }
  orange();
  updating = true;
  updateButton = NO_BUTTON;

  // 1. Someone at the kicker has to approve it.
  unsigned long askedMs = millis(), lastDrawMs = 0;
  bool approved = false;
  while (ble.updateState() == UPDATE_WAITING) {
    updateIdle();
    unsigned long waited = millis() - askedMs;
    if (!ble.isConnected()) {
      ble.failUpdate(UPDATE_DISCONNECTED);
    } else if (updateButton == SHORT_BUTTON) {
      ble.failUpdate(UPDATE_DECLINED);
    } else if (waited >= UPDATE_APPROVE_MS) {
      ble.failUpdate(UPDATE_TIMED_OUT);
    } else if (updateButton == LONG_BUTTON) {
      approved = ble.startUpdate();
      break;
    } else if (millis() - lastDrawMs > 250) {
      lastDrawMs = millis();
      drawUpdateApproval(UPDATE_APPROVE_MS - waited);
    }
  }

  // 2. Receive the image. The Bluetooth task writes it to flash as it arrives.
  if (approved) {
    Serial.println("Firmware update approved");
    updateButton = NO_BUTTON;
    while (ble.updateState() == UPDATE_RECEIVING) {
      updateIdle();
      if (!ble.isConnected()) {
        ble.failUpdate(UPDATE_DISCONNECTED);
      } else if (updateButton == SHORT_BUTTON) {
        ble.failUpdate(UPDATE_DECLINED);
      } else if (millis() - ble.lastUpdateDataMs() > UPDATE_STALL_MS) {
        ble.failUpdate(UPDATE_TIMED_OUT);
      } else if (millis() - lastDrawMs > 250) {
        lastDrawMs = millis();
        drawUpdateProgress();
      }
    }
  }

  // 3. All received: check it and restart on it.
  if (ble.updateState() == UPDATE_FINISHING) {
    drawUpdateMessage("Checking", "", "");
    if (ble.finishUpdate()) {
      Serial.println("Firmware update done, restarting");
      drawUpdateMessage("Done!", "Restarting.", "Leave the arm UP.");
      delay(2000);  // lets the app see that it worked
      ESP.restart();
    }
  }

  // It didn't happen: say why, then carry on as before with the old firmware.
  ble.failUpdate(UPDATE_WRITE_FAILED);  // no-op if it has already failed; aborts any partial image
  Serial.printf("Firmware update stopped: %s\n", updateErrorText(ble.updateError()));
  drawUpdateMessage("Not done", updateErrorText(ble.updateError()), "Old firmware kept.");
  unsigned long shownMs = millis();
  while (millis() - shownMs < 3000) {
    updateIdle();
  }
  ble.clearUpdate();
  updating = false;
  updateButton = NO_BUTTON;
  if (on) {
    blue();
  } else {
    off();
  }
  restartCycle = true;  // start waiting for the arm again from scratch
}

void drawPage() {
  display.clearDisplay();
  pages[currentPageNum].drawFn();
  display.display();
  if (indicatorTime > 0) {
    indicatorTime--;
  }
}

void shortPress() {
  if (updating) {
    updateButton = SHORT_BUTTON;
    return;
  }
  if (errorFound) {
    return;
  }

  if (!on) {
    turnOn();
    return;
  }
  
  if (currentPageNum + 3 >= numPages) {
    currentPageNum = 0;
  } else {
    currentPageNum++;
  }
}

void longPress() {
  if (updating) {
    updateButton = LONG_BUTTON;
    return;
  }
  indicatorTime = 4;  // redraws (0.4 s) to show the saved value highlighted
  pages[currentPageNum].executeFn();
}

void wiggle() {
  setServoPosition(ARM_UNDEPLOY_POS + 20);
  loopForMs(200);
  setServoPosition(ARM_UNDEPLOY_POS);
  loopForMs(200);
}

void errorFn(bool error) {
  errorFound = error;
  if (error) {
    currentPageNum = numPages - 2;
    Serial.println("MPU disconnected!");
  } else if (currentPageNum == numPages - 2){
    currentPageNum = 0;
  }
}

int toggleError = 0;
void drawError() {
  display.setTextSize(2);             // Normal 1:1 pixel scale
  display.setCursor(0,0);             // Start at top-left corner
  // Yellow   
  toggleError--;      // blinks: 3 redraws on, 3 off
  if (toggleError > 3) {
    display.setTextColor(BLACK, WHITE); 
    red();
  } else if (toggleError > 0) {
    display.setTextColor(INVERSE);
    off();
  } else {
    toggleError = 6;
  }
  display.println("   ERROR  ");
  display.setTextSize(1);
  display.setTextColor(INVERSE);
  display.println("Angle sensor is\ndisconnected.\nTry reconnecting it.");
  display.println("Hold menu to reset.");
  display.println("Reset to retry.");
}

void reset() {
   ESP.restart();
}

const int OFF_DRAWS = 10;  // redraws (1 s) showing OFF before the screen goes blank
int drawOffsCount = 0;
void drawOff() {
  if (drawOffsCount > OFF_DRAWS) {
    display.clearDisplay();
    return;
  } else {
    drawOffsCount++;
  }

  display.setTextSize(1);             // Normal 1:1 pixel scale
  display.setTextColor(INVERSE);        // Draw white text
  display.setCursor(0,0);             // Start at top-left corner
  // Yellow        
  display.println("Press button to turn on");
  display.println();
  display.setTextSize(3);
  display.printf("  OFF");
}

void setServoPosition(int setting) {
  if (values.getPress().servoDir == 0) {
    setting = 180 - setting;
  } 
  servo.write(setting);
}

void turnOn() {
   on = true;
   currentPageNum = 0;
   servo.attach(SERVO_PIN, SERVO_MIN, SERVO_MAX);
   blue();
}

void turnOff() {
   on = false;
   currentPageNum = numPages - 1;
   drawOffsCount = 0;
   servo.detach();
   setColour(0, 0, 0);
   resetKnocks();
}
