#include <ESP32Servo.h>

#include <Adafruit_NeoPixel.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#include "Mpu.h"
#include "Pages.h"
#include "ButtonActions.h"
#include "PersistedValues.h"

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

Page pages[] = {
  {.name = "Main Page", .drawFn = drawDefaultScreen, .executeFn = turnOff },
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
const int STOP_ACCEL = 500;

const unsigned long print_ms = 100; //print angles every "print_ms" milliseconds
unsigned long now_ms, last_ms = 0; //millis() timers
unsigned long indicatorTime = 0;

int totalKnocks = 0;
bool goingDown = true;
int menuAngle = 0;
bool errorFound = false;
bool on = true;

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
  mpu.setup();
  buttonActions.setup();

  Wire1.begin(9, 10);
  ws2812b.begin();
  ws2812b.clear();

  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) { 
    Serial.println(F("SSD1306 allocation failed"));
    for(;;); // Don't proceed, loop forever
  }

  servo.attach(SERVO_PIN, SERVO_MIN, SERVO_MAX);
  servo.write(ARM_UNDEPLOY_POS);
  delay(values.getDwellTime());
  Serial.println("UNDEPLOY");

  Serial.printf("New Trigger Angle Loaded: %.4f\n", values.getTriggerAngle());
  Serial.printf("Total Count: %d\n", values.getTotalCount());
}

void knockCase() {
  //servo.attach(SERVO_PIN, SERVO_MIN, SERVO_MAX);
  Serial.println("DEPLOY");
  totalKnocks++;
  values.increaseTotalCount();
  servo.write(values.getDeployAngle());
  loopForMs(values.getDwellTime());
  servo.write(ARM_UNDEPLOY_POS);
  loopForMs(values.getDwellTime());
  Serial.println("UNDEPLOY");
  //servo.detach();
}

void readMpu() {
  mpu.readMpu();
  buttonActions.idle();
  menuAngle = abs((int) ((mpu.normalisedPitch / 130) * 100));
  drawPage();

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

void waitForStop() {
  float total;
  do {
    readMpu();
    total = abs(mpu.gx) + abs(mpu.gy);
  } while (total > STOP_ACCEL);
}

void waitForPitch(float degs, int compare) {
  if (LESS_THAN == compare) {
    do {
      readMpu();
    } while (mpu.normalisedPitch < degs);

  } else {
    do {
      readMpu();
    } while (mpu.normalisedPitch > degs);
  }
}

void loop() {
  if (on) {
    blue();
    waitForPitch(values.getBottomAngle()+1, GREATER_THAN);
    red();
    goingDown = false;
    waitForPitch(values.getTriggerAngle()-1, LESS_THAN);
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

void loopForMs(int sleepMs) {
  int wakeUpTimeMs = millis() + sleepMs;
  while(millis() < wakeUpTimeMs) {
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
  display.println("----BOTTOM ANGLE----");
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
  int angle = menuAngle * 2;
  if (angle > 180) {
    angle = 180.0;
  }
  return (int) angle;
}

void drawDeployScreen() {
  display.setTextSize(1);             // Normal 1:1 pixel scale
  display.setTextColor(INVERSE);        // Draw white text
  display.setCursor(0,0);             // Start at top-left corner
  // Yellow
  display.println("----DEPLOY ANGLE----");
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
  display.setTextSize(1);             // Normal 1:1 pixel scale
  display.setTextColor(INVERSE);        // Draw white text
  display.setCursor(0,0);             // Start at top-left corner
  // Yellow
  display.println("-----DEPLOY TIME-----");
  display.println("Hold menu button save");
  display.println("Current Time (ms): ");
  display.setTextSize(2);
  display.printf("%d\n", (int) (menuAngle * 5));
  display.setTextSize(1);  
  display.println("Saved Time: (ms)");
  display.setTextSize(2);
  if (indicatorTime > 0) {
    display.setTextColor(BLACK, WHITE); 
  }
  display.printf("%d\n", values.getDwellTime());
}

void saveDwellTimeFn() {
  values.setDwellTime( (int) (menuAngle * 5));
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
}

void stub(){}

void drawPage() {
  display.clearDisplay();
  pages[currentPageNum].drawFn();
  display.display();
  if (indicatorTime > 0) {
    indicatorTime--;
  }
}

void shortPress() {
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
  indicatorTime = 10;
  pages[currentPageNum].executeFn();
}

void wiggle() {
  servo.write(ARM_UNDEPLOY_POS + 20);
  loopForMs(200);
  servo.write(ARM_UNDEPLOY_POS);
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
  toggleError--;     
  if (toggleError > 10) {
    display.setTextColor(BLACK, WHITE); 
    red();
  } else if (toggleError > 0) {
    display.setTextColor(INVERSE);
    off();
  } else {
    toggleError = 20;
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

const int OFF_DRAWS = 30;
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
}
