#ifndef PRESSES
#define PRESSES

// Per-press settings. The press is chosen in the app (saved on the device), not at compile time.
struct PressModel {
  const char* name;
  int maxDeploy;      // furthest the servo may deploy, degrees
  int servoDir;       // 1 = normal, 0 = servo mounted the other way round (reversed)
  int defaultDeploy;  // deploy angle after a factory reset or a change of press
};

const PressModel PRESS_MODELS[] = {
  { "Lee Challenger",    180, 1, 140 },
  { "Redding Boss 2",    180, 1, 140 },
  { "Redding T7",        180, 0, 140 },
  { "Hornady Classic",   180, 1, 150 },
  { "RCBS Rock Chucker", 120, 1, 120 },
  { "RCBS Turret",       160, 1, 140 },
};
const int NUM_PRESS_MODELS = sizeof(PRESS_MODELS) / sizeof(PressModel);

// Used on a brand-new unit (or one updated from firmware that had no saved press) until a press is
// picked in the app. Index into PRESS_MODELS.
#define DEFAULT_PRESS_MODEL 0

#endif // PRESSES
