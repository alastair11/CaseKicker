#ifndef MPU
#define MPU

// The arm angle reads this with the arm in the position it was in at power-on (arm up).
#define ARM_UP_ANGLE 90.0f

// Result of captureArmUp().
enum ArmCapture { ARM_CAPTURED, ARM_MOVING, ARM_NO_SENSOR };

// MPU-6050 accelerometer/gyro on the press arm, and the arm angle worked out from it.
//
// The sensor is set to sample 200 times a second through its own ~44 Hz low-pass filter (which cuts
// press and servo vibration), and readMpu() takes each new sample once. A Mahony filter combines
// accelerometer and gyro into the direction of gravity in the sensor's frame, and degreesBelowArmUp()
// turns that into the arm angle, whatever way round the sensor is mounted.
class Mpu {
public:
  const int MPU_addr = 0x68;

  // Free parameters in the Mahony filter. Kp is high on purpose: it follows the accelerometer within
  // about 70 ms. Simulated press strokes kicked more consistently with this than with a lower Kp or
  // with turning the accelerometer down while the arm moves: the arm's own swing pushes the reading
  // one way all stroke long, and the gyro's +-3% sensitivity tolerance adds up over a stroke.
  float Kp = 30.0;
  float Ki = 0.0;

  float normalisedPitch = ARM_UP_ANGLE;  // arm angle in degrees, increasing towards the kick point
  bool errored = false;  // sensor not answering (or still settling after it came back)

  // Latest raw readings
  int16_t ax = 0, ay = 0, az = 0;
  int16_t gx = 0, gy = 0, gz = 0;

  Mpu(void (*_errorFn)(bool)) {
    errorFn = _errorFn;
  }

  void setup() {
    Wire.begin(10, 11);
    Wire.setClock(400000);  // a 14-byte read then takes about half a millisecond
    configure();
    calibrateGyro();
  }

  // Takes the next sample if one is due (200 a second) and updates the arm angle.
  // Returns true if it did.
  bool readMpu() {
    if (!readRaw()) {
      return false;
    }

    float Axyz[3] = {(float) ax, (float) ay, (float) az};  // units don't matter: only the direction is used
    float Gxyz[3];
    Gxyz[0] = ((float) gx - G_off[0]) * GYRO_SCALE;
    Gxyz[1] = ((float) gy - G_off[1]) * GYRO_SCALE;
    Gxyz[2] = ((float) gz - G_off[2]) * GYRO_SCALE;

    // Time since the last sample, capped so a gap (start-up, a blocked loop) can't make the filter
    // take one huge step and swing the angle wildly.
    unsigned long nowUs = micros();
    float deltat = lastUpdateUs ? (nowUs - lastUpdateUs) * 1.0e-6f : SAMPLE_US * 1.0e-6f;
    if (deltat > MAX_DT) {
      deltat = MAX_DT;
    }
    lastUpdateUs = nowUs;

    Mahony_update(Axyz[0], Axyz[1], Axyz[2], Gxyz[0], Gxyz[1], Gxyz[2], deltat);

    for (int k = 0; k < 3; k++) {
      accel[k] = Axyz[k];
      gyroRate[k] = Gxyz[k];
    }

    // Filtered direction of gravity in the sensor's own frame (unit vector).
    gravity[0] = 2.0f * (q[1] * q[3] - q[0] * q[2]);
    gravity[1] = 2.0f * (q[0] * q[1] + q[2] * q[3]);
    gravity[2] = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];

    normalisedPitch = ARM_UP_ANGLE - degreesBelowArmUp();

    unsigned long nowMs = millis();
    if (nowMs - lastPrintMs >= PRINT_MS) {
      lastPrintMs = nowMs;
      Serial.println(normalisedPitch, 1);  // arm angle, for the serial plotter
    }
    return true;
  }

  //--------------------------------------------------------------------------------------------------
  // Arm angle that does not depend on how the sensor is mounted.
  //
  // The arm must be up (and still) at power-on. captureArmUp() records gravity then, in the sensor's
  // own frame, as upDir. The arm swings about a horizontal pivot, so from the sensor's point of view
  // gravity turns in one fixed plane as the arm moves, and how far it has turned from upDir is how far
  // the arm is below its power-on position.
  //
  // That amount (unsigned) is all we know until the arm has moved MIN_AXIS_TRAVEL. From then on the
  // plane is known (downDir, at 90 degrees from upDir towards the way the arm moved) and the angle is
  // signed, so lifting the arm a little past its power-on position reads above ARM_UP_ANGLE.
  // Acceleration from the arm's own motion stays in that plane too, so it can't tilt it.
  //--------------------------------------------------------------------------------------------------
  float gravity[3] = {0, 0, 1};   // filtered gravity direction in the sensor frame (unit vector)
  float accel[3] = {0, 0, 1};     // raw accelerometer reading
  float gyroRate[3] = {0, 0, 0};  // rad/s, offsets removed
  float upDir[3] = {0, 0, 1};
  float downDir[3] = {1, 0, 0};
  bool armUpCaptured = false;
  bool axisKnown = false;
  float axisSpread = 0;  // degrees between upDir and the gravity sample downDir was taken from
  float upMagnitude = 0; // accelerometer magnitude at rest (1 g in sensor units)

  static constexpr float MIN_AXIS_TRAVEL = 15.0;   // degrees
  static constexpr float MAX_AXIS_TRAVEL = 150.0;  // degrees, keep well short of 180 where it is ambiguous
  static constexpr float STILL_RATE = 0.1;         // rad/s (about 6 deg/s) counts as "not moving"
  static constexpr float MAX_MOTION_ACCEL = 0.1;   // only learn the axis when reading within 10% of 1 g
  static constexpr float MAX_LEARN_RATE = 0.5;     // rad/s, and only when the arm is turning slowly
  static constexpr unsigned long STILL_TIMEOUT_MS = 5000;

  static float dot(const float a[3], const float b[3]) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }

  static void cross(const float a[3], const float b[3], float out[3]) {
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
  }

  static bool normalise(float v[3]) {
    float n = sqrt(dot(v, v));
    if (n < 1e-6) {
      return false;
    }
    for (int k = 0; k < 3; k++) v[k] /= n;
    return true;
  }

  // Records the power-on (arm up) position from 100 samples (half a second) taken while the arm is
  // still. If it isn't still within STILL_TIMEOUT_MS, returns ARM_MOVING without recording anything,
  // unless lastTry is set, in which case it records the position anyway.
  ArmCapture captureArmUp(bool lastTry) {
    const int SAMPLES = 100;
    unsigned long start = millis();
    while (millis() - start < 300) {
      readMpu();  // let the filter settle on the current orientation
    }

    float sum[3] = {0, 0, 0};
    int n = 0;
    while (n < SAMPLES) {
      if (!readMpu()) {
        if (errored) {
          return ARM_NO_SENSOR;
        }
        continue;  // next sample not due yet
      }
      float rate = fabs(gyroRate[0]) + fabs(gyroRate[1]) + fabs(gyroRate[2]);
      if (rate > STILL_RATE) {
        if (millis() - start >= STILL_TIMEOUT_MS) {
          if (!lastTry) {
            return ARM_MOVING;
          }
        } else {
          sum[0] = sum[1] = sum[2] = 0;  // moving, start again
          n = 0;
          continue;
        }
      }
      for (int k = 0; k < 3; k++) sum[k] += accel[k];
      n++;
    }
    upMagnitude = sqrt(dot(sum, sum)) / SAMPLES;
    if (!normalise(sum)) {
      return ARM_NO_SENSOR;
    }

    for (int k = 0; k < 3; k++) upDir[k] = sum[k];
    axisKnown = false;
    axisSpread = 0;
    armUpCaptured = true;
    // The angle so far was measured from a guessed "up"; replace it now, or the stale value could
    // briefly look like the arm is down and arm the kicker at power-on.
    normalisedPitch = ARM_UP_ANGLE - degreesBelowArmUp();
    return ARM_CAPTURED;
  }

  float degreesBelowArmUp() {
    float c[3];
    cross(upDir, gravity, c);
    float spread = atan2(sqrt(dot(c, c)), dot(upDir, gravity)) * 180.0 / PI;

    // Learn (and keep refining, using the biggest swing seen) which plane the arm moves in.
    // Only learn while the arm is moving slowly (e.g. turning round at the bottom of a stroke). In a
    // fast swing the arm's own acceleration can swamp gravity and get the direction the wrong way round.
    if (armUpCaptured && upMagnitude > 0) {
      float accelRatio = sqrt(dot(accel, accel)) / upMagnitude;
      bool nearlyStill = fabs(accelRatio - 1.0f) < MAX_MOTION_ACCEL && sqrt(dot(gyroRate, gyroRate)) < MAX_LEARN_RATE;
      if (nearlyStill && spread >= MIN_AXIS_TRAVEL && spread <= MAX_AXIS_TRAVEL && spread > axisSpread + 1) {
        float axis[3], down[3];
        cross(upDir, gravity, axis);  // the pivot axis, in sensor coordinates
        if (normalise(axis)) {
          cross(axis, upDir, down);
          if (normalise(down)) {
            for (int k = 0; k < 3; k++) downDir[k] = down[k];
            axisSpread = spread;
            if (!axisKnown) {
              axisKnown = true;
              Serial.println("Arm pivot axis found");
            }
          }
        }
      }
    }

    if (!axisKnown) {
      return spread;
    }
    float below = atan2(dot(gravity, downDir), dot(gravity, upDir)) * 180.0 / PI;
    if (below < -90) {
      below += 360;
    }
    return below;
  }

private:
  static constexpr unsigned long SAMPLE_US = 5000;  // 200 samples a second, matching the sensor
  static constexpr float MAX_DT = 0.05f;            // seconds; longest filter step
  static constexpr int RECOVER_SAMPLES = 40;        // good samples (0.2 s) before an error clears
  static constexpr unsigned long PRINT_MS = 200;
  static constexpr unsigned long RECONFIGURE_MS = 200;  // how often to retry setting up a failed sensor
  // Gyro set to +-1000 deg/s (a fast stroke can pass 250 deg/s): 32.8 LSB per deg/s, to rad/s.
  static constexpr float GYRO_SCALE = (1000.0f / 32768.0f) * (PI / 180.0f);

  void (*errorFn)(bool);
  float G_off[3] = {0, 0, 0};  // gyro offsets (raw), measured at power-on
  float q[4] = {1.0, 0.0, 0.0, 0.0};  // orientation quaternion (Mahony filter state)
  float ix = 0, iy = 0, iz = 0;       // Mahony integral feedback terms (unused while Ki is 0)
  unsigned long lastSampleUs = 0;
  unsigned long lastUpdateUs = 0;
  unsigned long lastPrintMs = 0;
  int goodSamples = 0;  // good reads in a row since the sensor last failed
  unsigned long lastConfigureMs = 0;

  bool writeRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(MPU_addr);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission(true) == 0;
  }

  // Wakes the sensor and sets it up. Also called when it comes back after a failure, in case it lost
  // power (it then forgets all of this).
  bool configure() {
    return writeRegister(0x6B, 0x01)    // PWR_MGMT_1: awake, clocked from the X gyro (steadier)
        && writeRegister(0x1A, 0x03)    // CONFIG: low-pass filter ~44 Hz, 1 kHz internal rate
        && writeRegister(0x19, 4)       // SMPLRT_DIV: 1 kHz / (1 + 4) = 200 samples a second
        && writeRegister(0x1B, 0x10)    // GYRO_CONFIG: +-1000 deg/s
        && writeRegister(0x1C, 0x08);   // ACCEL_CONFIG: +-4 g (room for the swing and kick shocks)
  }

  // Reads the next raw sample if one is due. Returns true only for a good sample. Reports the sensor
  // failing straight away, and coming back only after RECOVER_SAMPLES good samples in a row; while it
  // is coming back the samples are used (so the filter settles) but errored stays set.
  bool readRaw() {
    unsigned long nowUs = micros();
    if (lastSampleUs && nowUs - lastSampleUs < SAMPLE_US) {
      return false;
    }
    lastSampleUs = nowUs;

    Wire.beginTransmission(MPU_addr);
    Wire.write(0x3B);  // ACCEL_XOUT_H: accel xyz, temperature, gyro xyz follow
    bool ok = Wire.endTransmission(false) == 0 && Wire.requestFrom(MPU_addr, 14) == 14;
    if (ok) {
      ax = readWord();
      ay = readWord();
      az = readWord();
      readWord();  // temperature
      gx = readWord();
      gy = readWord();
      gz = readWord();
      // All -1: nothing driving the bus. All-zero acceleration: the sensor has reset and is asleep.
      bool allOnes = ax == -1 && ay == -1 && az == -1 && gx == -1 && gy == -1 && gz == -1;
      ok = !allOnes && !(ax == 0 && ay == 0 && az == 0);
    }

    if (!ok) {
      goodSamples = 0;
      if (!errored) {
        errored = true;
        errorFn(true);
      }
      // If it lost power it comes back asleep (reading all zeros) and with its settings forgotten,
      // so keep trying to set it up again. This fails harmlessly while it's still disconnected.
      if (millis() - lastConfigureMs >= RECONFIGURE_MS) {
        lastConfigureMs = millis();
        configure();
      }
      return false;
    }
    if (errored) {
      if (++goodSamples >= RECOVER_SAMPLES) {
        errored = false;
        errorFn(false);
      }
    }
    return true;
  }

  int16_t readWord() {
    int16_t hi = Wire.read();
    return (int16_t) ((hi << 8) | (Wire.read() & 0xFF));
  }

  // Measures the gyro offsets with the sensor still: 200 samples (1 s) in which no axis moves more
  // than about 3 deg/s. Starts again if it moves; after 4 s it takes what it has.
  void calibrateGyro() {
    const int SAMPLES = 200;
    const int MAX_RANGE = 100;  // raw units, about 3 deg/s
    unsigned long start = millis();
    long sum[3] = {0, 0, 0};
    int16_t lo[3], hi[3];
    int n = 0;
    while (n < SAMPLES && millis() - start < 4000) {
      if (!readRaw()) {
        continue;
      }
      int16_t g[3] = {gx, gy, gz};
      for (int k = 0; k < 3; k++) {
        if (n == 0 || g[k] < lo[k]) lo[k] = g[k];
        if (n == 0 || g[k] > hi[k]) hi[k] = g[k];
        sum[k] += g[k];
      }
      n++;
      if (hi[0] - lo[0] > MAX_RANGE || hi[1] - lo[1] > MAX_RANGE || hi[2] - lo[2] > MAX_RANGE) {
        sum[0] = sum[1] = sum[2] = 0;  // moved: start again
        n = 0;
      }
    }
    if (n > 0) {
      for (int k = 0; k < 3; k++) G_off[k] = (float) sum[k] / n;
    }
    Serial.printf("Gyro offsets (%d samples): %.1f, %.1f, %.1f\n", n, G_off[0], G_off[1], G_off[2]);
  }

  //--------------------------------------------------------------------------------------------------
  // Mahony scheme uses proportional and integral filtering on
  // the error between estimated reference vector (gravity) and measured one.
  // Madgwick's implementation of Mayhony's AHRS algorithm.
  // See: http://www.x-io.co.uk/node/8#open_source_ahrs_and_imu_algorithms
  //
  // Date      Author      Notes
  // 29/09/2011 SOH Madgwick    Initial release
  // 02/10/2011 SOH Madgwick  Optimised for reduced CPU load
  // 07/09/2020 SJR minor edits
  //--------------------------------------------------------------------------------------------------
  void Mahony_update(float ax, float ay, float az, float gx, float gy, float gz, float deltat) {
    float recipNorm;
    float vx, vy, vz;
    float ex, ey, ez;  //error terms
    float qa, qb, qc;
    float tmp;

    // Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)
    tmp = ax * ax + ay * ay + az * az;
    if (tmp > 0.0)
    {
      // Normalise accelerometer (assumed to measure the direction of gravity in body frame)
      recipNorm = 1.0 / sqrt(tmp);
      ax *= recipNorm;
      ay *= recipNorm;
      az *= recipNorm;

      // Estimated direction of gravity in the body frame (factor of two divided out)
      vx = q[1] * q[3] - q[0] * q[2];
      vy = q[0] * q[1] + q[2] * q[3];
      vz = q[0] * q[0] - 0.5f + q[3] * q[3];

      // Error is cross product between estimated and measured direction of gravity in body frame
      // (half the actual magnitude)
      ex = (ay * vz - az * vy);
      ey = (az * vx - ax * vz);
      ez = (ax * vy - ay * vx);

      // Compute and apply to gyro term the integral feedback, if enabled
      if (Ki > 0.0f) {
        ix += Ki * ex * deltat;  // integral error scaled by Ki
        iy += Ki * ey * deltat;
        iz += Ki * ez * deltat;
        gx += ix;  // apply integral feedback
        gy += iy;
        gz += iz;
      }

      // Apply proportional feedback to gyro term
      gx += Kp * ex;
      gy += Kp * ey;
      gz += Kp * ez;
    }

    // Integrate rate of change of quaternion, given by gyro term
    // rate of change = current orientation quaternion (qmult) gyro rate
    deltat = 0.5 * deltat;
    gx *= deltat;   // pre-multiply common factors
    gy *= deltat;
    gz *= deltat;
    qa = q[0];
    qb = q[1];
    qc = q[2];

    //add qmult*delta_t to current orientation
    q[0] += (-qb * gx - qc * gy - q[3] * gz);
    q[1] += (qa * gx + qc * gz - q[3] * gy);
    q[2] += (qa * gy - qb * gz + q[3] * gx);
    q[3] += (qa * gz + qb * gy - qc * gx);

    // Normalise quaternion
    recipNorm = 1.0 / sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    q[0] = q[0] * recipNorm;
    q[1] = q[1] * recipNorm;
    q[2] = q[2] * recipNorm;
    q[3] = q[3] * recipNorm;
  }
};
#endif // Mpu
