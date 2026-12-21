#ifndef MPU
#define MPU

// MPU-6050 accelerometer/gyro on the press arm, and the arm angle worked out from it.
//
// The sensor must be fixed to the back of the arm, the usual way round (see the assembly manual): the
// arm angle is the sensor's own tilt. (Firmware 2.0 works out the angle whatever way round the sensor
// is mounted.)
//
// The sensor is set to sample 200 times a second through its own ~44 Hz low-pass filter (which cuts
// press and servo vibration), and readMpu() takes each new sample once. A Mahony filter combines
// accelerometer and gyro into the sensor's orientation.
class Mpu {
public:
  const int MPU_addr = 0x68;

  // Free parameters in the Mahony filter. Kp is high on purpose: it follows the accelerometer within
  // about 70 ms. Simulated press strokes kicked more consistently with this than with a lower Kp or
  // with turning the accelerometer down while the arm moves: the arm's own swing pushes the reading
  // one way all stroke long, and the gyro's +-3% sensitivity tolerance adds up over a stroke.
  float Kp = 30.0;
  float Ki = 0.0;

  float normalisedPitch = 0;  // arm angle in degrees, increasing as the arm goes up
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
    // Let the filter settle on the arm's real angle (it starts from level, 0 degrees, which is below
    // the re-arm angle and could otherwise arm the kicker and fire it at power-on).
    unsigned long start = millis();
    while (millis() - start < 500) {
      readMpu();
    }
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

    // Arm angle from the sensor's pitch, carried on past vertical using its roll (same as firmware
    // 1.0, so saved angles and the presses' starting angles mean the same thing).
    float roll = atan2((q[0] * q[1] + q[2] * q[3]), 0.5f - (q[1] * q[1] + q[2] * q[2])) * 180.0f / PI;
    float s = 2.0f * (q[0] * q[2] - q[1] * q[3]);
    float pitch = asin(s > 1.0f ? 1.0f : (s < -1.0f ? -1.0f : s)) * 180.0f / PI;
    normalisedPitch = (roll > 90 || roll < -90) ? 180.0f + pitch : -pitch;

    unsigned long nowMs = millis();
    if (nowMs - lastPrintMs >= PRINT_MS) {
      lastPrintMs = nowMs;
      Serial.println(normalisedPitch, 1);  // arm angle, for the serial plotter
    }
    return true;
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
