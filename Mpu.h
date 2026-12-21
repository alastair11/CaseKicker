#ifndef MPU
#define MPU

// The arm angle reads this with the arm in the position it was in at power-on (arm up).
#define ARM_UP_ANGLE 90.0f

class Mpu {
public:
  int pos = 0;  // variable to store the servo position
  int cal_gyro = 1; //set to zero to use gyro calibration offsets below.
  const int MPU_addr = 0x68;
  const float BOTTOM_ANGLE = 10;

  const unsigned int TRIGGER_ANGLE_ADDR = 0x0;

  float A_cal[6] = {265.0, -80.0, -700.0, 0.994, 1.000, 1.014}; // 0..2 offset xyz, 3..5 scale xyz
  float G_off[3] = { -499.5, -17.7, -82.0}; //raw offsets, determined for gyro at rest
  #define gscale ((250./32768.0)*(PI/180.0))  //gyro default 250 LSB per d/s -> rad/s

  // ^^^^^^^^^^^^^^^^^^^ VERY VERY IMPORTANT ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

  // GLOBALLY DECLARED, required for Mahony filter
  // vector to hold quaternion 
  float q[4] = {1.0, 0.0, 0.0, 0.0};
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
  int16_t Tmp; //temperaturec:\Users\alast\My Drive\CaseThrower\ButtonActions.ino

  // Free parameters in the Mahony filter and fusion scheme,
  // Kp for proportional feedback, Ki for integral
  float Kp = 30.0;
  float Ki = 0.0;

  float yaw, pitch, roll; //Euler angle output
  float normalisedPitch;  // arm angle in degrees, increasing towards the kick point
  bool errored = false;

  unsigned long now_ms, last_ms = 0; //millis() timers
  unsigned long print_ms = 200; //print angles every "print_ms" milliseconds

  void (*errorFn)(bool);

  Mpu(void (*_errorFn)(bool)) {
    errorFn = _errorFn;
  }

  void setup() {
    Wire.begin(10, 11); 

    wakeup();

    while(cal_gyro) {
      readMpu();
    }
    Serial.println("CAL DONE...............");
  }

  void wakeup() {
    Wire.beginTransmission(MPU_addr);
    Wire.write(0x6B);  // PWR_MGMT_1 register
    Wire.write(0);     // set to zero (wakes up the MPU-6050)
    Wire.endTransmission(true);
  }

  void readMpu() {
    //scaled data as vector
    float Axyz[3];
    float Gxyz[3];


    Wire.beginTransmission(MPU_addr);
    Wire.write(0x3B);  // starting with register 0x3B (ACCEL_XOUT_H)
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_addr, 14); // request a total of 14 registers
    int t = Wire.read() << 8;
    ax = t | Wire.read(); // 0x3B (ACCEL_XOUT_H) & 0x3C (ACCEL_XOUT_L)
    t = Wire.read() << 8;
    ay = t | Wire.read(); // 0x3D (ACCEL_YOUT_H) & 0x3E (ACCEL_YOUT_L)
    t = Wire.read() << 8;
    az = t | Wire.read(); // 0x3F (ACCEL_ZOUT_H) & 0x40 (ACCEL_ZOUT_L)
    t = Wire.read() << 8;
    Tmp = t | Wire.read(); // 0x41 (TEMP_OUT_H) & 0x42 (TEMP_OUT_L)
    t = Wire.read() << 8;
    gx = t | Wire.read(); // 0x43 (GYRO_XOUT_H) & 0x44 (GYRO_XOUT_L)
    t = Wire.read() << 8;
    gy = t | Wire.read(); // 0x45 (GYRO_YOUT_H) & 0x46 (GYRO_YOUT_L)
    t = Wire.read() << 8;
    gz = t | Wire.read(); // 0x47 (GYRO_ZOUT_H) & 0x48 (GYRO_ZOUT_L)

    static unsigned int i = 0; //loop counter
    static float deltat = 0;  //loop time in seconds
    static unsigned long now = 0, last = 0; //micros() timers
    static long gsum[3] = {0};

    if (ax == -1 && ay == -1 && az == -1 && gx == -1 && gy == -1 && gz  == -1) {
      errorFn(true);
      errored = true;
    } else {
      errorFn(false);
      if (errored) {
        wakeup();
      }
      errored = false;
    }

    // calibrate gyro upon startup. SENSOR MUST BE HELD STILL (a few seconds)
    i++;
    if (cal_gyro) {

      gsum[0] += gx; gsum[1] += gy; gsum[2] += gz;
      if (i == 500) {
        cal_gyro = 0;  //turn off calibration and print results

        for (char k = 0; k < 3; k++) G_off[k] = ((float) gsum[k]) / 500.0;

        Serial.print("G_Off: ");
        Serial.print(G_off[0]);
        Serial.print(", ");
        Serial.print(G_off[1]);
        Serial.print(", ");
        Serial.print(G_off[2]);
        Serial.println();
      }
    }

    // normal AHRS calculations

    else {
      Axyz[0] = (float) ax;
      Axyz[1] = (float) ay;
      Axyz[2] = (float) az;

      //apply offsets and scale factors from Magneto
      for (i = 0; i < 3; i++) Axyz[i] = (Axyz[i] - A_cal[i]) * A_cal[i + 3];

      Gxyz[0] = ((float) gx - G_off[0]) * gscale; //250 LSB(d/s) default to radians/s
      Gxyz[1] = ((float) gy - G_off[1]) * gscale;
      Gxyz[2] = ((float) gz - G_off[2]) * gscale;

      now = micros();
      deltat = (now - last) * 1.0e-6; //seconds since last update
      last = now;

      Mahony_update(Axyz[0], Axyz[1], Axyz[2], Gxyz[0], Gxyz[1], Gxyz[2], deltat);

      for (int k = 0; k < 3; k++) {
        accel[k] = Axyz[k];
        gyroRate[k] = Gxyz[k];
      }

      // Compute Tait-Bryan angles.
      // In this coordinate system, the positive z-axis is down toward Earth.
      // Yaw is the angle between Sensor x-axis and Earth magnetic North
      // (or true North if corrected for local declination, looking down on the sensor
      // positive yaw is counterclockwise, which is not conventional for NED navigation.
      // Pitch is angle between sensor x-axis and Earth ground plane, toward the
      // Earth is positive, up toward the sky is negative. Roll is angle between
      // sensor y-axis and Earth ground plane, y-axis up is positive roll. These
      // arise from the definition of the homogeneous rotation matrix constructed
      // from quaternions. Tait-Bryan angles as well as Euler angles are
      // non-commutative; that is, the get the correct orientation the rotations
      // must be applied in the correct order which for this configuration is yaw,
      // pitch, and then roll.
      // http://en.wikipedia.org/wiki/Conversion_between_quaternions_and_Euler_angles
      // which has additional links.

      roll  = atan2((q[0] * q[1] + q[2] * q[3]), 0.5 - (q[1] * q[1] + q[2] * q[2]));
      pitch = asin(2.0 * (q[0] * q[2] - q[1] * q[3]));
      //conventional yaw increases clockwise from North. Not that the MPU-6050 knows where North is.
      yaw   = -atan2((q[1] * q[2] + q[0] * q[3]), 0.5 - ( q[2] * q[2] + q[3] * q[3]));
      // to degrees
      yaw   *= 180.0 / PI;
      if (yaw < 0) yaw += 360.0; //compass circle
      //ccrrect for local magnetic declination here
      pitch *= 180.0 / PI;
      roll *= 180.0 / PI;

      // Filtered direction of gravity in the sensor's own frame (unit vector).
      gravity[0] = 2.0f * (q[1] * q[3] - q[0] * q[2]);
      gravity[1] = 2.0f * (q[0] * q[1] + q[2] * q[3]);
      gravity[2] = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];

      normalisedPitch = ARM_UP_ANGLE - degreesBelowArmUp();

      now_ms = millis(); //time to print?
      if (now_ms - last_ms >= print_ms) {
        last_ms = now_ms;
        // print angles for serial plotter...
        //  Serial.print("ypr ");
        Serial.print(yaw, 0);
        Serial.print(", ");
        Serial.print(pitch, 0);
        Serial.print(", ");
        Serial.print(roll, 0);
        Serial.print(", ");
        Serial.println(normalisedPitch, 0);
      }
    }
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
  float accel[3] = {0, 0, 1};     // calibrated raw accelerometer reading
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

  // Records the power-on (arm up) position. Waits for the arm to be still first (gives up waiting
  // after STILL_TIMEOUT_MS). Returns false if the sensor is not responding.
  bool captureArmUp() {
    const int SAMPLES = 100;
    unsigned long start = millis();
    while (millis() - start < 300) {
      readMpu();  // let the filter settle on the current orientation
    }

    float sum[3] = {0, 0, 0};
    int n = 0;
    while (n < SAMPLES) {
      readMpu();
      if (errored) {
        return false;
      }
      float rate = fabs(gyroRate[0]) + fabs(gyroRate[1]) + fabs(gyroRate[2]);
      if (rate > STILL_RATE && millis() - start < STILL_TIMEOUT_MS) {
        sum[0] = sum[1] = sum[2] = 0;  // moving, start again
        n = 0;
        continue;
      }
      for (int k = 0; k < 3; k++) sum[k] += accel[k];
      n++;
    }
    upMagnitude = sqrt(dot(sum, sum)) / SAMPLES;
    if (!normalise(sum)) {
      return false;
    }

    for (int k = 0; k < 3; k++) upDir[k] = sum[k];
    axisKnown = false;
    axisSpread = 0;
    armUpCaptured = true;
    return true;
  }

  float degreesBelowArmUp() {
    float c[3];
    cross(upDir, gravity, c);
    float spread = atan2(sqrt(dot(c, c)), dot(upDir, gravity)) * 180.0 / PI;

    // Learn (and keep refining, using the biggest swing seen) which plane the arm moves in.
    // Only learn while the arm is moving slowly (e.g. turning round at the bottom of a stroke). In a
    // fast swing the arm's own acceleration can swamp gravity and get the direction the wrong way round.
    float accelRatio = sqrt(dot(accel, accel)) / upMagnitude;
    bool nearlyStill = fabs(accelRatio - 1.0f) < MAX_MOTION_ACCEL && sqrt(dot(gyroRate, gyroRate)) < MAX_LEARN_RATE;
    if (armUpCaptured && nearlyStill && spread >= MIN_AXIS_TRAVEL && spread <= MAX_AXIS_TRAVEL && spread > axisSpread + 1) {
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

    if (!axisKnown) {
      return spread;
    }
    float below = atan2(dot(gravity, downDir), dot(gravity, upDir)) * 180.0 / PI;
    if (below < -90) {
      below += 360;
    }
    return below;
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
  // IMU algorithm update

  void Mahony_update(float ax, float ay, float az, float gx, float gy, float gz, float deltat) {
    float recipNorm;
    float vx, vy, vz;
    float ex, ey, ez;  //error terms
    float qa, qb, qc;
    static float ix = 0.0, iy = 0.0, iz = 0.0;  //integral feedback terms
    float tmp;

    // Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)
    tmp = ax * ax + ay * ay + az * az;

    // ignore accelerometer if false (tested OK, SJR)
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
