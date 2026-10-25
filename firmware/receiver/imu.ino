// IMU: sensor read, gyro offset, axis mapping, attitude filter.
//
// Board: Adafruit 10DOF (LSM303DLHC accel and mag, L3GD20 or L3GD20H gyro,
// BMP180 baro). The Adafruit libraries start the chips. The fast loop reads
// the accel and the gyro with its own short I2C reads. Reason: the library
// gyro read tries again for ever when the I2C bus fails. That stops the loop
// while the motors keep their last pulse.
//
// Drone axes (body frame): X forward, Y left, Z up.
// Sign conventions of the values that the other tabs use:
//   pitchDeg  + = nose up
//   rollDeg   + = right side down
//   yawRate   + = nose turns right (clockwise, seen from above)

const uint8_t ACC_ADDR  = 0x19;  // LSM303DLHC accel
const uint8_t GYRO_ADDR = 0x6B;  // L3GD20 / L3GD20H
const uint8_t REG_CTRL1 = 0x20;  // Same address in both chips.
const uint8_t REG_CTRL4 = 0x23;
const uint8_t REG_OUT_X_L = 0x28;
const uint8_t REG_AUTO_INC = 0x80;

const float GYRO_DPS_PER_LSB = 0.0175f;  // 500 dps range
const float FILTER_GYRO_WEIGHT = 0.98f;
const uint8_t SENSOR_FAULT_CYCLES = 25;  // 25 failed reads = 100 ms

// ---------------------------------------------------------------------------
// Axis mapping. The bench check in docs/flying.md sets these values.
// Each drone axis takes one sensor axis (0 = X, 1 = Y, 2 = Z) and a sign.
// Default: the board is turned 90 degrees. Sensor +Y points forward and
// sensor +X points to the right side (so drone left = sensor -X).
// The gyro and the accel have their own maps, in case the chips differ.
// ---------------------------------------------------------------------------
// AxisMap is defined in receiver.ino (the generated prototypes need it first).
//                       forward   left      up
const AxisMap ACC_MAP[3]  = { {1, +1}, {0, -1}, {2, +1} };
const AxisMap GYRO_MAP[3] = { {1, +1}, {0, -1}, {2, +1} };

Adafruit_LSM303_Accel_Unified accelLib(30301);
Adafruit_L3GD20_Unified       gyroLib(20);

float gyroOffset[3] = {0, 0, 0};  // Raw counts, sensor axes.
uint8_t failCount = 0;

// Reads n bytes from a register. Returns false if the bus fails.
bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// Reads 3 axes, little-endian int16, from OUT_X_L.
bool readRaw3(uint8_t addr, int16_t out[3]) {
  uint8_t b[6];
  if (!i2cRead(addr, REG_OUT_X_L | REG_AUTO_INC, b, 6)) return false;
  for (uint8_t i = 0; i < 3; i++) out[i] = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));
  return true;
}

void mapAxes(const AxisMap map[3], const float in[3], float out[3]) {
  for (uint8_t i = 0; i < 3; i++) out[i] = map[i].sign * in[map[i].axis];
}

// Starts the accel and the gyro. Call before altitudeBegin().
void imuBegin() {
  Wire.begin();
  if (!accelLib.begin()) {
    Serial.println(F("imu: no LSM303 accel found. Check the wiring."));
    sensorFault = true;
  }
  if (!gyroLib.begin(GYRO_RANGE_500DPS)) {
    Serial.println(F("imu: no L3GD20 gyro found. Check the wiring."));
    sensorFault = true;
  }
}

// Sets the I2C clock, the bus timeout and the fast data rates.
// Call after all sensor begin() calls, because each Wire.begin() sets
// the clock back to 100 kHz.
void i2cConfigure() {
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);  // 3 ms, then reset the bus.
  // Accel: 400 Hz, all axes. +/-4 g, high resolution.
  i2cWrite(ACC_ADDR, REG_CTRL1, 0x77);
  i2cWrite(ACC_ADDR, REG_CTRL4, 0x18);
  // Gyro: 380 Hz (L3GD20) or 400 Hz (L3GD20H), all axes, normal mode.
  i2cWrite(GYRO_ADDR, REG_CTRL1, 0xBF);
}

// Measures the gyro offset. The drone must stay still for 2 s.
void imuCalibrate() {
  Serial.println(F("imu: keep the drone still for 2 s"));
  float sum[3] = {0, 0, 0};
  uint16_t good = 0;
  for (uint16_t i = 0; i < 500; i++) {
    int16_t g[3];
    if (readRaw3(GYRO_ADDR, g)) {
      for (uint8_t a = 0; a < 3; a++) sum[a] += g[a];
      good++;
    }
    delayMicroseconds(LOOP_US);  // Setup only. The main loop does not wait like this.
  }
  if (good < 400) {
    Serial.println(F("imu: gyro reads failed during calibration"));
    sensorFault = true;
    return;
  }
  for (uint8_t a = 0; a < 3; a++) gyroOffset[a] = sum[a] / good;

  // Start the angles from the accel, so that the filter does not have to settle.
  int16_t r[3];
  if (readRaw3(ACC_ADDR, r)) {
    float raw[3] = { (float)r[0], (float)r[1], (float)r[2] }, acc[3];
    mapAxes(ACC_MAP, raw, acc);
    pitchDeg = degrees(atan2(acc[0], sqrt(acc[1] * acc[1] + acc[2] * acc[2])));
    rollDeg  = degrees(atan2(acc[1], acc[2]));
  }
}

void imuUpdate() {
  int16_t gr[3], ar[3];
  bool ok = readRaw3(GYRO_ADDR, gr) && readRaw3(ACC_ADDR, ar);
  if (!ok) {
    // Keep the last values. After 100 ms of failed reads, set the fault.
    // safety.ino disarms on a sensor fault.
    if (failCount < 255) failCount++;
    if (failCount >= SENSOR_FAULT_CYCLES) sensorFault = true;
    return;
  }
  failCount = 0;

  float graw[3], g[3], araw[3], a[3];
  for (uint8_t i = 0; i < 3; i++) {
    graw[i] = (gr[i] - gyroOffset[i]) * GYRO_DPS_PER_LSB;
    araw[i] = ar[i];  // Only the ratios are used, so no scale is necessary.
  }
  mapAxes(GYRO_MAP, graw, g);
  mapAxes(ACC_MAP, araw, a);

  // Rates in the sign conventions at the top of this tab.
  // A positive rotation about +Y (left) moves the nose down.
  // A positive rotation about +X (forward) moves the right side down.
  // A positive rotation about +Z (up) turns the nose left.
  pitchRate = -g[1];
  rollRate  =  g[0];
  yawRate   = -g[2];

  float accPitch = degrees(atan2(a[0], sqrt(a[1] * a[1] + a[2] * a[2])));
  float accRoll  = degrees(atan2(a[1], a[2]));

  pitchDeg = FILTER_GYRO_WEIGHT * (pitchDeg + pitchRate * dtSec) + (1 - FILTER_GYRO_WEIGHT) * accPitch;
  rollDeg  = FILTER_GYRO_WEIGHT * (rollDeg  + rollRate  * dtSec) + (1 - FILTER_GYRO_WEIGHT) * accRoll;
}
