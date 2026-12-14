/*
 * ESP32 + MPU6050 IMU Streamer
 * ----------------------------
 * Streams accelerometer and gyroscope data at 100 Hz over USB serial for the
 * Python 3D visualizer (imu_simulator.py).
 *
 * Serial protocol (115200 baud, one sample per line):
 *     ax,ay,az,gx,gy,gz,timestamp_us\n
 *     ax, ay, az   : acceleration in g      (full scale +/-2 g)
 *     gx, gy, gz   : angular rate in deg/s  (full scale +/-250 deg/s)
 *     timestamp_us : micros() right before the sensor read (32-bit, wraps
 *                    every ~71.6 min). The receiver uses the difference
 *                    between samples as the real integration time step.
 *
 * Status and error messages start with '#' so that the receiver can tell
 * them apart from data lines and ignore them.
 *
 * Connections:
 *     MPU6050 VCC -> ESP32 3.3V
 *     MPU6050 GND -> ESP32 GND
 *     MPU6050 SCL -> ESP32 GPIO22
 *     MPU6050 SDA -> ESP32 GPIO21
 *
 * Startup: keep the sensor FLAT (Z axis up) and STILL until calibration ends.
 * Opening the serial port from a PC usually resets the ESP32, so calibration
 * runs again every time the visualizer connects.
 */

#include <Wire.h>

// ==================== MPU6050 DEFINITIONS ====================
#define MPU6050_ADDR 0x68

// Registers
#define WHO_AM_I     0x75
#define PWR_MGMT_1   0x6B
#define ACCEL_XOUT_H 0x3B
#define CONFIG       0x1A
#define GYRO_CONFIG  0x1B
#define ACCEL_CONFIG 0x1C

// Conversion factors (LSB per unit)
#define ACCEL_SCALE 16384.0f  // +/-2 g
#define GYRO_SCALE  131.0f    // +/-250 deg/s

// ==================== CONFIGURATION ====================
const uint32_t SAMPLE_RATE_HZ = 100;
// Integer division is exact only when the rate divides 1000 (100 Hz -> 10 ms).
const uint32_t SAMPLE_PERIOD_MS = 1000 / SAMPLE_RATE_HZ;

const int CALIBRATION_SAMPLES = 1000;
const int CALIBRATION_DELAY_MS = 3;
// The accelerometer offsets are only valid if the board lies flat (Z up).
const float FLAT_TOLERANCE_G = 0.15f;

// ==================== STATE ====================
uint32_t lastSampleTime = 0;

// Raw sensor data
int16_t ax_raw, ay_raw, az_raw;
int16_t gx_raw, gy_raw, gz_raw;

// Calibration offsets (g and deg/s)
float ax_offset = 0, ay_offset = 0, az_offset = 0;
float gx_offset = 0, gy_offset = 0, gz_offset = 0;

// ==================== FUNCTION PROTOTYPES ====================
bool initMPU6050();
bool readMPU6050();
void calibrateSensor();
void writeRegister(uint8_t reg, uint8_t value);
bool readRegister(uint8_t reg, uint8_t &value);

// ==================== SETUP / LOOP ====================
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);     // SDA, SCL
  Wire.setClock(400000);  // 400 kHz Fast Mode I2C

  delay(100);

  // Block here until the sensor answers on the I2C bus
  while (!initMPU6050()) {
    Serial.println("# ERROR: MPU6050 not responding on I2C. Check wiring.");
    delay(1000);
  }

  Serial.println("# Calibrating... keep sensor flat and still!");
  calibrateSensor();
  Serial.println("# Calibration complete.");

  delay(1000);
  lastSampleTime = millis();
}

void loop() {
  const uint32_t now = millis();
  if (now - lastSampleTime < SAMPLE_PERIOD_MS) {
    return;
  }

  // Advance by a fixed step so the 100 Hz rate does not drift.
  // If we fell more than one period behind, resynchronize instead of bursting.
  lastSampleTime += SAMPLE_PERIOD_MS;
  if (now - lastSampleTime >= SAMPLE_PERIOD_MS) {
    lastSampleTime = now;
  }

  const uint32_t timestampUs = micros();
  if (!readMPU6050()) {
    // Never send garbage: skip this sample and report occasionally
    static uint32_t readErrors = 0;
    if ((++readErrors % 100) == 1) {
      Serial.println("# WARNING: I2C read failed, sample skipped.");
    }
    return;
  }

  // Convert raw values to physical units (g and deg/s)
  const float ax = (ax_raw / ACCEL_SCALE) - ax_offset;
  const float ay = (ay_raw / ACCEL_SCALE) - ay_offset;
  const float az = (az_raw / ACCEL_SCALE) - az_offset;

  const float gx = (gx_raw / GYRO_SCALE) - gx_offset;
  const float gy = (gy_raw / GYRO_SCALE) - gy_offset;
  const float gz = (gz_raw / GYRO_SCALE) - gz_offset;

  // CSV: ax,ay,az,gx,gy,gz,timestamp_us
  Serial.print(ax, 4); Serial.print(',');
  Serial.print(ay, 4); Serial.print(',');
  Serial.print(az, 4); Serial.print(',');
  Serial.print(gx, 4); Serial.print(',');
  Serial.print(gy, 4); Serial.print(',');
  Serial.print(gz, 4); Serial.print(',');
  Serial.println(timestampUs);
}

// ==================== MPU6050 ====================
// Returns false if the sensor does not answer on the I2C bus.
bool initMPU6050() {
  uint8_t id = 0;
  if (!readRegister(WHO_AM_I, id)) {
    return false;
  }
  if (id != MPU6050_ADDR) {
    // Some clones report a different ID; warn but keep going
    Serial.print("# WARNING: unexpected WHO_AM_I = 0x");
    Serial.println(id, HEX);
  }

  // Wake up from sleep mode
  writeRegister(PWR_MGMT_1, 0x00);
  delay(100);

  // Digital Low Pass Filter: DLPF_CFG = 3 (~44 Hz bandwidth)
  writeRegister(CONFIG, 0x03);
  // Gyroscope full scale: +/-250 deg/s
  writeRegister(GYRO_CONFIG, 0x00);
  // Accelerometer full scale: +/-2 g
  writeRegister(ACCEL_CONFIG, 0x00);

  delay(100);
  return true;
}

// Reads one 16-bit big-endian value. The two reads are sequenced explicitly:
// in `(Wire.read() << 8) | Wire.read()` the C++ evaluation order of the two
// operands is unspecified, so high and low bytes could be swapped.
int16_t readInt16() {
  const uint8_t high = Wire.read();
  const uint8_t low = Wire.read();
  return (int16_t)((high << 8) | low);
}

// Reads accelerometer, temperature and gyroscope (14 bytes) in one burst.
// Returns false if the transfer failed or was incomplete.
bool readMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom(MPU6050_ADDR, 14, true) != 14) {
    return false;
  }

  ax_raw = readInt16();
  ay_raw = readInt16();
  az_raw = readInt16();
  readInt16();            // Temperature (unused)
  gx_raw = readInt16();
  gy_raw = readInt16();
  gz_raw = readInt16();
  return true;
}

// Averages the sensor at rest.
//  - Gyro offsets (bias) are always applied.
//  - Accelerometer offsets are applied only if the board is flat with Z up
//    (ax ~ 0, ay ~ 0, az ~ +1 g). Otherwise gravity would be subtracted as if
//    it were a bias and the 1 g magnitude would be destroyed.
void calibrateSensor() {
  int32_t ax_sum = 0, ay_sum = 0, az_sum = 0;
  int32_t gx_sum = 0, gy_sum = 0, gz_sum = 0;
  int valid = 0;

  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    if (readMPU6050()) {
      ax_sum += ax_raw;
      ay_sum += ay_raw;
      az_sum += az_raw;
      gx_sum += gx_raw;
      gy_sum += gy_raw;
      gz_sum += gz_raw;
      valid++;
    }
    delay(CALIBRATION_DELAY_MS);
  }

  if (valid < CALIBRATION_SAMPLES / 2) {
    Serial.println("# WARNING: too many I2C errors, calibration skipped.");
    return;
  }

  const float n = (float)valid;
  const float ax_mean = ax_sum / (n * ACCEL_SCALE);
  const float ay_mean = ay_sum / (n * ACCEL_SCALE);
  const float az_mean = az_sum / (n * ACCEL_SCALE);

  gx_offset = gx_sum / (n * GYRO_SCALE);
  gy_offset = gy_sum / (n * GYRO_SCALE);
  gz_offset = gz_sum / (n * GYRO_SCALE);

  const bool flat = fabsf(ax_mean) < FLAT_TOLERANCE_G &&
                    fabsf(ay_mean) < FLAT_TOLERANCE_G &&
                    fabsf(az_mean - 1.0f) < FLAT_TOLERANCE_G;
  if (flat) {
    ax_offset = ax_mean;
    ay_offset = ay_mean;
    az_offset = az_mean - 1.0f;  // Keep 1 g of gravity on Z
  } else {
    Serial.println("# WARNING: board not flat (Z up); accelerometer offsets not applied.");
  }
}

// ==================== I2C HELPERS ====================
void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission(true);
}

// Returns false if the I2C transfer failed.
bool readRegister(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom(MPU6050_ADDR, 1, true) != 1) {
    return false;
  }
  value = Wire.read();
  return true;
}
