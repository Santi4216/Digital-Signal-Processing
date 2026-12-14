/*
 * ESP32 + MPU6050 IMU Sensor
 * High-frequency data streaming (100 Hz) for Python 3D visualization
 * 
 * Connections:
 * MPU6050 VCC  -> ESP32 3.3V
 * MPU6050 GND  -> ESP32 GND
 * MPU6050 SCL  -> ESP32 GPIO22
 * MPU6050 SDA  -> ESP32 GPIO21
 */

#include <Wire.h>

// MPU6050 I2C Address
#define MPU6050_ADDR 0x68

// MPU6050 Registers
#define PWR_MGMT_1   0x6B
#define ACCEL_XOUT_H 0x3B
#define GYRO_XOUT_H  0x43
#define CONFIG       0x1A
#define GYRO_CONFIG  0x1B
#define ACCEL_CONFIG 0x1C

// Conversion factors
#define ACCEL_SCALE 16384.0  // For ±2g
#define GYRO_SCALE  131.0    // For ±250°/s

// Timing configuration
unsigned long lastTime = 0;
const int SAMPLE_RATE = 100; // Hz
const int SAMPLE_PERIOD = 1000 / SAMPLE_RATE; // ms

// Raw sensor data
int16_t ax_raw, ay_raw, az_raw;
int16_t gx_raw, gy_raw, gz_raw;
int16_t temperature_raw;

// Calibration offsets
float ax_offset = 0, ay_offset = 0, az_offset = 0;
float gx_offset = 0, gy_offset = 0, gz_offset = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);    // SDA, SCL
  Wire.setClock(400000); // 400kHz Fast Mode I2C
  
  delay(100);
  
  // Initialize MPU6050 registers
  initMPU6050();
  
  // Startup bias calibration (keep sensor flat and stationary)
  Serial.println("Calibrating... Keep sensor still!");
  calibrateSensor();
  Serial.println("Calibration complete!");
  
  delay(1000);
}

void loop() {
  unsigned long currentTime = millis();
  
  if (currentTime - lastTime >= SAMPLE_PERIOD) {
    lastTime = currentTime;
    
    // Read raw sensor registers
    readMPU6050();
    
    // Convert raw values to physical units (g and °/s)
    float ax = (ax_raw / ACCEL_SCALE) - ax_offset;
    float ay = (ay_raw / ACCEL_SCALE) - ay_offset;
    float az = (az_raw / ACCEL_SCALE) - az_offset;
    
    float gx = (gx_raw / GYRO_SCALE) - gx_offset;
    float gy = (gy_raw / GYRO_SCALE) - gy_offset;
    float gz = (gz_raw / GYRO_SCALE) - gz_offset;
    
    // Stream data in CSV format: ax,ay,az,gx,gy,gz
    Serial.print(ax, 4); Serial.print(",");
    Serial.print(ay, 4); Serial.print(",");
    Serial.print(az, 4); Serial.print(",");
    Serial.print(gx, 4); Serial.print(",");
    Serial.print(gy, 4); Serial.print(",");
    Serial.println(gz, 4);
  }
}

void initMPU6050() {
  // Wake up MPU6050 from sleep mode
  writeRegister(PWR_MGMT_1, 0x00);
  delay(100);
  
  // Configure Digital Low Pass Filter (DLPF_CFG = 3 -> ~44Hz bandwidth)
  writeRegister(CONFIG, 0x03);
  
  // Set Gyroscope full-scale range to ±250 °/s
  writeRegister(GYRO_CONFIG, 0x00);
  
  // Set Accelerometer full-scale range to ±2g
  writeRegister(ACCEL_CONFIG, 0x00);
  
  delay(100);
}

void readMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, 14, true);
  
  // Read accelerometer (6 bytes)
  ax_raw = (Wire.read() << 8) | Wire.read();
  ay_raw = (Wire.read() << 8) | Wire.read();
  az_raw = (Wire.read() << 8) | Wire.read();
  
  // Read temperature (2 bytes - unused)
  temperature_raw = (Wire.read() << 8) | Wire.read();
  
  // Read gyroscope (6 bytes)
  gx_raw = (Wire.read() << 8) | Wire.read();
  gy_raw = (Wire.read() << 8) | Wire.read();
  gz_raw = (Wire.read() << 8) | Wire.read();
}

void calibrateSensor() {
  const int samples = 1000;
  long ax_sum = 0, ay_sum = 0, az_sum = 0;
  long gx_sum = 0, gy_sum = 0, gz_sum = 0;
  
  for (int i = 0; i < samples; i++) {
    readMPU6050();
    
    ax_sum += ax_raw;
    ay_sum += ay_raw;
    az_sum += az_raw;
    gx_sum += gx_raw;
    gy_sum += gy_raw;
    gz_sum += gz_raw;
    
    delay(3);
  }
  
  // Calculate floating-point bias offsets
  ax_offset = (float)ax_sum / (samples * ACCEL_SCALE);
  ay_offset = (float)ay_sum / (samples * ACCEL_SCALE);
  az_offset = ((float)az_sum / (samples * ACCEL_SCALE)) - 1.0; // Compensate 1g gravity on Z-axis
  
  gx_offset = (float)gx_sum / (samples * GYRO_SCALE);
  gy_offset = (float)gy_sum / (samples * GYRO_SCALE);
  gz_offset = (float)gz_sum / (samples * GYRO_SCALE);
}

void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission(true);
}
