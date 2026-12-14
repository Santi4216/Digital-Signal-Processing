// Simulated MPU6050 + test driver for the real IMU_ESP32.ino firmware.
//
// Usage: fw_sim <scenario.txt>
//   stdout : what the ESP32 would send over the serial port
//   stderr : "[sim] ..." diagnostics read by tests/run_tests.py
//
// The sensor follows the motion described in the scenario file, with a fixed random
// seed, constant biases (so the firmware calibration has something to remove) and
// Gaussian noise.
#include "Wire.h"

#include <math.h>
#include <string.h>
#include <random>
#include <string>
#include <vector>

void setup();
void loop();

namespace {

const double PI = 3.14159265358979323846;

struct Segment { double dur, gx, gy, gz; };

std::vector<Segment> g_segments;
double g_fail_start = -1, g_fail_end = -1;   // I2C failure window (stream seconds)
bool g_streaming = false;                    // false while setup() runs
uint64_t g_t0 = 0;                           // virtual time when streaming started
std::mt19937 g_rng(42);
std::normal_distribution<double> g_gauss(0.0, 1.0);

// Simulated sensor characteristics
const double ACCEL_BIAS[3] = {0.010, -0.015, 0.020};  // g
const double GYRO_BIAS[3] = {0.50, -0.30, 0.20};      // deg/s
const double ACCEL_NOISE = 0.004;                     // g (1 sigma)
const double GYRO_NOISE = 0.05;                       // deg/s (1 sigma)

bool load_scenario(const char* path) {
  FILE* f = fopen(path, "r");
  if (!f) return false;
  char line[256];
  while (fgets(line, sizeof line, f)) {
    char* hash = strchr(line, '#');
    if (hash) *hash = 0;                              // strip comments
    double a, b, c, d;
    if (sscanf(line, "i2c_fail %lf %lf", &a, &b) == 2) { g_fail_start = a; g_fail_end = b; }
    else if (sscanf(line, "%lf %lf %lf %lf", &a, &b, &c, &d) == 4) g_segments.push_back({a, b, c, d});
  }
  fclose(f);
  return !g_segments.empty();
}

// True attitude (deg) and body rates (deg/s) at stream time t
void truth(double t, double& roll, double& pitch, double& yaw, double& gx, double& gy, double& gz) {
  roll = pitch = yaw = gx = gy = gz = 0;
  double elapsed = 0;
  for (const Segment& s : g_segments) {
    double dt = t - elapsed;
    if (dt <= 0) break;
    double used = dt < s.dur ? dt : s.dur;
    roll += s.gx * used; pitch += s.gy * used; yaw += s.gz * used;
    if (dt < s.dur) { gx = s.gx; gy = s.gy; gz = s.gz; }
    elapsed += s.dur;
  }
}

int16_t to_raw(double value, double scale) {
  double v = value * scale;
  return (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
}

}  // namespace

bool sim_i2c_failing() {
  if (!g_streaming) return false;
  double t = (g_micros - g_t0) / 1e6;
  return t >= g_fail_start && t < g_fail_end;
}

void sim_fill_frame(uint8_t* out) {
  double t = g_streaming ? (g_micros - g_t0) / 1e6 : 0.0;
  double roll, pitch, yaw, gx, gy, gz;
  truth(t, roll, pitch, yaw, gx, gy, gz);

  // Gravity in the sensor frame, consistent with the convention used by the GUI:
  // roll = atan2(ay, az), pitch = atan2(-ax, hypot(ay, az))
  double r = roll * PI / 180.0, p = pitch * PI / 180.0;
  double ax = -sin(p), ay = sin(r) * cos(p), az = cos(r) * cos(p);

  int16_t raw[7] = {
      to_raw(ax + ACCEL_BIAS[0] + ACCEL_NOISE * g_gauss(g_rng), 16384.0),
      to_raw(ay + ACCEL_BIAS[1] + ACCEL_NOISE * g_gauss(g_rng), 16384.0),
      to_raw(az + ACCEL_BIAS[2] + ACCEL_NOISE * g_gauss(g_rng), 16384.0),
      0,  // temperature (unused by the firmware)
      to_raw(gx + GYRO_BIAS[0] + GYRO_NOISE * g_gauss(g_rng), 131.0),
      to_raw(gy + GYRO_BIAS[1] + GYRO_NOISE * g_gauss(g_rng), 131.0),
      to_raw(gz + GYRO_BIAS[2] + GYRO_NOISE * g_gauss(g_rng), 131.0)};
  for (int i = 0; i < 7; i++) {                      // big-endian, like the real chip
    out[2 * i] = (uint8_t)((uint16_t)raw[i] >> 8);
    out[2 * i + 1] = (uint8_t)((uint16_t)raw[i] & 0xFF);
  }
}

int main(int argc, char** argv) {
  if (argc < 2 || !load_scenario(argv[1])) {
    fprintf(stderr, "usage: fw_sim <scenario.txt>\n");
    return 2;
  }
  setup();                                           // firmware startup + calibration
  g_streaming = true;
  g_t0 = g_micros;

  double total = 0;
  for (const Segment& s : g_segments) total += s.dur;
  while ((g_micros - g_t0) / 1e6 < total + 0.5) {    // run the firmware main loop
    loop();
    g_micros += 50;                                  // ~50 us per loop() pass
  }

  fprintf(stderr, "[sim] regs: PWR_MGMT_1=0x%02X CONFIG=0x%02X GYRO_CONFIG=0x%02X ACCEL_CONFIG=0x%02X\n",
          g_regs[0x6B], g_regs[0x1A], g_regs[0x1B], g_regs[0x1C]);
  fprintf(stderr, "[sim] data reads attempted: %d\n", g_i2c_reads);
  return 0;
}
