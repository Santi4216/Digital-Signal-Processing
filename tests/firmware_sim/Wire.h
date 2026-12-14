// Host-side simulation of the Arduino / ESP32 API used by IMU_ESP32.ino.
//
// Including this file instead of the real <Wire.h> lets the UNMODIFIED firmware be
// compiled and run on a normal computer:
//   - Wire emulates an MPU6050 register map (WHO_AM_I, configuration registers and
//     the 14-byte burst read of accelerometer, temperature and gyroscope).
//   - Serial prints to stdout.
//   - Time is virtual: delay() and I2C transfers advance a fake clock, so the run is
//     fast and fully deterministic.
//
// The sensor data itself comes from sim_main.cpp (sim_fill_frame / sim_i2c_failing).
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <math.h>
#include <deque>

#define HEX 16

inline uint64_t g_micros = 0;          // virtual clock in microseconds
inline uint8_t g_regs[256] = {0};      // registers written by the firmware
inline int g_i2c_reads = 0;            // number of 14-byte data reads attempted

void sim_fill_frame(uint8_t* out14);   // provided by sim_main.cpp
bool sim_i2c_failing();                // provided by sim_main.cpp

inline uint32_t millis() { return (uint32_t)(g_micros / 1000); }
inline uint32_t micros() { return (uint32_t)(g_micros); }
inline void delay(uint32_t ms) { g_micros += (uint64_t)ms * 1000; }

struct TwoWire {
  int tx_count = 0;
  uint8_t ptr = 0;
  std::deque<uint8_t> rx;

  void begin(int, int) {}
  void setClock(uint32_t) {}
  void beginTransmission(uint8_t) { tx_count = 0; }
  size_t write(uint8_t b) {
    if (tx_count == 0) ptr = b;                    // register pointer
    else if (tx_count == 1) g_regs[ptr] = b;       // register write
    tx_count++;
    return 1;
  }
  uint8_t endTransmission(bool = true) {
    g_micros += 100;                               // bus time
    return sim_i2c_failing() ? 2 : 0;              // 2 = NACK on address
  }
  size_t requestFrom(int, int, bool = true) {
    g_micros += 350;                               // ~14 bytes at 400 kHz
    rx.clear();
    if (ptr == 0x3B) g_i2c_reads++;
    if (ptr == 0x3B && sim_i2c_failing()) return 0;
    if (ptr == 0x75) { rx.push_back(0x68); return 1; }   // WHO_AM_I
    if (ptr == 0x3B) {
      uint8_t frame[14];
      sim_fill_frame(frame);
      for (int i = 0; i < 14; i++) rx.push_back(frame[i]);
      return 14;
    }
    return 0;
  }
  int read() {                                     // -1 when no data, like the real Wire
    if (rx.empty()) return -1;
    int v = rx.front();
    rx.pop_front();
    return v;
  }
};
inline TwoWire Wire;

struct SerialSim {
  void begin(long) {}
  size_t print(const char* s) { fputs(s, stdout); return 1; }
  size_t print(char c) { fputc(c, stdout); return 1; }
  size_t print(float v, int digits = 2) { printf("%.*f", digits, v); return 1; }
  size_t println(const char* s) { puts(s); return 1; }
  size_t println(float v, int digits = 2) { printf("%.*f\n", digits, v); return 1; }
  size_t println(unsigned int v) { printf("%u\n", v); return 1; }
  size_t println(uint8_t v, int base) { printf(base == 16 ? "%X\n" : "%u\n", v); return 1; }
};
inline SerialSim Serial;
