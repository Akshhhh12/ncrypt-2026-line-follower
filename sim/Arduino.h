// Minimal Arduino-ESP32 API for running the robot sketches on a PC.
// Time, pins, ADC and motors are backed by the physics model in sim.cpp.
#pragma once
#ifndef _CRT_SECURE_NO_WARNINGS
#define _CRT_SECURE_NO_WARNINGS
#endif
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#define HIGH 0x1
#define LOW 0x0
#define INPUT 0x01
#define OUTPUT 0x03
#define INPUT_PULLUP 0x05

void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
int digitalRead(uint8_t pin);
uint16_t analogRead(uint8_t pin);
void analogWrite(uint8_t pin, int value);
void analogReadResolution(uint8_t bits);
unsigned long millis();
unsigned long micros();
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);

// same as Arduino-ESP32 3.1.3 WMath.cpp
inline long map(long x, long in_min, long in_max, long out_min, long out_max) {
  const long run = in_max - in_min;
  if (run == 0) return -1;
  return ((x - in_min) * (out_max - out_min)) / run + out_min;
}

#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))

class SimSerial {
 public:
  std::string out;     // everything the sketch printed
  std::string in;      // pending input
  bool echo = false;

  void begin(unsigned long) {}
  size_t write(const char *s);
  size_t print(const char *s) { return write(s); }
  size_t print(char c) { char b[2] = {c, 0}; return write(b); }
  size_t print(int v) { return printf("%d", v); }
  size_t print(unsigned v) { return printf("%u", v); }
  size_t print(long v) { return printf("%ld", v); }
  size_t print(unsigned long v) { return printf("%lu", v); }
  size_t print(double v, int digits = 2) { return printf("%.*f", digits, v); }
  size_t println() { return write("\r\n"); }
  template <typename T>
  size_t println(T v) { size_t n = print(v); return n + println(); }
  size_t println(double v, int digits) { size_t n = print(v, digits); return n + println(); }
  size_t printf(const char *fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    return write(buf);
  }
  int available() { return (int)in.size(); }
  int read() {
    if (in.empty()) return -1;
    int c = (unsigned char)in[0];
    in.erase(0, 1);
    return c;
  }
};
extern SimSerial Serial;
