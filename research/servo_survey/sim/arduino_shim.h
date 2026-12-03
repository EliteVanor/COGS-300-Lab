// Minimal Arduino Uno stand-in so wall_line_follower.ino compiles and runs on a PC.
// Only what the sketch uses. The hardware side (motors, encoders, ultrasonics) lives in sim.cpp.
#pragma once
#include <cstdint>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <type_traits>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define A0 14
#define A1 15
#define A2 16
#define A3 17
#define A4 18
#define A5 19
#define PC0 0
#define PC1 1
#define PC2 2
#define PC3 3
#define PC4 4
#define PC5 5
#define PCIE1 1
#define F(x) x
#define _BV(b) (1 << (b))
#define constrain(x, a, b) ((x) < (a) ? (a) : ((x) > (b) ? (b) : (x)))
#define ISR(vec) void isr_##vec()

template <class A, class B> inline typename std::common_type<A, B>::type max(A a, B b) { return a > b ? a : b; }
template <class A, class B> inline typename std::common_type<A, B>::type min(A a, B b) { return a < b ? a : b; }

extern volatile uint8_t PINC, PCICR, PCMSK1;
unsigned long micros();
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);
void pinMode(int, int);
void digitalWrite(int pin, int v);
void analogWrite(int pin, int v);
long pulseIn(int pin, int state, unsigned long timeoutUs);
inline void noInterrupts() {}
inline void interrupts() {}

// Serial output is silent unless SIM_SERIAL is set in the environment (then it goes to stdout).
struct SerialStub {
  bool on() const { static int e = getenv("SIM_SERIAL") ? 1 : 0; return e; }
  void begin(long) {}
  void print(const char* v) { if (on()) printf("%s", v); }
  void print(char v) { if (on()) printf("%c", v); }
  void print(int v) { if (on()) printf("%d", v); }
  void print(unsigned long v) { if (on()) printf("%lu", v); }
  void print(double v) { if (on()) printf("%.2f", v); }
  void println(const char* v) { if (on()) printf("%s\n", v); }
  void println(int v) { if (on()) printf("%d\n", v); }
  void println(unsigned long v) { if (on()) printf("%lu\n", v); }
  void println(double v) { if (on()) printf("%.2f\n", v); }
};
extern SerialStub Serial;
