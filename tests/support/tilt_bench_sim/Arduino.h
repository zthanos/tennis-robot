// Host stub: just enough Arduino to run 01_tilt_bench_mega.ino on a PC.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#define F(x) (x)
#define ISR(v) void v()
#define _BV(b) (1 << (b))
#define INPUT_PULLUP 2
#define OUTPUT 1
#define HIGH 1
#define LOW 0
#define A10 64
#define A11 65
#define PCIF2 2
#define PCINT18 2
#define PCIE2 2
typedef char __FlashStringHelper;
extern uint8_t PINK, PCIFR, PCMSK2, PCICR;
inline void noInterrupts() {}
inline void interrupts() {}
unsigned long millis();
void pinMode(int, int);
void digitalWrite(int, int);
int digitalRead(int);
void analogWrite(int, int);
struct SerialStub {
  void begin(unsigned long) {}
  int available();
  int read();
  void print(const char *s) { fputs(s, stdout); }
  void print(char c) { putchar(c); }
  void print(int v) { printf("%d", v); }
  void print(long v) { printf("%ld", v); }
  void print(unsigned long v) { printf("%lu", v); }
  template <class T> void println(T v) { print(v); fputs("\r\n", stdout); fflush(stdout); }
};
extern SerialStub Serial;
