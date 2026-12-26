// Runs the real tilt bench sketch against a simple motor model.
// stdin/stdout = the Mega serial port. Lines starting with '!' control the
// model instead of the sketch:
//   !estop 0|1   contact open (1) or closed (0)
//   !jam 0|1     shaft blocked
//   !flip 0|1    encoder channels swapped
#include "Arduino.h"
#include <chrono>
#include <deque>
#include <fcntl.h>
#include <thread>
#include <unistd.h>

uint8_t PINK = 0, PCIFR, PCMSK2, PCICR;
SerialStub Serial;
static int pins[80];
static bool estopOpen = false, jam = false, flip = false;
static std::deque<char> rx;
static std::string controlLine;
static bool atLineStart = true, inControl = false;

unsigned long millis() {
  static const auto t0 = std::chrono::steady_clock::now();
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now() - t0).count();
}
void pinMode(int, int) {}
void digitalWrite(int p, int v) { pins[p] = v; }
void analogWrite(int p, int v) { pins[p] = v; }
int digitalRead(int p) { return p == 33 ? (estopOpen ? HIGH : LOW) : pins[p]; }
int SerialStub::available() { return rx.size(); }
int SerialStub::read() { char c = rx.front(); rx.pop_front(); return c; }

#include SKETCH

static void control(const std::string &line) {
  const bool on = line.back() == '1';
  if (line.rfind("estop", 0) == 0) estopOpen = on;
  if (line.rfind("jam", 0) == 0) jam = on;
  if (line.rfind("flip", 0) == 0) flip = on;
}

static void pollInput() {
  char buf[256];
  ssize_t n = read(0, buf, sizeof buf);
  if (n == 0) exit(0);
  for (ssize_t i = 0; i < n; ++i) {
    const char c = buf[i];
    if (atLineStart && c == '!') { inControl = true; atLineStart = false; continue; }
    const bool end = c == '\n';
    if (inControl) {
      if (end) { control(controlLine); controlLine.clear(); inControl = false; }
      else controlLine += c;
    } else {
      rx.push_back(c);
    }
    atLineStart = end;
  }
}

static void pulse(int dir) {
  const bool b = (dir > 0) != flip;
  PINK = b ? _BV(3) : 0; PCINT2_vect();
  PINK |= _BV(2); PCINT2_vect();
  PINK = 0; PCINT2_vect();
}

int main() {
  fcntl(0, F_SETFL, O_NONBLOCK);
  setup();
  double speed = 0, phase = 0;  // counts/s
  unsigned long last = millis();
  for (;;) {
    pollInput();
    loop();
    const unsigned long now = millis();
    const double dt = (now - last) / 1000.0;
    last = now;
    const double duty = pins[40] ? pins[44] - pins[45] : 0;
    // 6 V supply: 251 rpm x 700.8 counts at 12 V, minus a friction band.
    double target = std::abs(duty) > 25 ? duty / 255 * 0.5 * 2932 * 0.8 : 0;
    speed += (target - speed) * (dt / 0.06 > 1 ? 1 : dt / 0.06);
    if (jam) speed = 0;
    phase += speed * dt;
    while (phase >= 1) { pulse(1); phase -= 1; }
    while (phase <= -1) { pulse(-1); phase += 1; }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}
