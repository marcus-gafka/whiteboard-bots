// Runs firmware/plotter/plotter.ino on this computer with a pretend clock and
// pins. Reads lines from stdin: "!<ms>" sends an S that long into the next
// command, "?" prints "<pos1> <pos2> <us of last command> <motors on>", and
// anything else goes to the firmware.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
using std::max;
using std::min;
typedef unsigned char byte;
enum { LOW, HIGH, OUTPUT };
#define F(text) text

double now = 0, stopAt = -1;
int pins[20];
long pos[2];
std::string input;

unsigned long micros() { now += 4; return (unsigned long)now; }
void delay(unsigned long ms) { now += ms * 1000.0; }
void delayMicroseconds(int us) { now += us; }
void pinMode(int, int) {}
bool isDigit(char c) { return c >= '0' && c <= '9'; }
void digitalWrite(int pin, int value) {
  now += 4;
  // A driver only steps on a rising edge while it is enabled (pin 8 low).
  if ((pin == 2 || pin == 3) && value && !pins[pin] && !pins[8]) pos[pin - 2] += pins[pin + 3] ? 1 : -1;
  pins[pin] = value;
}
struct {
  void begin(long) {}
  int available() {
    if (stopAt >= 0 && now >= stopAt) { stopAt = -1; input += "S\n"; }
    return input.size();
  }
  int read() { char c = input[0]; input.erase(0, 1); return c; }
  void println(const char *text) { std::cout << text << std::endl; }
} Serial;

#include "plotter.ino"

int main() {
  setup();
  double took = 0, stopMs = -1;
  for (std::string text; std::getline(std::cin, text);) {
    if (text[0] == '?') {
      std::cout << pos[0] << ' ' << pos[1] << ' ' << (long)took << ' ' << !pins[8] << std::endl;
    } else if (text[0] == '!') {
      stopMs = atof(text.c_str() + 1);
    } else {
      const double start = now;
      if (stopMs >= 0) stopAt = now + stopMs * 1000;
      stopMs = -1;
      input += text + "\n";
      loop();
      took = now - start;
    }
  }
}
