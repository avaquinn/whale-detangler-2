#pragma once
//just enough of the Arduino core to build the real console.cpp on a PC
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <deque>
#include <string>
#include <type_traits>
#define HIGH 1
#define LOW 0
#define A0 14
#define A1 15
#define A2 16
#define F(s) s
#define PSTR(s) s
#define strcmp_P strcmp

extern uint32_t g_fake_ms; //the test moves this clock by hand
inline uint32_t millis() { return g_fake_ms; }
inline void delay(uint32_t ms) { g_fake_ms += ms; }

struct Print {
  std::string out; //everything printed so far
  void print(const char *s) { out += s; }
  void print(char c) { out += c; }
  template <class N, class = std::enable_if_t<std::is_arithmetic<N>::value>>
  void print(N n) { out += std::to_string(n); }
  void println() { out += "\n"; }
  template <class T> void println(T v) { print(v); println(); }
  void println(double v, int) { print(v); println(); }
};

struct FakeSerial : Print {
  std::deque<char> in; //bytes waiting to be read
  int available() const { return (int)in.size(); }
  int read() {
    char c = in.front();
    in.pop_front();
    return c;
  }
};
extern FakeSerial Serial;
