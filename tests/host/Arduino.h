#pragma once

// Minimal, deterministic Arduino substitute for one sketch per test executable.
// Serial input is already tokenized. No UART timing or electrical model here.
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <sstream>

using std::abs;
constexpr float PI = 3.14159265358979323846f;
enum { LOW, HIGH, INPUT_PULLUP, OUTPUT, CHANGE };
int pins[20] = {};
void (*handlers[20])() = {};
unsigned long nowMs = 0;
unsigned long millis() { return nowMs; }
void pinMode(int, int) {}
void noInterrupts() {}
void interrupts() {}
int digitalPinToInterrupt(int pin) { return pin; }
void attachInterrupt(int pin, void (*handler)(), int) { handlers[pin] = handler; }
int digitalRead(int pin) { return pins[pin]; }
void digitalWrite(int pin, int value) { pins[pin] = value; }
void analogWrite(int pin, int value) {
    assert(value >= 0 && value <= 255);
    pins[pin] = value;
}
template <typename T, typename L, typename H>
T constrain(T value, L low, H high) {
    return std::min(std::max(value, T(low)), T(high));
}

struct TestSerial {
    std::deque<double> input;
    std::ostringstream output;
    void begin(long baud) { assert(baud == 115200); }
    int available() { return int(input.size()); }
    double next() {
        assert(available());
        double value = input.front();
        input.pop_front();
        return value;
    }
    int read() { return int(next()); }
    int parseInt() { return int(next()); }
    float parseFloat() { return float(next()); }
    template <class T> void print(T value) { output << value; }
    void print(float value, int places) {
        output << std::fixed << std::setprecision(places) << value;
    }
    template <class T> void println(T value) { print(value); output << '\n'; }
    void println(float value, int places) { print(value, places); output << '\n'; }
} Serial;

void forwardTick() {
    // A rising with B low on the left, high on the mirrored right.
    pins[2] = pins[3] = HIGH;
    pins[4] = LOW;
    pins[5] = HIGH;
    assert(handlers[2] && handlers[3]);
    handlers[2]();
    handlers[3]();
}
