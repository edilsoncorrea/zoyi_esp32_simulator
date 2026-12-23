#pragma once
#include <cstdint>

namespace sim {

enum class Shape : uint8_t { Dc, Sine, Square, Triangle, Ramp, Uart };

// What is connected to an input, before the front end.
struct Signal {
    Shape shape = Shape::Sine;
    double hertz = 1000;     // for Uart: baud / frame bits, see uartHertz()
    double amplitude = 1;    // volts, peak
    double offset = 0;       // volts
    double duty = 50;        // percent, Square only
    double noise = 0.02;     // volts, peak
};

// Full circle = 2^32. Returns -32767..32767. Integer only: the C3 has no FPU.
int32_t shapeAt(Shape shape, uint32_t phase, uint32_t dutyPhase);
double shapeMean(const Signal &s); // -1..1

constexpr unsigned kUartBits = 160; // one repetition: the text plus idle time
double uartHertz(double baud);
const char *uartText();

// The same index of the same capture always gives the same noise.
inline uint32_t noiseAt(uint32_t seed, uint32_t index) {
    uint32_t x = (index + 0x9E3779B9u) * 0x85EBCA6Bu ^ seed;
    x ^= x >> 15; x *= 0x2C1B3C6Du; x ^= x >> 12; x *= 0x297A2D39u;
    return x ^ (x >> 15);
}

} // namespace sim
