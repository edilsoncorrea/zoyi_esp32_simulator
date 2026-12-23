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

double shapeMean(const Signal &s); // -1..1

constexpr unsigned kUartBits = 160; // one repetition: the text plus idle time
struct SineTable { int16_t v[1025]; SineTable(); };
struct UartTable { bool high[kUartBits]; UartTable(); };
extern const SineTable sineTable;
extern const UartTable uartTable;

// Full circle = 2^32. Returns -32767..32767. Integer only: the C3 has no FPU. The shape is a
// template argument so that the loop over a record chooses it once, not once per sample.
template <Shape S> inline int32_t shapeOf(uint32_t phase, uint32_t dutyPhase) {
    switch (S) {
    case Shape::Dc: return 0;
    case Shape::Sine: {
        const int16_t *at = sineTable.v + (phase >> 22);
        return at[0] + (((at[1] - at[0]) * int32_t((phase >> 6) & 0xFFFF)) >> 16);
    }
    case Shape::Square: return phase < dutyPhase ? 32767 : -32767;
    case Shape::Triangle: {
        const uint32_t p = phase >> 15; // 0..131071
        return p < 65536 ? int32_t(p) - 32767 - (p == 65535) : 98303 - int32_t(p) + (p == 131071);
    }
    case Shape::Ramp: { const int32_t v = int32_t(phase >> 16) - 32768; return v < -32767 ? -32767 : v; }
    case Shape::Uart: return uartTable.high[(uint64_t(phase) * kUartBits) >> 32] ? 32767 : -32767;
    }
    return 0;
}

inline int32_t shapeAt(Shape shape, uint32_t phase, uint32_t dutyPhase) {
    switch (shape) {
    case Shape::Dc: return shapeOf<Shape::Dc>(phase, dutyPhase);
    case Shape::Sine: return shapeOf<Shape::Sine>(phase, dutyPhase);
    case Shape::Square: return shapeOf<Shape::Square>(phase, dutyPhase);
    case Shape::Triangle: return shapeOf<Shape::Triangle>(phase, dutyPhase);
    case Shape::Ramp: return shapeOf<Shape::Ramp>(phase, dutyPhase);
    case Shape::Uart: return shapeOf<Shape::Uart>(phase, dutyPhase);
    }
    return 0;
}
double uartHertz(double baud);
const char *uartText();

// The same index of the same capture always gives the same noise.
inline uint32_t noiseAt(uint32_t seed, uint32_t index) {
    uint32_t x = (index + 0x9E3779B9u) * 0x85EBCA6Bu ^ seed;
    x ^= x >> 15; x *= 0x2C1B3C6Du; x ^= x >> 12; x *= 0x297A2D39u;
    return x ^ (x >> 15);
}

} // namespace sim
