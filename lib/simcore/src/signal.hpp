#pragma once
#include <cstdint>

namespace sim {

// HalfSine: the negative half is flat. PositiveSine: every half wave is positive.
// Trapezoid: rise, high, fall, low; without high and low it is a ramp of any symmetry.
// Uart: any of the digital patterns below.
enum class Shape : uint8_t { Dc, Sine, Square, Triangle, Ramp, Uart, HalfSine, PositiveSine, Trapezoid };

// Digital signals sent over and over.
enum class Pattern : uint8_t { Text, Crsf, Sbus, Dshot, Mavlink, Count };

// What is connected to an input, before the front end.
struct Signal {
    Shape shape = Shape::Sine;
    Pattern pattern = Pattern::Text; // Uart only
    double hertz = 1000;     // for Uart: see patternHertz()
    double amplitude = 1;    // volts, peak
    double offset = 0;       // volts
    double duty = 50;        // percent, Square only
    double noise = 0.02;     // volts, peak
    double rise = 25, high = 25, fall = 25; // percent of the period, Trapezoid only
};

double shapeMean(const Signal &s); // -1..1

// The adjustable parts of a shape, as phases.
struct Form {
    uint32_t duty = 0;
    uint32_t riseEnd = 0, highEnd = 0, fallEnd = 0; // Trapezoid
    uint32_t up = 0, down = 0;                      // its slopes, 65534 * 2^32 / length
    const uint8_t *slots = nullptr; uint32_t slotCount = 0; // Uart
    Form() = default;
    explicit Form(const Signal &s);
};

struct SineTable { int16_t v[1025]; SineTable(); };
extern const SineTable sineTable;

// Full circle = 2^32. Returns -32767..32767. Integer only: the C3 has no FPU. The shape is a
// template argument so that the loop over a record chooses it once, not once per sample.
template <Shape S> inline int32_t shapeOf(uint32_t phase, const Form &form) {
    switch (S) {
    case Shape::Dc: return 0;
    case Shape::Sine: {
        const int16_t *at = sineTable.v + (phase >> 22);
        return at[0] + (((at[1] - at[0]) * int32_t((phase >> 6) & 0xFFFF)) >> 16);
    }
    case Shape::Square: return phase < form.duty ? 32767 : -32767;
    case Shape::Triangle: {
        const uint32_t p = phase >> 15; // 0..131071
        return p < 65536 ? int32_t(p) - 32767 - (p == 65535) : 98303 - int32_t(p) + (p == 131071);
    }
    case Shape::Ramp: { const int32_t v = int32_t(phase >> 16) - 32768; return v < -32767 ? -32767 : v; }
    case Shape::Uart: return form.slots[(uint64_t(phase) * form.slotCount) >> 32] ? 32767 : -32767;
    case Shape::HalfSine: return phase >> 31 ? -32767 : 2 * shapeOf<Shape::Sine>(phase, form) - 32767;
    case Shape::PositiveSine: return 2 * shapeOf<Shape::Sine>(phase >> 1, form) - 32767;
    case Shape::Trapezoid:
        if (phase < form.riseEnd) return int32_t((uint64_t(phase) * form.up) >> 32) - 32767;
        if (phase < form.highEnd) return 32767;
        if (phase < form.fallEnd) return 32767 - int32_t((uint64_t(phase - form.highEnd) * form.down) >> 32);
        return -32767;
    }
    return 0;
}

inline int32_t shapeAt(Shape shape, uint32_t phase, const Form &form) {
    switch (shape) {
    case Shape::Dc: return shapeOf<Shape::Dc>(phase, form);
    case Shape::Sine: return shapeOf<Shape::Sine>(phase, form);
    case Shape::Square: return shapeOf<Shape::Square>(phase, form);
    case Shape::Triangle: return shapeOf<Shape::Triangle>(phase, form);
    case Shape::Ramp: return shapeOf<Shape::Ramp>(phase, form);
    case Shape::Uart: return shapeOf<Shape::Uart>(phase, form);
    case Shape::HalfSine: return shapeOf<Shape::HalfSine>(phase, form);
    case Shape::PositiveSine: return shapeOf<Shape::PositiveSine>(phase, form);
    case Shape::Trapezoid: return shapeOf<Shape::Trapezoid>(phase, form);
    }
    return 0;
}
// Repetitions a second at a bit rate, and back.
double patternHertz(Pattern p, double baud);
double patternBaud(Pattern p, double hertz);
double defaultBaud(Pattern p);
const char *uartText();

// The same index of the same capture always gives the same noise.
inline uint32_t noiseAt(uint32_t seed, uint32_t index) {
    uint32_t x = (index + 0x9E3779B9u) * 0x85EBCA6Bu ^ seed;
    x ^= x >> 15; x *= 0x2C1B3C6Du; x ^= x >> 12; x *= 0x297A2D39u;
    return x ^ (x >> 15);
}

} // namespace sim
