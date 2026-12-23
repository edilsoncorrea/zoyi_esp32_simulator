#include "signal.hpp"
#include <cmath>
#include <cstring>

namespace sim {
namespace {

constexpr unsigned kTable = 1024;

struct SineTable {
    int16_t v[kTable + 1];
    SineTable() {
        for (unsigned i = 0; i <= kTable; ++i)
            v[i] = int16_t(std::lround(32767.0 * std::sin(6.283185307179586 * i / kTable)));
    }
};

int32_t sine(uint32_t phase) {
    static const SineTable table;
    const uint32_t i = phase >> 22, frac = (phase >> 6) & 0xFFFF;
    const int32_t a = table.v[i], b = table.v[i + 1];
    return a + int32_t((int64_t(b - a) * int32_t(frac)) >> 16);
}

constexpr char kText[] = "ZOYI SIM\r\n";

// 8N1, LSB first, idle high.
bool uartLevel(unsigned bit) {
    const unsigned character = bit / 10, position = bit % 10;
    if (character >= sizeof kText - 1 || position == 9) return true;
    if (position == 0) return false;
    return (kText[character] >> (position - 1)) & 1;
}

} // namespace

const char *uartText() { return kText; }
double uartHertz(double baud) { return baud / kUartBits; }

int32_t shapeAt(Shape shape, uint32_t phase, uint32_t dutyPhase) {
    switch (shape) {
    case Shape::Dc: return 0;
    case Shape::Sine: return sine(phase);
    case Shape::Square: return phase < dutyPhase ? 32767 : -32767;
    case Shape::Triangle: {
        const uint32_t p = phase >> 15; // 0..131071
        return p < 65536 ? int32_t(p) - 32767 - (p == 65535) : 98303 - int32_t(p) + (p == 131071);
    }
    case Shape::Ramp: { const int32_t v = int32_t(phase >> 16) - 32768; return v < -32767 ? -32767 : v; }
    case Shape::Uart: return uartLevel(unsigned((uint64_t(phase) * kUartBits) >> 32)) ? 32767 : -32767;
    }
    return 0;
}

double shapeMean(const Signal &s) {
    if (s.shape == Shape::Square) return s.duty / 50.0 - 1.0;
    if (s.shape == Shape::Uart) {
        unsigned high = 0;
        for (unsigned i = 0; i < kUartBits; ++i) high += uartLevel(i);
        return 2.0 * high / kUartBits - 1.0;
    }
    return 0;
}

} // namespace sim
