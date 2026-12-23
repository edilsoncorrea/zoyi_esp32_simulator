#include "signal.hpp"
#include <cmath>
#include <cstring>

namespace sim {
namespace {

constexpr char kText[] = "ZOYI SIM\r\n";

// 8N1, LSB first, idle high.
bool uartLevel(unsigned bit) {
    const unsigned character = bit / 10, position = bit % 10;
    if (character >= sizeof kText - 1 || position == 9) return true;
    if (position == 0) return false;
    return (kText[character] >> (position - 1)) & 1;
}

} // namespace

SineTable::SineTable() {
    for (unsigned i = 0; i <= 1024; ++i)
        v[i] = int16_t(std::lround(32767.0 * std::sin(6.283185307179586 * i / 1024)));
}
const SineTable sineTable;

UartTable::UartTable() {
    for (unsigned i = 0; i < kUartBits; ++i) high[i] = uartLevel(i);
}
const UartTable uartTable;

const char *uartText() { return kText; }
double uartHertz(double baud) { return baud / kUartBits; }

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
