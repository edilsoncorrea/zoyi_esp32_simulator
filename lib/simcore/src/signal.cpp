#include "signal.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace sim {
namespace {

constexpr char kText[] = "ZOYI SIM\r\n";

// One repetition of a pattern as line levels, one per slot; slotsPerBit > 1 for pulse widths.
struct Table {
    static constexpr unsigned kMost = 720;
    uint8_t level[kMost];
    unsigned count = 0, slotsPerBit = 1;
    void add(bool high, unsigned slots = 1) { while (slots-- && count < kMost) level[count++] = high; }
    // LSB first, idle high; parity even when asked.
    void character(uint8_t v, bool evenParity = false, unsigned stops = 1) {
        bool odd = false;
        add(false);
        for (unsigned i = 0; i < 8; ++i) { const bool bit = v >> i & 1; odd ^= bit; add(bit); }
        if (evenParity) add(odd);
        add(true, stops);
    }
};

// Sixteen channels of 11 bits, LSB first. Channel 1 to 4: 1000, 1500, 2000 and 1250 us.
void channels(uint8_t (&to)[22]) {
    static constexpr uint16_t value[4] = {192, 992, 1792, 592};
    std::memset(to, 0, sizeof to);
    for (unsigned bit = 0; bit < 176; ++bit) {
        const unsigned channel = bit / 11;
        if ((channel < 4 ? value[channel] : 992) >> (bit % 11) & 1) to[bit / 8] |= uint8_t(1u << (bit % 8));
    }
}

void crsf(Table &t) { // to the flight controller, type RC channels
    uint8_t frame[26] = {0xC8, 24, 0x16}, data[22];
    channels(data);
    std::memcpy(frame + 3, data, sizeof data);
    uint8_t crc = 0;
    for (unsigned i = 2; i < 25; ++i) {
        crc ^= frame[i];
        for (unsigned k = 0; k < 8; ++k) crc = uint8_t(crc & 0x80 ? crc << 1 ^ 0xD5 : crc << 1);
    }
    frame[25] = crc;
    for (uint8_t b : frame) t.character(b);
    t.add(true, 140);
}

void sbus(Table &t) { // 8E2, the line inverted
    uint8_t data[22];
    channels(data);
    t.character(0x0F, true, 2);
    for (uint8_t b : data) t.character(b, true, 2);
    t.character(0x00, true, 2);
    t.character(0x00, true, 2);
    t.add(true, 400);
    for (unsigned i = 0; i < t.count; ++i) t.level[i] ^= 1;
}

void dshot(Table &t) { // throttle 1046, no telemetry
    t.slotsPerBit = 8;
    const unsigned v = 1046u << 1, frame = v << 4 | ((v ^ v >> 4 ^ v >> 8) & 15);
    for (int i = 15; i >= 0; --i) {
        const unsigned high = frame >> i & 1 ? 6 : 3;
        t.add(true, high);
        t.add(false, 8 - high);
    }
    t.add(false, 128);
}

void mavlink(Table &t) { // version 1 HEARTBEAT: quadrotor, ArduPilot, disarmed
    static constexpr uint8_t kExtra = 50; // HEARTBEAT's
    const uint8_t frame[] = {0xFE, 9, 1, 1, 1, 0, 0, 0, 0, 0, 2, 3, 81, 3, 3};
    uint16_t crc = 0xFFFF;
    const auto add = [&](uint8_t b) { // CRC-16/MCRF4XX
        b ^= uint8_t(crc);
        b ^= uint8_t(b << 4);
        crc = uint16_t(crc >> 8 ^ b << 8 ^ b << 3 ^ b >> 4);
    };
    for (unsigned i = 1; i < sizeof frame; ++i) add(frame[i]);
    add(kExtra);
    for (uint8_t b : frame) t.character(b);
    t.character(uint8_t(crc));
    t.character(uint8_t(crc >> 8));
    t.add(true, 150);
}

struct Tables {
    Table of[unsigned(Pattern::Count)];
    Tables() {
        for (unsigned i = 0; i < sizeof kText - 1; ++i) of[0].character(uint8_t(kText[i]));
        of[0].add(true, 60);
        crsf(of[1]);
        sbus(of[2]);
        dshot(of[3]);
        mavlink(of[4]);
    }
};
const Tables tables;
const Table &tableOf(Pattern p) { return tables.of[unsigned(p)]; }

} // namespace

SineTable::SineTable() {
    for (unsigned i = 0; i <= 1024; ++i)
        v[i] = int16_t(std::lround(32767.0 * std::sin(6.283185307179586 * i / 1024)));
}
const SineTable sineTable;

const char *uartText() { return kText; }
double patternHertz(Pattern p, double baud) { return baud * tableOf(p).slotsPerBit / tableOf(p).count; }
double patternBaud(Pattern p, double hertz) { return hertz * tableOf(p).count / tableOf(p).slotsPerBit; }
double defaultBaud(Pattern p) {
    static constexpr double baud[] = {9600, 420000, 100000, 300000, 57600};
    return baud[unsigned(p)];
}

static uint32_t phaseAt(double percent) {
    return uint32_t(std::min(4294967295.0, std::max(0.0, percent) / 100.0 * 4294967296.0));
}

Form::Form(const Signal &s)
    : duty(phaseAt(s.duty)), riseEnd(phaseAt(s.rise)), highEnd(phaseAt(s.rise + s.high)),
      fallEnd(phaseAt(s.rise + s.high + s.fall)) {
    const auto slope = [](uint32_t length) { // a side shorter than 0.002 % is a step
        return length > 65536 ? uint32_t(65534.0 * 4294967296.0 / length) : 0xFFFFFFFFu;
    };
    slots = tableOf(s.pattern).level;
    slotCount = tableOf(s.pattern).count;
    up = slope(riseEnd);
    down = slope(fallEnd - highEnd);
}

double shapeMean(const Signal &s) {
    if (s.shape == Shape::HalfSine) return 2 / 3.141592653589793 - 1;
    if (s.shape == Shape::PositiveSine) return 4 / 3.141592653589793 - 1;
    if (s.shape == Shape::Trapezoid) return (2 * s.high + s.rise + s.fall) / 100 - 1;
    if (s.shape == Shape::Square) return s.duty / 50.0 - 1.0;
    if (s.shape == Shape::Uart) {
        const Table &t = tableOf(s.pattern);
        unsigned high = 0;
        for (unsigned i = 0; i < t.count; ++i) high += t.level[i];
        return 2.0 * high / t.count - 1.0;
    }
    return 0;
}

} // namespace sim
