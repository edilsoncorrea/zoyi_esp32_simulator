#include "scope.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace sim {
namespace {

constexpr double kTurn64 = 18446744073709551616.0;

uint64_t turns(double periods) {
    const double f = periods - std::floor(periods);
    const double v = f * kTurn64;
    return v >= kTurn64 ? 0 : uint64_t(v);
}

uint32_t dutyPhase(double percent) { return uint32_t(std::min(4294967295.0, percent / 100.0 * 4294967296.0)); }

// Phase at which the shape crosses `level` (-1..1) in the wanted direction.
bool crossing(const Signal &s, double level, bool rising, uint32_t &found) {
    if (s.shape == Shape::Dc || s.hertz <= 0) return false;
    const double scaled = level * 32767.0;
    if (scaled < -32767.0 || scaled > 32767.0) return false;
    const int32_t limit = int32_t(std::lround(scaled));
    const uint32_t duty = dutyPhase(s.duty);
    const auto above = [&](uint32_t phase) {
        const int32_t v = shapeAt(s.shape, phase, duty);
        return rising ? v >= limit : v > limit;
    };
    constexpr unsigned kSteps = 4096;
    constexpr uint32_t kStep = 1u << 20;
    bool before = above(0u - kStep);
    for (unsigned i = 0; i < kSteps; ++i) {
        const bool now = above(i * kStep);
        if (before != rising && now == rising) {
            uint32_t low = (i - 1) * kStep, width = kStep; // wraps at zero on purpose
            while (width > 1) {
                width /= 2;
                if (above(low + width) != rising) low += width;
            }
            found = low + 1;
            return true;
        }
        before = now;
    }
    return false;
}

} // namespace

uint32_t samplesPerChannel(const ScopeSettings &s) {
    return s.ch[0].on && s.ch[1].on ? s.recordBudget / 2 : s.recordBudget;
}

double sampleRate(const Profile &p, const ScopeSettings &s) {
    return std::min(p.maxRate, samplesPerChannel(s) / (10.0 * s.timebase));
}

Capture acquire(const Profile &p, const ScopeSettings &s, const Signal (&signals)[2], double seconds,
                uint32_t sequence, bool rolling) {
    Capture c;
    c.sequence = sequence;
    c.seed = noiseAt(0x5A1D, sequence);
    c.samples = samplesPerChannel(s);
    c.interval = 1.0 / sampleRate(p, s);
    const uint32_t before = uint32_t(s.trigger.position / 100.0 * c.samples);
    c.origin = -c.interval * before;

    double triggerTime = seconds;
    const unsigned src = s.trigger.source;
    const Signal &from = signals[src];
    const auto shifted = [&](unsigned i) { // DC level after coupling, volts
        return s.ch[i].ac ? -shapeMean(signals[i]) * signals[i].amplitude : signals[i].offset;
    };
    uint32_t phase = 0;
    if (!rolling && s.ch[src].on && from.amplitude > 0
        && crossing(from, (s.trigger.level - shifted(src)) / from.amplitude, s.trigger.rising, phase)) {
        c.triggered = true;
        triggerTime = (std::floor(seconds * from.hertz) + phase / 4294967296.0) / from.hertz;
    }
    if (rolling) c.origin = -c.interval * (c.samples - 1);

    for (unsigned i = 0; i < p.channels; ++i) {
        const Channel &ch = s.ch[i];
        const Signal &sig = signals[i];
        Capture::Input &in = c.in[i];
        in.on = ch.on;
        in.voltsPerCode = ch.scale / kCodesPerDivision;
        in.zeroCode = std::round(ch.offset20 / 20.0 * kCodesPerDivision);
        in.shape = sig.shape;
        in.duty = dutyPhase(sig.duty);
        in.hertz = sig.shape == Shape::Dc ? 0 : sig.hertz;
        in.step = turns(sig.hertz * c.interval);
        // The trigger input starts from the exact crossing, so it never jitters.
        const double lead = c.origin * sig.hertz;
        in.phase = c.triggered && i == src ? (uint64_t(phase) << 32) + turns(lead)
                                           : turns(triggerTime * sig.hertz) + turns(lead);
        in.gain = std::llround(sig.amplitude / in.voltsPerCode * 256.0);
        in.noise = std::llround(sig.noise / in.voltsPerCode * 256.0);
        in.zero = std::llround((128.5 + in.zeroCode + shifted(i) / in.voltsPerCode) * 256.0);
    }
    return c;
}

Measurements measure(const Capture &c, unsigned channel, uint32_t first, uint32_t count) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Measurements m{nan, nan, nan, nan, nan, nan, nan, nan, nan, nan, nan, nan, 0, false};
    if (!count) return m;
    uint32_t histogram[256] = {};
    c.each(channel, first, count, [&](uint8_t v) { ++histogram[v]; });
    int low = 0, high = 255;
    while (!histogram[low]) ++low;
    while (!histogram[high]) --high;
    m.clipped = low == 0 || high == 255;

    const Capture::Input &in = c.in[channel];
    const auto volts = [&](double code) { return (code - 128 - in.zeroCode) * in.voltsPerCode; };
    double sum = 0, squares = 0;
    for (int v = low; v <= high; ++v) {
        const double x = volts(v);
        sum += x * histogram[v];
        squares += x * x * histogram[v];
    }
    m.mean = sum / count;
    m.rms = std::sqrt(squares / count);
    m.acRms = std::sqrt(std::max(0.0, squares / count - m.mean * m.mean));
    m.min = volts(low);
    m.max = volts(high);
    m.vpp = m.max - m.min;

    // Flat top and bottom when a level holds a clear share of the samples; else the extremes.
    const int middle = (low + high) / 2;
    int top = high, bottom = low;
    for (int v = middle + 1; v <= high; ++v) if (histogram[v] > histogram[top]) top = v;
    for (int v = middle; v >= low; --v) if (histogram[v] > histogram[bottom]) bottom = v;
    if (histogram[top] < count / 10) top = high;
    if (histogram[bottom] < count / 10) bottom = low;
    m.top = volts(top);
    m.bottom = volts(bottom);
    m.amplitude = m.top - m.bottom;

    if (high - low < 8) return m; // noise only
    const int up = middle + (high - low) / 8, down = middle - (high - low) / 8;
    int state = -1;
    uint32_t n = 0, firstEdge = 0, lastEdge = 0, highSamples = 0, highAtLast = 0;
    c.each(channel, first, count, [&](uint8_t v) {
        if (state != 1 && v > up) {
            if (state == 0) {
                if (!m.edges++) { firstEdge = n; highSamples = 0; }
                lastEdge = n;
                highAtLast = highSamples;
            }
            state = 1;
        } else if (state != 0 && v < down) state = 0;
        if (state == 1) ++highSamples;
        ++n;
    });
    if (m.edges >= 2) {
        m.period = double(lastEdge - firstEdge) / (m.edges - 1) * c.interval;
        m.hertz = 1.0 / m.period;
        m.duty = 100.0 * highAtLast / (lastEdge - firstEdge);
    }
    return m;
}

} // namespace sim
