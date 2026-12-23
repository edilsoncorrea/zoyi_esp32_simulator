#pragma once
#include "profile.hpp"
#include "signal.hpp"
#include <cstdint>

namespace sim {

struct Channel {
    bool on = false;
    double scale = 1;      // volts per division, probe included
    int offset20 = 0;      // vertical position, 1/20 division
    bool ac = false;
    double probe = 1;
    double offset() const { return offset20 / 20.0 * scale; }
};

struct Trigger {
    unsigned source = 0;
    bool rising = true;
    double level = 0;      // volts
    enum Sweep { Auto, Normal, Single } sweep = Auto;
    double position = 50;  // percent of the record before the trigger
};

struct ScopeSettings {
    double timebase = 500e-6;
    uint32_t recordBudget = 65536;
    bool roll = true;
    Channel ch[2];
    Trigger trigger;
};

constexpr double kCodesPerDivision = 80.0 / 3.0;

// One acquisition, described rather than stored: any sample can be recomputed.
struct Capture {
    struct Input {
        bool on = false;
        Shape shape = Shape::Dc;
        Form form;
        uint64_t phase = 0, step = 0; // 2^64 = one period
        int64_t gain = 0, zero = 0, noise = 0; // codes x 256
        double voltsPerCode = 1, zeroCode = 0;
        double hertz = 0;
    } in[2];
    uint32_t sequence = 0, samples = 0, seed = 0;
    double interval = 1, origin = 0; // seconds; origin = time of sample 0 from the trigger
    bool triggered = false;

    // Visits samples [first, first + count) of one input in order.
    template <class F> void each(unsigned channel, uint32_t first, uint32_t count, F &&visit) const {
        switch (in[channel].shape) {
        case Shape::Dc: return run<Shape::Dc>(channel, first, count, visit);
        case Shape::Sine: return run<Shape::Sine>(channel, first, count, visit);
        case Shape::Square: return run<Shape::Square>(channel, first, count, visit);
        case Shape::Triangle: return run<Shape::Triangle>(channel, first, count, visit);
        case Shape::Ramp: return run<Shape::Ramp>(channel, first, count, visit);
        case Shape::Uart: return run<Shape::Uart>(channel, first, count, visit);
        case Shape::HalfSine: return run<Shape::HalfSine>(channel, first, count, visit);
        case Shape::PositiveSine: return run<Shape::PositiveSine>(channel, first, count, visit);
        case Shape::Trapezoid: return run<Shape::Trapezoid>(channel, first, count, visit);
        }
    }

private:
    template <Shape S, class F> void run(unsigned channel, uint32_t first, uint32_t count, F &visit) const {
        const Input &i = in[channel];
        const uint64_t step = i.step;
        const int64_t gain = i.gain, zero = i.zero, noise = i.noise;
        const Form form = i.form;
        const uint32_t noiseSeed = seed + channel * 7919u, end = first + count;
        uint64_t phase = i.phase + step * first;
        for (uint32_t n = first; n != end; ++n, phase += step) {
            int64_t v = zero + ((gain * shapeOf<S>(uint32_t(phase >> 32), form)) >> 15);
            if (noise) v += (noise * (int32_t(noiseAt(noiseSeed, n) >> 16) - 32768)) >> 15;
            v >>= 8;
            visit(uint8_t(v < 0 ? 0 : v > 255 ? 255 : v));
        }
    }
};

uint32_t samplesPerChannel(const ScopeSettings &s);
double sampleRate(const Profile &p, const ScopeSettings &s);

// Builds the capture that ends its trigger search at `seconds` of simulated time.
// `triggered` is false when the signal never crosses the level.
Capture acquire(const Profile &p, const ScopeSettings &s, const Signal (&signals)[2], double seconds,
                uint32_t sequence, bool rolling);

struct Measurements {
    double hertz, vpp, rms, period, mean, min, max, acRms, duty, amplitude, top, bottom;
    uint32_t edges;
    bool clipped;
};
Measurements measure(const Capture &c, unsigned channel, uint32_t first, uint32_t count);

} // namespace sim
