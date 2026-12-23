#pragma once
#include <cstdint>

namespace sim {

// Everything that differs between the simulated instruments. The rest of the
// code asks the profile and never tests for a model.
struct Profile {
    const char *model;        // SYST:CAP? MODEL
    unsigned channels;        // scope inputs
    const char *generator;    // SYST:CAP? GEN: PIN (square, fixed level) or DAC
    unsigned dmmCounts;
    uint32_t maxRecord;       // points, shared by the enabled channels
    double maxRate;           // samples per second (approximate, see README)
    double generatorMaxHz;
    double pinVolts;          // high level of a PIN generator
    bool bothInputsAtStart;
};

constexpr Profile kZt702s{"ZT702S", 1, "PIN", 9999, 524288, 50e6, 5e6, 3.0, false};
constexpr Profile kZt703s{"ZT703S", 2, "DAC", 25000, 524288, 250e6, 10e6, 0.0, true};

} // namespace sim
