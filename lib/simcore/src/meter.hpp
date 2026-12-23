#pragma once
#include "profile.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace sim {

// The multimeter: a slowly drifting reading for each function.
class Meter {
public:
    static constexpr int kFunctions = 13;
    explicit Meter(const Profile &p) : profile_(p) { reset(); }
    void reset();
    void update(uint64_t ms);

    void select(int function);
    int function() const { return function_; }
    std::vector<double> ranges() const;
    bool setRange(unsigned oneBased);
    void setAuto() { automatic_ = true; restart(); }
    bool automatic() const { return automatic_; }
    void setHold(bool on) { hold_ = on; }
    void setRelative(bool on);
    bool hold() const { return hold_; }
    bool relative() const { return relative_; }
    bool showsFrequency = false, fahrenheit = false;
    void force(double value) { forced_[function_] = value; restart(); }
    void overload(bool on) { overload_ = on; restart(); }
    void resetStatistics() { count_ = 0; }

    double reading() const; // NAN on overload
    bool overloaded() const { return over_; }
    std::string result(uint64_t ms) const; // SYST:DMM:RES?
    std::string statistics() const;        // SYST:DMM:STAT?

private:
    void restart();
    void sample();
    const Profile &profile_;
    int function_ = 0;
    unsigned range_ = 1;
    bool automatic_ = true, hold_ = false, relative_ = false, overload_ = false, over_ = false;
    double forced_[kFunctions];
    double value_ = 0, reference_ = 0, min_ = 0, max_ = 0, sum_ = 0;
    uint32_t count_ = 0, sequence_ = 0;
    uint64_t next_ = 0;
};

extern const char *const kMeterConfigure[Meter::kFunctions]; // CONFigure:... headers
extern const char *const kMeterNames[Meter::kFunctions];     // FUNC? answers

} // namespace sim
