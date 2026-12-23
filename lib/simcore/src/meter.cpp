#include "meter.hpp"
#include "scpi_text.hpp"
#include "signal.hpp"
#include <cmath>
#include <limits>

namespace sim {

const char *const kMeterConfigure[Meter::kFunctions] = {
    "CONFigure:VOLTage:DC", "CONFigure:VOLTage:AC", "CONFigure:RESistance", "CONFigure:CONTinuity",
    "CONFigure:DIODe", "CONFigure:CAPacitance", "CONFigure:CURRent:DC", "CONFigure:CURRent:AC",
    "CONFigure:MVOLtage:DC", "CONFigure:MVOLtage:AC", "CONFigure:MCURrent:DC", "CONFigure:MCURrent:AC",
    "CONFigure:TEMPerature"};
const char *const kMeterNames[Meter::kFunctions] = {"VOLT", "VOLT AC", "RES", "CONT", "DIOD", "CAP", "CURR",
    "CURR AC", "MVOLT", "MVOLT AC", "MCURR", "MCURR AC", "TEMP"};

namespace {
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
// Default reading, exponent of the first range, number of ranges, highest reading.
struct Function { double value; int exponent; unsigned ranges; double limit; bool ac; };
constexpr Function kTable[Meter::kFunctions] = {
    {5.012, 0, 4, 1000, false},      {127.3, 0, 4, 750, true},      {4703, 2, 6, 60e6, false},
    {12.4, 3, 1, 1000, false},       {0.612, 0, 1, 3, false},       {101.2e-9, -8, 6, 0.01, false},
    {0.512, 1, 1, 10, false},        {0.203, 1, 1, 10, true},       {0.0254, -1, 1, 0.999, false},
    {0.0121, -1, 1, 0.999, true},    {0.01283, -2, 2, 0.5, false},  {0.0051, -2, 2, 0.5, true},
    {24.6, 0, 0, 1000, false}};
constexpr uint32_t kPeriodMs = 330;
} // namespace

void Meter::reset() {
    for (double &v : forced_) v = kNan;
    function_ = 0;
    automatic_ = true;
    hold_ = relative_ = overload_ = showsFrequency = fahrenheit = false;
    restart();
}

void Meter::restart() {
    count_ = 0;
    if (!ranges().empty() && range_ > ranges().size()) range_ = 1;
    sample();
}

void Meter::select(int function) {
    function_ = function;
    range_ = 1;
    automatic_ = true;
    relative_ = hold_ = showsFrequency = false;
    restart();
}

std::vector<double> Meter::ranges() const {
    const Function &f = kTable[function_];
    std::vector<double> out;
    for (unsigned i = 0; i < f.ranges; ++i)
        out.push_back(std::min(f.limit, profile_.dmmCounts / 1e4 * std::pow(10.0, f.exponent + int(i))));
    return out;
}

bool Meter::setRange(unsigned oneBased) {
    if (!oneBased || oneBased > ranges().size()) return false;
    range_ = oneBased;
    automatic_ = false;
    restart();
    return true;
}

void Meter::setRelative(bool on) {
    if (on && !relative_) reference_ = value_;
    relative_ = on;
    count_ = 0;
}

void Meter::sample() {
    ++sequence_;
    const Function &f = kTable[function_];
    const double base = std::isnan(forced_[function_]) ? f.value : forced_[function_];
    const double wobble = std::sin(sequence_ * 0.05) * 1.5 + (noiseAt(77, sequence_) / 4294967295.0 - 0.5) * 2;
    const auto list = ranges();
    double resolution = 0.1, full = f.limit;
    if (!list.empty()) {
        if (automatic_) {
            range_ = 1;
            while (range_ < list.size() && std::fabs(base) > list[range_ - 1]) ++range_;
        }
        full = list[range_ - 1];
        resolution = full / profile_.dmmCounts;
    }
    value_ = std::round(base / resolution + wobble) * resolution;
    over_ = overload_ || std::fabs(value_) > full * 1.001;
    if (over_) return;
    const double shown = reading();
    if (!count_) min_ = max_ = shown, sum_ = 0;
    min_ = std::min(min_, shown);
    max_ = std::max(max_, shown);
    sum_ += shown;
    ++count_;
}

void Meter::update(uint64_t ms) {
    if (ms < next_) return;
    if (ms - next_ > 100 * kPeriodMs) next_ = ms; // nobody was looking
    for (; next_ <= ms; next_ += kPeriodMs)
        if (!hold_) sample();
}

double Meter::reading() const { return over_ ? kNan : relative_ ? value_ - reference_ : value_; }

std::string Meter::result(uint64_t ms) const {
    const bool frequency = showsFrequency && kTable[function_].ac;
    std::string s = std::to_string(function_) + ',' + formatNumber(reading()) + ',' + (over_ ? "6" : "0") + ',';
    s += frequency ? formatNumber(60 + std::sin(sequence_ * 0.03) * 0.02) + ",5" : "NAN,0";
    s += ',' + std::to_string(ranges().empty() ? 0 : range_) + (automatic_ ? ",1" : ",0");
    s += std::string(hold_ ? ",1" : ",0") + (relative_ ? ",1," : ",0,");
    return s + std::to_string(sequence_) + ',' + std::to_string(uint32_t(ms));
}

std::string Meter::statistics() const {
    const auto v = [&](double x) { return formatNumber(count_ ? x : kNan); };
    return std::to_string(count_) + ',' + v(min_) + ',' + v(max_) + ',' + v(count_ ? sum_ / count_ : 0) + ','
           + std::to_string(function_) + ',' + std::to_string(sequence_);
}

} // namespace sim
