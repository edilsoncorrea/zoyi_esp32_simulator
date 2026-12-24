#include "simulator.hpp"
#include "scpi_text.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace sim {
namespace {

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kScales[] = {0.02, 0.04, 0.05, 0.1, 0.2, 0.5, 1, 2, 2.5, 5, 10};
constexpr double kProbes[] = {1, 10, 100, 1000};

template <size_t N> double nearest(const double (&list)[N], double v) {
    double best = list[0];
    for (double x : list) if (std::fabs(std::log(x / v)) < std::fabs(std::log(best / v))) best = x;
    return best;
}

double nearestTimebase(double v) {
    double best = 10e-9;
    for (int e = -8; e <= 1; ++e)
        for (double m : {1.0, 2.0, 5.0}) {
            const double x = m * std::pow(10.0, e);
            if (x < 20.1 && std::fabs(std::log(x / v)) < std::fabs(std::log(best / v))) best = x;
        }
    return best;
}

const char *errorText(int code) {
    switch (code) {
    case 0: return "No error";
    case -108: return "Parameter not allowed";
    case -109: return "Missing parameter";
    case -113: return "Undefined header";
    case -221: return "Settings conflict";
    case -222: return "Data out of range";
    case -224: return "Illegal parameter value";
    case -230: return "Data corrupt or stale";
    case -241: return "Hardware missing";
    default: return "Error";
    }
}

} // namespace

Simulator::Simulator(const Profile &p, Clock &clock, const char *version)
    : profile_(p), clock_(clock), version_(version), meter_(p) { reset(); }

void Simulator::reset() {
    settings_ = ScopeSettings{};
    for (unsigned i = 0; i < profile_.channels; ++i) settings_.ch[i].on = i == 0 || profile_.bothInputsAtStart;
    settings_.trigger.level = 1.5;
    signals_[0] = signals_[1] = Signal{};
    signals_[1].amplitude = 2;
    linked_[0] = true;
    linked_[1] = false;
    triggerMode_ = "EDGE";
    triggerReject_ = "0";
    held_ = armed_ = leased_ = false;
    mode_ = "SCOP";
    shape_ = external_ ? "SIN" : "SQU";
    volts_ = 2;
    voltsOffset_ = 0;
    symmetry_ = 50;
    rise_ = high_ = fall_ = 25;
    scopeProfile_ = true;
    parallel_ = remote_ = restore_ = false;
    output_ = external_;
    frequency_ = 1000;
    duty_ = 50;
    levelProfile_ = "DED";
    drive_ = "FACT";
    levelLow_ = 0;
    levelHigh_ = 4095;
    fault_ = {};
    meter_.reset();
    errors_.clear();
    refreshSignals();
    restart();
}

void Simulator::openSession() {
    alive_ = true;
    pending_ = 0;
    errors_.clear();
    leased_ = false;
    waveChannel_ = preambles_ = 0;
    waveStart_ = 1;
    waveStop_ = wavePoints_ = 0;
    pointMode_ = PointMode::Stride;
}

// ---- Replies ---------------------------------------------------------------

std::string Simulator::formatted(double v) { return formatNumber(v); }

bool Simulator::send(const void *data, size_t size) {
    const uint8_t *p = static_cast<const uint8_t *>(data);
    while (size && alive_) {
        const size_t part = std::min(size, sizeof out_ - pending_);
        std::memcpy(out_ + pending_, p, part);
        pending_ += part;
        p += part;
        size -= part;
        if (pending_ == sizeof out_) flush();
    }
    return alive_;
}

bool Simulator::flush() {
    if (pending_ && alive_ && !sink_->write(out_, pending_)) alive_ = false;
    pending_ = 0;
    return alive_;
}

void Simulator::reply(const std::string &text) {
    if (collect_) { *collect_ += text; return; }
    const std::string line = text + '\n';
    send(line.data(), line.size());
}

void Simulator::error(int code, bool query) {
    if (collect_) { *collect_ += "NAN"; return; }
    if (errors_.size() < 16) errors_.push_back(code);
    if (query) reply("NAN");
}

bool Simulator::numeric(const Command &c, double &v, double low, double high) {
    if (!*c.argument) { error(-109, false); return false; }
    if (!parseNumber(c.argument, v)) { error(-224, false); return false; }
    if (v < low || v > high) { error(-222, false); return false; }
    return true;
}

bool Simulator::boolean(const Command &c, bool &v) {
    if (parseBool(c.argument, v)) return true;
    error(*c.argument ? -224 : -109, false);
    return false;
}

// ---- Entry -----------------------------------------------------------------

bool Simulator::execute(const char *line, Sink &sink) {
    sink_ = &sink;
    handle(line, sink);
    return flush();
}

void Simulator::handle(const char *line, Sink &sink) {
    std::string text(line);
    while (!text.empty() && std::isspace((unsigned char)text.back())) text.pop_back();
    size_t start = 0;
    while (start < text.size() && std::isspace((unsigned char)text[start])) ++start;
    text.erase(0, start);
    if (text.empty()) return;

    size_t end = 0;
    while (end < text.size() && !std::isspace((unsigned char)text[end])) ++end;
    std::string header = text.substr(0, end);
    while (end < text.size() && std::isspace((unsigned char)text[end])) ++end;
    const std::string argument = text.substr(end);
    const bool query = !header.empty() && header.back() == '?';
    if (query) header.pop_back();
    const Command c{header.c_str(), argument.c_str(), query};

    if (simulation(c)) return; // never affected by the faults it sets
    if (fault_.drop && !fault_.commands--) {
        fault_.drop = false;
        sink.drop();
        alive_ = false;
        return;
    }
    if (fault_.delayMs && query && !clock_.wait(fault_.delayMs)) { alive_ = false; return; }
    if (fault_.silent && query) { --fault_.silent; return; }
    update();
    dispatch(c);
}

void Simulator::dispatch(const Command &c) {
    if (common(c) || system(c) || generator(c) || meter(c)) return;
    if ((scopeProfile_ || parallel_)
        && (grouped(c) || scope(c) || channel(c) || trigger(c) || waveform(c) || measurements(c))) return;
    error(-113, c.query);
}

bool Simulator::common(const Command &c) {
    if (headerIs(c.header, "*IDN")) {
        reply(std::string("OpenOSC,") + (scopeProfile_ ? "DS1052" : "XDM1041") + ",SIMULATOR," + version_);
    } else if (headerIs(c.header, "*CLS")) errors_.clear();
    else if (headerIs(c.header, "*RST")) reset();
    else if (headerIs(c.header, "*ESE")) {
        double v;
        if (c.query) reply(std::to_string(eventMask_));
        else if (numeric(c, v, 0, 255)) eventMask_ = unsigned(v + 0.5);
    }
    else if (headerIs(c.header, "*OPC") || headerIs(c.header, "*WAI")) {
        const uint64_t now = clock_.ms();
        if (busyUntil_ > now && !clock_.wait(uint32_t(busyUntil_ - now))) { alive_ = false; return true; }
        if (c.query) reply("1");
    } else return false;
    return true;
}

bool Simulator::system(const Command &c) {
    const auto is = [&](const char *p) { return headerIs(c.header, p); };
    if (is("SYSTem:ERRor")) {
        const int code = errors_.empty() ? 0 : errors_.front();
        if (!errors_.empty()) errors_.pop_front();
        reply(std::to_string(code) + ",\"" + errorText(code) + '"');
    } else if (is("SYSTem:CAPabilities")) {
        // Only what is really simulated is listed, so a client never offers the rest.
        reply(std::string("MODEL=") + profile_.model + ",FW=" + version_ + ",CHAN=" + std::to_string(profile_.channels)
              + ",REC=" + std::to_string(profile_.maxRecord) + ",GEN=" + generatorKind() + ",DMM="
              + std::to_string(profile_.dmmCounts) + ",INTL=NONE,PAR=1,DATA=WAVE;ENV;VIEW;MEAS;PROF,CAL=");
    } else if (is("SYSTem:PROFile")) reply(scopeProfile_ ? "DS1052" : "XDM1041");
    else if (is("SYSTem:MODE")) {
        if (c.query) { reply(mode_); return true; }
        if (headerIs(c.argument, "SCOPe")) mode_ = "SCOP";
        else if (headerIs(c.argument, "DMM")) mode_ = "DMM";
        else if (headerIs(c.argument, "GENerator")) mode_ = "GEN";
        else { error(-224, false); return true; }
        if (!parallel_ && mode_ != "GEN") scopeProfile_ = mode_ == "SCOP";
    } else if (is("SYSTem:PARallel")) {
        if (c.query) { reply(parallel_ ? "1" : "0"); return true; }
        if (boolean(c, parallel_) && !parallel_ && mode_ != "GEN") scopeProfile_ = mode_ == "SCOP";
    } else if (is("SYSTem:REMote")) {
        if (c.query) reply(remote_ ? "1" : "0"); else boolean(c, remote_);
    } else if (is("SYSTem:VERSion")) reply("1999.0");
    else if (is("SYSTem:PERFormance"))
        reply(std::to_string(uint32_t(clock_.ms())) + ",200000000," + std::to_string(sequence_) + ",0,0,0,0");
    else if (is("SYSTem:CALibration:STATe")) reply("NONE,IDLE,NONE,0,0");
    else return false;
    return true;
}

// ---- Commands that only the simulator has ----------------------------------

bool Simulator::simulation(const Command &c) {
    if (strncasecmp(c.header, "SIM:", 4)) return false;
    unsigned n = 0;
    double v = 0;
    const auto is = [&](const char *p) { return headerIs(c.header, p, &n); };
    if (is("SIM:INFO")) reply(std::string("ZOYI ESP32 simulator,") + profile_.model + ',' + version_);
    else if (is("SIM:GENerator")) {
        if (c.query) reply(external_ ? "EXT" : "INT");
        else if (headerIs(c.argument, "EXTernal")) external(true);
        else if (headerIs(c.argument, "INTernal")) external(false);
        else error(-224, false);
    } else if (is("SIM:FAULt:DELay")) { if (numeric(c, v, 0, 60000)) fault_.delayMs = uint32_t(v); }
    else if (is("SIM:FAULt:SILent")) { if (numeric(c, v, 0, 1000)) fault_.silent = uint32_t(v); }
    else if (is("SIM:FAULt:TRUNcate")) { if (numeric(c, v, 0, 1000)) fault_.truncate = uint32_t(v); }
    else if (is("SIM:FAULt:DROP")) {
        if (numeric(c, v, 0, 100000)) { fault_.drop = true; fault_.commands = uint32_t(v); }
    } else if (is("SIM:FAULt:CLEar")) fault_ = {};
    else if (is("SIM:DMM:VALue")) { if (numeric(c, v, -1e9, 1e9)) meter_.force(v); }
    else if (is("SIM:DMM:OVERload")) { bool on; if (boolean(c, on)) meter_.overload(on); }
    else if (is("SIM:CHANnel#:SHAPe") || is("SIM:CHANnel#:FREQuency") || is("SIM:CHANnel#:AMPLitude")
             || is("SIM:CHANnel#:OFFSet") || is("SIM:CHANnel#:DUTY") || is("SIM:CHANnel#:NOISe")
             || is("SIM:CHANnel#:BAUD")) {
        if (n < 1 || n > profile_.channels) { error(-224, c.query); return true; }
        Signal &s = signals_[n - 1];
        bool &linked = linked_[n - 1];
        static const struct { const char *name; Shape shape; Pattern pattern; } shapes[] = {
            {"DC", Shape::Dc}, {"SINe", Shape::Sine}, {"SQUare", Shape::Square}, {"TRIangle", Shape::Triangle},
            {"RAMP", Shape::Ramp}, {"UART", Shape::Uart}, {"CRSF", Shape::Uart, Pattern::Crsf},
            {"SBUS", Shape::Uart, Pattern::Sbus}, {"DSHot", Shape::Uart, Pattern::Dshot}, {"MAVLink", Shape::Uart, Pattern::Mavlink}, {"HALF", Shape::HalfSine}, {"POSitive", Shape::PositiveSine},
            {"TRAPezoid", Shape::Trapezoid}};
        if (is("SIM:CHANnel#:SHAPe")) {
            if (c.query) {
                for (const auto &x : shapes) if (x.shape == s.shape && (s.shape != Shape::Uart || x.pattern == s.pattern)) reply(linked ? "GEN" : x.name);
                return true;
            }
            if (headerIs(c.argument, "GENerator")) linked = true;
            else {
                const auto *x = std::find_if(std::begin(shapes), std::end(shapes),
                                             [&](decltype(shapes[0]) &y) { return headerIs(c.argument, y.name); });
                if (x == std::end(shapes)) { error(-224, false); return true; }
                linked = false;
                s.shape = x->shape;
                s.pattern = x->pattern;
                if (s.shape == Shape::Uart) s.hertz = patternHertz(s.pattern, defaultBaud(s.pattern));
            }
        } else {
            double low = -400, high = 400, *field = &s.offset;
            if (is("SIM:CHANnel#:FREQuency")) { field = &s.hertz; low = 1e-3; high = 100e6; }
            else if (is("SIM:CHANnel#:AMPLitude")) { field = &s.amplitude; low = 0; }
            else if (is("SIM:CHANnel#:DUTY")) { field = &s.duty; low = 1; high = 99; }
            else if (is("SIM:CHANnel#:NOISe")) { field = &s.noise; low = 0; }
            else if (is("SIM:CHANnel#:BAUD")) { field = nullptr; low = 50; high = 10e6; }
            if (c.query) { number(field ? *field : patternBaud(s.pattern, s.hertz)); return true; }
            if (!numeric(c, v, low, high)) return true;
            if (field) *field = v; else s.hertz = patternHertz(s.pattern, v);
        }
        refreshSignals();
        restart();
    } else error(-113, c.query);
    return true;
}

// ---- Acquisition -----------------------------------------------------------

void Simulator::refreshSignals() {
    for (unsigned i = 0; i < 2; ++i) {
        if (!linked_[i]) continue;
        Signal &s = signals_[i];
        const double noise = s.noise;
        s = Signal{};
        s.noise = noise;
        if (external_) {
            s.shape = !output_ ? Shape::Dc : shape_ == "SQU" ? Shape::Square
                      : shape_ == "SIN" ? Shape::Sine : Shape::Trapezoid;
            s.hertz = frequency_;
            s.duty = duty_;
            s.amplitude = output_ ? volts_ : 0;
            s.offset = output_ ? voltsOffset_ : 0;
            const bool ramp = shape_ == "RAMP";
            s.rise = ramp ? symmetry_ : rise_;
            s.high = ramp ? 0 : high_;
            s.fall = ramp ? 100 - symmetry_ : fall_;
            continue;
        }
        // With the output off the meter's own 1 kHz probe reference is on the terminal.
        const std::string shape = output_ ? shape_ : "SQU";
        const double low = output_ && !profile_.pinVolts ? levelLow_ / 4095 * 3.3 : 0;
        const double high = output_ && !profile_.pinVolts ? levelHigh_ / 4095 * 3.3
                            : profile_.pinVolts ? profile_.pinVolts : 3.3;
        s.shape = shape == "SQU" ? Shape::Square : shape == "TRI" ? Shape::Triangle
                  : shape == "RAMP" ? Shape::Ramp : shape == "HALF" ? Shape::HalfSine
                  : shape == "POS" ? Shape::PositiveSine : Shape::Sine;
        s.hertz = output_ ? frequency_ : 1000;
        s.duty = output_ ? duty_ : 50;
        s.amplitude = std::fabs(high - low) / 2;
        s.offset = (high + low) / 2;
    }
}

uint32_t Simulator::periodMs() const { return uint32_t(std::max(40.0, std::ceil(recordMs()))); }
bool Simulator::rolling() const {
    return !held_ && settings_.roll && settings_.timebase > 0.19 && settings_.trigger.sweep == Trigger::Auto;
}
void Simulator::restart() { readyAt_ = clock_.ms() + periodMs(); leased_ = false; }

Capture Simulator::take(double seconds, bool roll) {
    return acquire(profile_, settings_, signals_, seconds, sequence_, roll);
}

// Background progress: the sequence counts on and an armed Single ends by itself.
void Simulator::update() {
    const uint64_t now = clock_.ms();
    meter_.update(now);
    if (held_ || now < readyAt_) return;
    const uint32_t passed = uint32_t((now - readyAt_) / periodMs()) + 1;
    readyAt_ += uint64_t(passed) * periodMs();
    const Capture next = take(now / 1000.0, false);
    if (!next.triggered && (armed_ || settings_.trigger.sweep != Trigger::Auto)) return;
    sequence_ += armed_ ? 1 : passed;
    record_ = take(now / 1000.0, rolling());
    if (armed_) { armed_ = false; held_ = true; }
}

bool Simulator::fresh() {
    update();
    if (held_) { lease_ = record_; return leased_ = record_.samples > 0; }
    if (rolling()) {
        ++sequence_;
        lease_ = take(clock_.ms() / 1000.0, true);
        return leased_ = true;
    }
    const uint32_t previous = leased_ ? lease_.sequence : sequence_;
    const uint64_t limit = clock_.ms() + uint64_t(1000 + recordMs() + std::max(1000.0, recordMs() / 4));
    while (sequence_ == previous) {
        const uint64_t now = clock_.ms();
        if (now >= limit) return leased_ = false;
        const uint64_t next = std::min(limit, readyAt_);
        if (next > now && !clock_.wait(uint32_t(next - now))) return alive_ = leased_ = false;
        update();
    }
    lease_ = record_;
    return leased_ = true;
}

void Simulator::autoSetup() {
    held_ = armed_ = false;
    double slowest = 0;
    for (unsigned i = 0; i < profile_.channels; ++i) {
        Channel &ch = settings_.ch[i];
        const Signal &s = signals_[i];
        if (!ch.on) continue;
        ch.scale = nearest(kScales, std::max(0.02, 2 * s.amplitude / 5 / ch.probe)) * ch.probe;
        const double middle = ch.ac ? 0 : s.offset;
        ch.offset20 = int(std::lround(std::max(-80.0, std::min(80.0, -middle / ch.scale * 20))));
        if (s.shape != Shape::Dc && (slowest == 0 || s.hertz < slowest)) slowest = s.hertz;
    }
    if (slowest > 0) settings_.timebase = nearestTimebase(0.3 / slowest);
    settings_.trigger.sweep = Trigger::Auto;
    const unsigned src = settings_.trigger.source;
    settings_.trigger.level = settings_.ch[src].ac ? 0 : signals_[src].offset;
    restart();
    busyUntil_ = clock_.ms() + 800;
}

bool Simulator::scope(const Command &c) {
    const auto is = [&](const char *p) { return headerIs(c.header, p); };
    double v = 0;
    if (is("RUN") || is("STOP") || is("SINGle") || is("AUToscale") || is("TFORce") || is("TRIGger:FORCe")) {
        if (c.query || *c.argument) { error(-108, c.query); return true; }
        if (is("STOP")) {
            if (!held_) {
                if (!record_.samples || armed_) { ++sequence_; record_ = take(clock_.ms() / 1000.0, rolling()); }
                else if (rolling()) record_ = take(clock_.ms() / 1000.0, true);
            }
            held_ = true;
            armed_ = false;
        } else if (is("AUToscale")) autoSetup();
        else if (is("RUN") || is("SINGle")) {
            held_ = false;
            armed_ = is("SINGle") || settings_.trigger.sweep == Trigger::Single;
            restart();
        } else if (!held_) {
            ++sequence_;
            record_ = take(clock_.ms() / 1000.0, rolling());
            if (armed_) { armed_ = false; held_ = true; }
        }
        leased_ = false;
    } else if (is("TIMebase:SCALe") || is("TIMebase:MAIN:SCALe")) {
        if (c.query) number(settings_.timebase);
        else if (numeric(c, v, 1e-8, 20)) { settings_.timebase = nearestTimebase(v); restart(); }
    } else if (is("TIMebase:OFFSet") || is("TIMebase:MAIN:OFFSet")) {
        const double span = settings_.timebase * 10;
        if (c.query) number((0.5 - settings_.trigger.position / 100) * span);
        else if (numeric(c, v, -span / 2, span / 2)) {
            settings_.trigger.position = std::round((0.5 - v / span) * 1000) / 10;
            restart();
        }
    } else if (is("TIMebase:VERNier")) { if (c.query) reply("0"); }
    else if (is("ACQuire:SRATe")) number(sampleRate(profile_, settings_));
    else if (is("ACQuire:MDEPth")) {
        if (c.query) { number(samplesPerChannel(settings_)); return true; }
        if (!numeric(c, v, 1, profile_.maxRecord)) return true;
        const uint32_t inputs = settings_.ch[0].on && settings_.ch[1].on ? 2 : 1;
        uint32_t budget = 65536;
        while (budget <= profile_.maxRecord && budget / inputs < v) budget *= 2;
        if (budget > profile_.maxRecord) error(-222, false);
        else { settings_.recordBudget = budget; restart(); }
    } else if (is("ACQuire:ROLL")) {
        if (c.query) reply(settings_.roll ? "1" : "0");
        else if (boolean(c, settings_.roll)) restart();
    } else if (is("ACQuire:FRAMe")) reply(std::to_string(sequence_));
    else return false;
    return true;
}

bool Simulator::channel(const Command &c) {
    unsigned n = 0;
    const auto is = [&](const char *p) { return headerIs(c.header, p, &n); };
    enum { Display, Scale, Offset, Coupling, Probe, Counter } what;
    if (is("CHANnel#:DISPlay")) what = Display;
    else if (is("CHANnel#:SCALe")) what = Scale;
    else if (is("CHANnel#:OFFSet")) what = Offset;
    else if (is("CHANnel#:COUPling")) what = Coupling;
    else if (is("CHANnel#:PROBe")) what = Probe;
    else if (is("CHANnel#:FCNT")) what = Counter;
    else return false;
    if (n == 2 && profile_.channels == 1) { // not fitted: off, and it cannot be turned on
        if (what == Display && c.query) reply("0"); else error(-241, c.query);
        return true;
    }
    if (n < 1 || n > 2) { error(-113, c.query); return true; }
    Channel &ch = settings_.ch[n - 1];
    Trigger &t = settings_.trigger;
    const bool isSource = t.source == n - 1;
    double v = 0;
    switch (what) {
    case Display: {
        if (c.query) { reply(ch.on ? "1" : "0"); return true; }
        bool on;
        if (!boolean(c, on)) return true;
        if (!on && !settings_.ch[2 - n].on) { error(-221, false); return true; } // the last one stays on
        ch.on = on;
        if (!on && isSource) t.source = 2 - n;
        break;
    }
    case Scale: case Probe: {
        if (c.query) { number(what == Scale ? ch.scale : ch.probe); return true; }
        const double before = ch.scale;
        if (what == Scale) {
            if (!numeric(c, v, 0.0199 * ch.probe, 10.01 * ch.probe)) return true;
            ch.scale = nearest(kScales, v / ch.probe) * ch.probe;
        } else {
            if (!numeric(c, v, 1, 1000)) return true;
            const double *p = std::find(std::begin(kProbes), std::end(kProbes), v);
            if (p == std::end(kProbes)) { error(-224, false); return true; }
            ch.scale = ch.scale / ch.probe * v;
            ch.probe = v;
        }
        if (isSource) t.level *= ch.scale / before; // the level keeps its place on the screen
        break;
    }
    case Offset: {
        if (c.query) { number(ch.offset()); return true; }
        if (!numeric(c, v, -4.001 * ch.scale, 4.001 * ch.scale)) return true;
        const double before = ch.offset();
        ch.offset20 = int(std::lround(v / ch.scale * 20));
        if (isSource) t.level += before - ch.offset();
        break;
    }
    case Coupling:
        if (c.query) { reply(ch.ac ? "AC" : "DC"); return true; }
        if (headerIs(c.argument, "AC")) ch.ac = true;
        else if (headerIs(c.argument, "DC")) ch.ac = false;
        else { error(-224, false); return true; }
        break;
    case Counter:
        if (!ch.on || signals_[n - 1].shape == Shape::Dc) error(-230, true); else number(signals_[n - 1].hertz);
        return true;
    }
    restart();
    return true;
}

bool Simulator::trigger(const Command &c) {
    const auto is = [&](const char *p) { return headerIs(c.header, p); };
    Trigger &t = settings_.trigger;
    double v = 0;
    if (is("TRIGger:STATus")) {
        const bool found = held_ || take(clock_.ms() / 1000.0, false).triggered;
        reply(held_ ? "STOP" : rolling() ? "RUN" : found ? "TD" : armed_ || t.sweep != Trigger::Auto ? "WAIT" : "AUTO");
        return true;
    }
    if (is("TRIGger:POSition")) {
        if (c.query) { number(t.position); return true; }
        if (!numeric(c, v, 0, 100)) return true;
        t.position = std::round(v * 10) / 10;
    } else if (is("TRIGger:SWEep") || is("TRIGger:EDGE:SWEep")) {
        if (c.query) { reply(t.sweep == Trigger::Auto ? "AUTO" : t.sweep == Trigger::Normal ? "NORM" : "SING"); return true; }
        if (headerIs(c.argument, "AUTO")) t.sweep = Trigger::Auto;
        else if (headerIs(c.argument, "NORMal")) t.sweep = Trigger::Normal;
        else if (headerIs(c.argument, "SINGle")) t.sweep = Trigger::Single;
        else { error(-224, false); return true; }
        armed_ = !held_ && t.sweep == Trigger::Single;
    } else if (is("TRIGger:EDGE:SOURce")) {
        if (c.query) { reply("CHAN" + std::to_string(t.source + 1)); return true; }
        unsigned n = 0;
        if (!headerIs(c.argument, "CHANnel#", &n) || n < 1 || n > profile_.channels) { error(-224, false); return true; }
        if (!settings_.ch[n - 1].on) { error(-221, false); return true; }
        t.source = n - 1;
    } else if (is("TRIGger:EDGE:SLOPe")) {
        if (c.query) { reply(t.rising ? "POS" : "NEG"); return true; }
        if (headerIs(c.argument, "POSitive")) t.rising = true;
        else if (headerIs(c.argument, "NEGative")) t.rising = false;
        else { error(-224, false); return true; }
    } else if (is("TRIGger:EDGE:LEVel")) {
        if (c.query) { number(t.level); return true; }
        const Channel &ch = settings_.ch[t.source];
        const double half = 127 / kCodesPerDivision * ch.scale;
        if (!numeric(c, v, -half - ch.offset(), half - ch.offset())) return true;
        t.level = v;
    } else if (is("TRIGger:EDGE:NREJect")) {
        if (c.query) { reply(triggerReject_); return true; }
        bool on;
        if (boolean(c, on)) triggerReject_ = on ? "1" : "0";
        return true;
    } else if (is("TRIGger:MODE")) { // kept and answered; the simulated trigger is always an edge
        if (c.query) { reply(triggerMode_); return true; }
        static const char *const modes[][2] = {{"EDGE", "EDGE"}, {"PULSe", "PULS"}, {"RUNT", "RUNT"},
                                               {"SLOPe", "SLOP"}, {"VIDeo", "VID"}};
        for (const auto &m : modes) if (headerIs(c.argument, m[0])) { triggerMode_ = m[1]; return true; }
        error(-224, false);
        return true;
    } else return false;
    restart();
    return true;
}

bool Simulator::grouped(const Command &c) {
    const bool status = headerIs(c.header, "ACQuire:STATus");
    if (!c.query || (!status && !headerIs(c.header, "ACQuire:SETTings"))) return false;
    static const char *const state[] = {"TRIG:STAT", "TRIG:SWE", "ACQ:SRAT", "ACQ:INT:STAT", "ACQ:PROG", "CHAN1:FCNT",
        "CHAN2:FCNT", "MEAS:FCNT:QUAL", "SYST:REM", nullptr};
    static const char *const set[] = {"TIM:SCAL", "TIM:OFFS", "TRIG:EDGE:SOUR", "TRIG:EDGE:SLOP", "TRIG:EDGE:LEV",
        "TRIG:EDGE:NREJ", "TRIG:POS", "ACQ:MDEP", "ACQ:ROLL", "ACQ:INT", "CHAN1:DISP", "CHAN1:COUP", "CHAN1:PROB",
        "CHAN1:SCAL", "CHAN1:OFFS", "CHAN2:DISP", "CHAN2:COUP", "CHAN2:PROB", "CHAN2:SCAL", "CHAN2:OFFS", "TRIG:MODE",
        "TRIG:WHEN", "TRIG:TIME:LOW", "TRIG:TIME:UPP", "TRIG:LEV:LOW", "TRIG:LEV:HIGH", nullptr};
    std::string line;
    collect_ = &line;
    for (const char *const *q = status ? state : set; *q; ++q) {
        if (!line.empty()) line += '|';
        dispatch({*q, "", true});
    }
    collect_ = nullptr;
    reply(line);
    return true;
}

// ---- Waveforms -------------------------------------------------------------

Simulator::Span Simulator::span(uint32_t start, uint32_t stop, uint32_t points) const {
    if (!stop) stop = lease_.samples;
    Span s{start - 1, 0, 1, 0, start >= 1 && stop >= start && stop <= lease_.samples};
    if (!s.valid) return s;
    s.length = stop - start + 1;
    if (points) s.stride = (s.length + points - 1) / points;
    s.points = (s.length + s.stride - 1) / s.stride;
    return s;
}

std::string Simulator::preamble(unsigned channel, const Span &s, int type, bool absolute) const {
    const Capture::Input &in = lease_.in[channel];
    return "0," + std::to_string(type) + ',' + std::to_string(absolute ? s.points : lease_.samples) + ",1,"
           + formatted(lease_.interval * s.stride) + ','
           + formatted(lease_.origin + (absolute ? lease_.interval * s.first : 0)) + ",0,"
           + formatted(in.voltsPerCode) + ',' + formatted(in.zeroCode) + ",128";
}

// IEEE 488.2 definite block, computed while it is sent: a record never has to fit in RAM.
bool Simulator::block(const std::string &head, const Span &s, int type, unsigned mask) {
    const uint32_t bytesPerPoint = type == 0 ? 1 : type == 1 ? 2 : 4;
    uint32_t inputs = 0;
    for (unsigned i = 0; i < 2; ++i) inputs += (mask >> i) & 1;
    const uint32_t total = uint32_t(head.size()) + s.points * bytesPerPoint * inputs;
    char size[16];
    std::snprintf(size, sizeof size, "#9%09lu", (unsigned long)total);
    uint32_t left = total;
    const bool cut = fault_.truncate > 0;
    if (cut) { --fault_.truncate; left = total / 2; }

    uint8_t buffer[512];
    size_t used = 0;
    const auto flush = [&] { if (used) send(buffer, used); used = 0; };
    const auto put = [&](uint8_t b) {
        if (!left) return;
        --left;
        buffer[used++] = b;
        if (used == sizeof buffer) flush();
    };
    send(size, std::strlen(size));
    for (char ch : head) put(uint8_t(ch));
    for (unsigned ch = 0; ch < 2 && alive_; ++ch) {
        if (!((mask >> ch) & 1)) continue;
        if (type == 0 && s.stride > 1) { // every stride-th sample: jump straight to each one
            for (uint32_t i = 0; i < s.points && alive_; ++i) lease_.each(ch, s.first + i * s.stride, 1, put);
            continue;
        }
        for (uint32_t i = 0; i < s.points && alive_; ++i) {
            const uint32_t first = s.first + i * s.stride;
            const uint32_t count = std::min(s.stride, s.first + s.length - first);
            if (type == 0) {
                const uint32_t run = std::min<uint32_t>(s.points - i, 256);
                lease_.each(ch, first, run, put);
                i += run - 1;
                continue;
            }
            uint8_t low = 255, high = 0;
            int32_t sum = 0;
            lease_.each(ch, first, count, [&](uint8_t v) {
                low = std::min(low, v);
                high = std::max(high, v);
                sum += int(v) - 128;
            });
            put(low);
            put(high);
            if (type == 2) {
                const int16_t mean = int16_t(int64_t(sum) * 256 / int32_t(count));
                put(uint8_t(mean & 255));
                put(uint8_t((mean >> 8) & 255));
            }
        }
    }
    flush();
    return cut ? alive_ : send("\n", 1);
}

bool Simulator::waveform(const Command &c) {
    const auto is = [&](const char *p) { return headerIs(c.header, p); };
    double v = 0;
    if (is("WAVeform:SOURce")) {
        if (c.query) { reply("CHAN" + std::to_string(waveChannel_ + 1)); return true; }
        unsigned n = 0;
        if (!headerIs(c.argument, "CHANnel#", &n) || n < 1 || n > profile_.channels) error(-224, false);
        else waveChannel_ = n - 1;
    } else if (is("WAVeform:FORMat") || is("WAVeform:MODE")) {
        const char *only = is("WAVeform:MODE") ? "RAW" : "BYTE";
        if (c.query) reply(only); else if (!headerIs(c.argument, only)) error(-224, false);
    } else if (is("WAVeform:STARt") || is("WAVeform:STOP")) {
        uint32_t &field = is("WAVeform:STARt") ? waveStart_ : waveStop_;
        if (c.query) reply(std::to_string(field ? field : samplesPerChannel(settings_)));
        else if (numeric(c, v, is("WAVeform:STARt") ? 1 : 0, profile_.maxRecord)) field = uint32_t(v);
    } else if (is("WAVeform:POINts")) {
        if (c.query) reply(std::to_string(wavePoints_));
        else if (numeric(c, v, 0, profile_.maxRecord)) wavePoints_ = uint32_t(v);
    } else if (is("WAVeform:POINts:MODE")) {
        if (c.query) reply(pointMode_ == PointMode::Stride ? "STR" : pointMode_ == PointMode::Peak ? "PEAK" : "MEAN");
        else if (headerIs(c.argument, "STRide")) pointMode_ = PointMode::Stride;
        else if (headerIs(c.argument, "PEAK")) pointMode_ = PointMode::Peak;
        else if (headerIs(c.argument, "MEAN")) pointMode_ = PointMode::Mean;
        else error(-224, false);
    } else if (is("WAVeform:SNAPshot")) { leased_ = false; preambles_ = 0; }
    else if (is("WAVeform:SEQuence")) {
        if (lease()) reply(std::to_string(lease_.sequence)); else if (alive_) error(-230, true);
    } else if (is("WAVeform:PREamble") || is("WAVeform:DATA")) {
        const bool pre = is("WAVeform:PREamble");
        if (!c.query) { error(-109, false); return true; }
        const unsigned bit = 1u << waveChannel_;
        const bool repeated = pre && (preambles_ & bit); // asked twice: the client wants the next record
        if (repeated) preambles_ = 0;
        if (!(repeated ? fresh() : lease())) { if (alive_) error(-230, true); return true; }
        if (!lease_.in[waveChannel_].on) { error(-230, true); return true; }
        const Span s = span(waveStart_, waveStop_, wavePoints_);
        if (!s.valid && (!pre || wavePoints_)) { error(-222, true); return true; }
        const int type = wavePoints_ ? int(pointMode_) : 0;
        if (pre) {
            preambles_ |= bit;
            reply(preamble(waveChannel_, s, type, wavePoints_ != 0));
        } else block("", s, type, bit);
    } else if (is("WAVeform:FRAMe") || is("WAVeform:ENVelope") || is("WAVeform:VIEW")) {
        if (!c.query) { error(-109, false); return true; }
        const bool frame = is("WAVeform:FRAMe"), envelope = is("WAVeform:ENVelope");
        uint32_t buckets = envelope ? 1500 : 320;
        if (!frame && *c.argument) {
            if (!parseNumber(c.argument, v)) { error(-224, true); return true; }
            if (v < 100 || v > (envelope ? profile_.maxRecord : 1024)) { error(-222, true); return true; }
            buckets = uint32_t(v);
        }
        if (!fresh()) { if (alive_) error(-230, true); return true; }
        const Span s = envelope ? span(1, 0, buckets) : span(waveStart_, waveStop_, frame ? wavePoints_ : buckets);
        if (!s.valid) { error(-222, true); return true; }
        const int type = !frame ? 1 : wavePoints_ ? int(pointMode_) : 0;
        unsigned mask = 0, inputs = 0;
        std::string lines;
        for (unsigned i = 0; i < 2; ++i) {
            if (!lease_.in[i].on) continue;
            mask |= 1u << i;
            ++inputs;
            lines += "CHAN" + std::to_string(i + 1) + ',' + preamble(i, s, type, true) + '\n';
        }
        block(std::to_string(lease_.sequence) + ',' + std::to_string(inputs) + '\n' + lines, s, type, mask);
        preambles_ = 0;
    } else return false;
    return true;
}

bool Simulator::measurements(const Command &c) {
    const auto is = [&](const char *p) { return headerIs(c.header, p); };
    if (is("WAVeform:MEASure")) {
        if (!c.query) { error(-109, false); return true; }
        const bool whole = headerIs(c.argument, "RECord");
        if (*c.argument && !whole && !headerIs(c.argument, "SCReen")) { error(-224, true); return true; }
        if (!lease()) { if (alive_) error(-230, true); return true; }
        if (!lease_.in[waveChannel_].on) { error(-230, true); return true; }
        const Span s = whole ? span(1, 0, 0) : span(waveStart_, waveStop_, 0);
        if (!s.valid) { error(-222, true); return true; }
        const Measurements m = measure(lease_, waveChannel_, s.first, s.length);
        std::string line;
        for (double x : {m.hertz, m.vpp, m.rms, m.period, m.mean, m.min, m.max, m.acRms, m.duty}) line += formatted(x) + ',';
        line += std::to_string(m.edges) + ",NAN,";
        const double hertz = lease_.in[waveChannel_].hertz;
        for (double x : {hertz > 0 ? hertz : kNan, m.amplitude, m.top, m.bottom}) line += formatted(x) + ',';
        reply(line + (m.clipped ? "1," : "0,") + (std::isfinite(m.hertz) ? "EDGE" : "NONE"));
    } else if (is("MEASure:FCNT") || is("MEASure:COUNter") || is("MEASure:FCNT:QUALity") || is("MEASure:COUNter:QUALity")) {
        const Signal &s = signals_[settings_.trigger.source];
        if (s.shape == Shape::Dc) error(-230, true);
        else if (is("MEASure:FCNT") || is("MEASure:COUNter")) number(s.hertz);
        else reply("CLEAN,0");
    } else return false;
    return true;
}

// ---- Generator -------------------------------------------------------------

void Simulator::external(bool on) {
    external_ = on;
    linked_[0] = true;
    shape_ = on ? "SIN" : "SQU";
    output_ = on;
    frequency_ = 1000;
    duty_ = 50;
    refreshSignals();
    restart();
}

void Simulator::nextSignal() {
    if (!external_) { external(true); return; }
    if (shape_ == "TRAP") { external(false); return; }
    const bool ramp = shape_ == "RAMP";
    if (ramp && symmetry_ > 99) shape_ = "TRAP";
    else {
        shape_ = "RAMP";
        symmetry_ = ramp ? 100 : 50;
    }
    output_ = linked_[0] = true;
    frequency_ = std::min(frequency_, generatorMaxHz());
    refreshSignals();
    restart();
}

const char *Simulator::signalName() const {
    return !external_ ? "own square" : shape_ == "SIN" ? "sine" : shape_ == "SQU" ? "square"
           : shape_ == "TRAP" ? "trapezoid" : symmetry_ == 50 ? "triangle" : "ramp";
}

double Simulator::generatorMaxHz() const {
    if (!external_) return profile_.generatorMaxHz;
    return shape_ == "SIN" ? 25e6 : shape_ == "RAMP" ? 1e6 : shape_ == "TRAP" ? 5e6 : 10e6;
}

bool Simulator::generator(const Command &c) {
    const auto is = [&](const char *p) { return headerIs(c.header, p); };
    const bool awg = external_, pin = !awg && !std::strcmp(profile_.generator, "PIN");
    const bool codes = !awg && !pin; // levels are DAC codes
    double v = 0;
    if (is("SOURce:FUNCtion")) {
        if (c.query) { reply(shape_); return true; }
        static const char *const shapes[][2] = {{"SQUare", "SQU"}, {"SINusoid", "SIN"}, {"TRIangle", "TRI"},
                                                {"RAMP", "RAMP"}, {"HALF", "HALF"}, {"POSitive", "POS"},
                                                {"TRAPezoid", "TRAP"}};
        const char *found = nullptr;
        for (const auto &s : shapes) if (headerIs(c.argument, s[0])) found = s[1];
        if (!found) { error(-224, false); return true; }
        const std::string wanted = found;
        const bool served = pin ? wanted == "SQU"
                            : awg ? wanted == "SIN" || wanted == "SQU" || wanted == "RAMP" || wanted == "TRAP"
                                  : wanted != "TRAP";
        if (!served) { error(-241, false); return true; }
        shape_ = wanted;
        frequency_ = std::min(frequency_, generatorMaxHz());
    } else if (is("SOURce:FREQuency")) {
        if (c.query) { number(frequency_); return true; }
        if (!numeric(c, v, pin ? 0.1 : 0.001, generatorMaxHz())) return true;
        frequency_ = v;
    } else if (is("SOURce:PULSe:DCYCle")) {
        if (c.query) { number(duty_); return true; }
        if (!numeric(c, v, 1, 99)) return true;
        duty_ = v;
    } else if (is("SOURce:LEVel:LOW") || is("SOURce:LEVel:HIGH")) {
        if (!codes) { error(-241, c.query); return true; }
        double &level = is("SOURce:LEVel:LOW") ? levelLow_ : levelHigh_;
        if (c.query) { number(level); return true; }
        if (!numeric(c, v, 0, 4095)) return true;
        level = std::round(v);
    } else if (is("SOURce:LEVel:PROFile") || is("SOURce:SQUare:DRIVe")) { // kept, no effect on the signal
        if (!codes) { error(-241, c.query); return true; }
        const bool profile = is("SOURce:LEVel:PROFile");
        std::string &kept = profile ? levelProfile_ : drive_;
        if (c.query) { reply(kept); return true; }
        static const char *const profiles[][2] = {{"DEDicated", "DED"}, {"LOW", "LOW"}, {"HIGH", "HIGH"}, {"CUSTom", "CUST"}};
        static const char *const drives[][2] = {{"FACTory", "FACT"}, {"PWM", "PWM"}};
        const char *found = nullptr;
        if (profile) { for (const auto &x : profiles) if (headerIs(c.argument, x[0])) found = x[1]; }
        else for (const auto &x : drives) if (headerIs(c.argument, x[0])) found = x[1];
        if (found) kept = found; else error(-224, false);
        return true;
    } else if (is("SOURce:LEVel:PATH")) {
        if (!codes || !c.query) error(-241, c.query); else reply("DAC");
        return true;
    } else if (is("SOURce:VOLTage") || is("SOURce:VOLTage:OFFSet")) {
        if (!awg) { error(-241, c.query); return true; }
        const bool offset = is("SOURce:VOLTage:OFFSet");
        double &kept = offset ? voltsOffset_ : volts_;
        if (c.query) { number(kept); return true; }
        const double left = 2.5 - std::fabs(offset ? volts_ : voltsOffset_); // both together: 2.5 V at most
        if (!numeric(c, v, offset ? -left : 0, left)) return true;
        kept = v;
    } else if (is("SOURce:FUNCtion:RAMP:SYMMetry")) {
        if (!awg) { error(-241, c.query); return true; }
        if (c.query) { number(symmetry_); return true; }
        if (!numeric(c, v, 0, 100)) return true;
        symmetry_ = v;
    } else if (is("SOURce:TRAPezoid:RISE") || is("SOURce:TRAPezoid:HIGH") || is("SOURce:TRAPezoid:FALL")) {
        if (!awg) { error(-241, c.query); return true; }
        double &part = is("SOURce:TRAPezoid:RISE") ? rise_ : is("SOURce:TRAPezoid:HIGH") ? high_ : fall_;
        if (c.query) { number(part); return true; }
        if (!numeric(c, v, 0, 100 - (rise_ + high_ + fall_ - part))) return true;
        part = v;
    } else if (is("OUTPut")) {
        if (c.query) { reply(output_ ? "1" : "0"); return true; }
        if (!boolean(c, output_)) return true;
    } else if (is("OUTPut:STARtup")) {
        if (c.query) reply(restore_ ? "REST" : "OFF");
        else if (headerIs(c.argument, "RESTore")) restore_ = true;
        else if (headerIs(c.argument, "OFF")) restore_ = false;
        else error(-224, false);
        return true;
    } else return false;
    refreshSignals();
    if (linked_[0] || linked_[1]) restart();
    return true;
}

// ---- Multimeter ------------------------------------------------------------

bool Simulator::meter(const Command &c) {
    const bool prefixed = !strncasecmp(c.header, "DMM:", 4), allowed = !scopeProfile_ || parallel_;
    const char *header = prefixed ? c.header + 4 : c.header;
    const auto is = [&](const char *p) { return headerIs(header, p); };
    double v = 0;
    if (!prefixed && headerIs(c.header, "SYSTem:DMM:RESult")) { if (!allowed) return false; reply(meter_.result(clock_.ms())); return true; }
    if (!prefixed && !strncasecmp(c.header, "SYST", 4)) {
        if (!allowed) return false;
        if (is("SYSTem:DMM:STATistics")) reply(meter_.statistics());
        else if (is("SYSTem:DMM:STATistics:RESet")) meter_.resetStatistics();
        else if (is("SYSTem:DMM:RANGe:LIST")) {
            const auto list = meter_.ranges();
            if (list.empty()) { error(-221, true); return true; }
            std::string line = std::to_string(list.size());
            for (double r : list) line += ',' + formatted(r);
            reply(line);
        } else if (is("SYSTem:DMM:HOLD") || is("SYSTem:DMM:RELative")) {
            const bool hold = is("SYSTem:DMM:HOLD");
            if (c.query) { reply((hold ? meter_.hold() : meter_.relative()) ? "1" : "0"); return true; }
            bool on;
            if (boolean(c, on)) { if (hold) meter_.setHold(on); else meter_.setRelative(on); }
        } else if (is("SYSTem:DMM:TEMPerature:UNIT")) {
            if (c.query) reply(meter_.fahrenheit ? "F" : "C");
            else if (headerIs(c.argument, "F")) meter_.fahrenheit = true;
            else if (headerIs(c.argument, "C")) meter_.fahrenheit = false;
            else error(-224, false);
        } else return false;
        return true;
    }
    // Without the DMM: prefix these belong to the meter's own profile.
    if (prefixed ? !allowed : scopeProfile_) return false;
    for (int i = 0; i < Meter::kFunctions; ++i)
        if (is(kMeterConfigure[i])) { meter_.select(i); return true; }
    if (is("FUNCtion")) {
        if (c.query) reply(std::string("\"") + kMeterNames[meter_.function()] + '"'); else error(-224, false);
    } else if (is("FUNCtion2") || is("FUNC2")) {
        if (c.query) reply(meter_.showsFrequency ? "\"FREQ\"" : "\"NONe\"");
        else if (std::strstr(c.argument, "FREQ")) {
            const std::string name = kMeterNames[meter_.function()];
            if (name.find("AC") == std::string::npos) error(-221, false); else meter_.showsFrequency = true;
        } else meter_.showsFrequency = false;
    } else if (is("AUTO")) { if (c.query) reply(meter_.automatic() ? "1" : "0"); else meter_.setAuto(); }
    else if (is("RANGe")) {
        if (c.query) error(-108, true);
        else if (numeric(c, v, 1, 16) && !meter_.setRange(unsigned(v))) error(-222, false);
    } else if (is("MEASure") || is("MEAS1") || is("READ") || is("FETCh")) number(meter_.reading());
    else return false;
    return true;
}

} // namespace sim
