#pragma once
#include "io.hpp"
#include "meter.hpp"
#include "scope.hpp"
#include <deque>
#include <string>

namespace sim {

// The whole instrument. One client at a time: execute() is not reentrant.
class Simulator {
public:
    Simulator(const Profile &profile, Clock &clock, const char *version);

    void openSession();                             // a client connected: its waveform settings start over
    bool execute(const char *line, Sink &sink);     // one command line; false when the link is gone

    // A bench generator on the input in place of the instrument's own. SYST:CAP? then answers
    // GEN=AWG, so clients offer its shapes and levels in volts. Call it between sessions.
    void external(bool on);
    bool external() const { return external_; }

    // One button, all the signals: own square, then an external sine, triangle, ramp and trapezoid.
    // Frequency and levels stay from one external shape to the next.
    void nextSignal();
    const char *signalName() const;

private:
    struct Command { const char *header, *argument; bool query; };
    enum class PointMode { Stride, Peak, Mean };

    // Dispatch. Each returns false when the header is not its own.
    bool common(const Command &c);
    bool system(const Command &c);
    bool simulation(const Command &c);
    bool scope(const Command &c);
    bool channel(const Command &c);
    bool trigger(const Command &c);
    bool waveform(const Command &c);
    bool measurements(const Command &c);
    bool generator(const Command &c);
    bool meter(const Command &c);
    bool grouped(const Command &c);
    void dispatch(const Command &c);

    // Replies and errors. A refused query answers NAN and queues its error.
    void reply(const std::string &text);
    void number(double v) { reply(formatted(v)); }
    static std::string formatted(double v);
    void error(int code, bool query);
    bool numeric(const Command &c, double &v, double low, double high);
    bool boolean(const Command &c, bool &v);

    // Acquisition.
    double recordMs() const { return settings_.timebase * 1e4; }
    uint32_t periodMs() const;
    bool rolling() const;
    void restart();                                 // a setting changed: the running capture starts over
    void refreshSignals();
    void update();
    Capture take(double seconds, bool roll);
    bool fresh();                                   // new record into lease_, waiting for it in RUN
    bool lease() { return leased_ || fresh(); }
    void autoSetup();

    struct Span { uint32_t first, length, stride, points; bool valid; };
    Span span(uint32_t start, uint32_t stop, uint32_t points) const;
    std::string preamble(unsigned channel, const Span &s, int type, bool absolute) const;
    bool block(const std::string &head, const Span &s, int type, unsigned mask);
    bool send(const void *data, size_t size);
    bool flush();
    void handle(const char *line, Sink &sink);

    const Profile &profile_;
    Clock &clock_;
    const char *version_;
    Sink *sink_ = nullptr;
    std::string *collect_ = nullptr;                // set while a grouped query gathers its fields
    bool alive_ = true;
    uint8_t out_[1400];                             // replies leave in full packets
    size_t pending_ = 0;
    std::deque<int> errors_;
    unsigned eventMask_ = 0; // *ESE: only kept and answered, clients use it as an echo to find their place again

    ScopeSettings settings_;
    Signal signals_[2];
    bool linked_[2] = {true, false};                // the input follows the generator
    std::string triggerMode_, triggerReject_;
    bool held_ = false, armed_ = false;
    Capture record_, lease_;                        // the held record, the one this client reads
    bool leased_ = false;
    uint32_t sequence_ = 0;
    uint64_t readyAt_ = 0, busyUntil_ = 0;

    unsigned waveChannel_ = 0, preambles_ = 0;
    uint32_t waveStart_ = 1, waveStop_ = 0, wavePoints_ = 0;
    PointMode pointMode_ = PointMode::Stride;

    Meter meter_;
    std::string mode_, shape_, levelProfile_, drive_;
    bool scopeProfile_ = true, parallel_ = false, remote_ = false, output_ = false, restore_ = false;
    double frequency_ = 1000, duty_ = 50, levelLow_ = 0, levelHigh_ = 4095;

    struct { uint32_t delayMs = 0, silent = 0, truncate = 0, commands = 0; bool drop = false; } fault_;

    bool external_ = false;
    double volts_ = 2, voltsOffset_ = 0, symmetry_ = 50, rise_ = 25, high_ = 25, fall_ = 25;
    const char *generatorKind() const { return external_ ? "AWG" : profile_.generator; }
    double generatorMaxHz() const;

    void reset();
};

} // namespace sim
