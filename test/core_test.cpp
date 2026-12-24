// Drives the simulator the way a client does and decodes what it answers.
#include "framing.hpp"
#include "scpi_text.hpp"
#include "simulator.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

using namespace sim;

static int failures = 0, checks = 0;
#define CHECK(x) (++checks, (x) ? void() : (++failures, void(std::printf("FAIL line %d: %s\n", __LINE__, #x))))
#define NEAR(a, b, tolerance) do { const double a_ = (a), b_ = (b); ++checks; \
    if (!(std::fabs(a_ - b_) <= (tolerance))) { ++failures; std::printf("FAIL line %d: %s = %g, wanted %g\n", __LINE__, #a, a_, b_); } } while (0)

struct FakeClock : Clock {
    uint64_t now = 1000, waited = 0;
    uint64_t ms() override { return now; }
    bool wait(uint32_t t) override { now += t; waited += t; return true; }
};
struct Buffer : Sink {
    std::string text;
    bool dropped = false;
    bool write(const void *d, size_t n) override { text.append(static_cast<const char *>(d), n); return true; }
    void drop() override { dropped = true; }
};

struct Client {
    FakeClock clock;
    Simulator sim;
    explicit Client(const Profile &p) : sim(p, clock, "0.1.0") { sim.openSession(); }
    std::string ask(const std::string &line) {
        Buffer b;
        sim.execute(line.c_str(), b);
        if (!b.text.empty() && b.text.back() == '\n') b.text.pop_back();
        return b.text;
    }
    double value(const std::string &q) { return std::atof(ask(q).c_str()); }
    int error() { return std::atoi(ask("SYST:ERR?").c_str()); }
};

static std::vector<std::string> split(const std::string &s, char by) {
    std::vector<std::string> out;
    std::stringstream in(s);
    for (std::string part; std::getline(in, part, by);) out.push_back(part);
    return out;
}

struct Trace { int channel = 0, type = 0; double dt = 0, t0 = 0; std::vector<double> low, high, mean; };
struct Frame { bool good = false; long sequence = 0; std::vector<Trace> traces; };

static Frame decode(const std::string &block) {
    Frame f;
    if (block.size() < 11 || block[0] != '#' || block[1] != '9') return f;
    const size_t length = std::strtoul(block.substr(2, 9).c_str(), nullptr, 10);
    if (block.size() != 11 + length) return f;
    const std::string body = block.substr(11);
    size_t at = body.find('\n');
    const auto head = split(body.substr(0, at++), ',');
    f.sequence = std::atol(head[0].c_str());
    std::vector<std::vector<std::string>> lines;
    for (int i = 0; i < std::atoi(head[1].c_str()); ++i) {
        const size_t end = body.find('\n', at);
        lines.push_back(split(body.substr(at, end - at), ','));
        at = end + 1;
    }
    for (const auto &p : lines) {
        if (p.size() != 11) return f;
        Trace t;
        t.channel = p[0].back() - '0';
        t.type = std::atoi(p[2].c_str());
        t.dt = std::atof(p[5].c_str());
        t.t0 = std::atof(p[6].c_str());
        const double gain = std::atof(p[8].c_str()), zero = std::atof(p[9].c_str());
        const auto volts = [&](double code) { return (code - zero - 128) * gain; };
        for (int i = 0; i < std::atoi(p[3].c_str()); ++i) {
            t.low.push_back(volts(uint8_t(body.at(at++))));
            t.high.push_back(t.type ? volts(uint8_t(body.at(at++))) : t.low.back());
            if (t.type == 2) {
                const int16_t m = int16_t(uint8_t(body.at(at)) | uint8_t(body.at(at + 1)) << 8);
                at += 2;
                t.mean.push_back((m / 256.0 - zero) * gain);
            }
        }
        f.traces.push_back(t);
    }
    f.good = at == body.size();
    return f;
}

static void text() {
    unsigned n = 0;
    CHECK(headerIs("tim:scal", "TIMebase:SCALe"));
    CHECK(headerIs(":TIMEBASE:SCAL", "TIMebase:SCALe"));
    CHECK(!headerIs("TIMEB:SCAL", "TIMebase:SCALe"));
    CHECK(!headerIs("TIM", "TIMebase:SCALe"));
    CHECK(headerIs("CHAN2:DISP", "CHANnel#:DISPlay", &n) && n == 2);
    CHECK(headerIs("channel1:offset", "CHANnel#:OFFSet", &n) && n == 1);
    CHECK(!headerIs("CHAN:DISP", "CHANnel#:DISPlay", &n));
    double v = 0;
    CHECK(parseNumber("500mV", v)); NEAR(v, 0.5, 1e-12);
    CHECK(parseNumber("1 kHz", v)); NEAR(v, 1000, 1e-9);
    CHECK(parseNumber("2.00e-04", v)); NEAR(v, 2e-4, 1e-15);
    CHECK(parseNumber("10us", v)); NEAR(v, 1e-5, 1e-15);
    CHECK(!parseNumber("nan", v) && !parseNumber("inf", v) && !parseNumber("5x", v) && !parseNumber("", v));
}

static void identity() {
    Client a(kZt702s), b(kZt703s);
    CHECK(a.ask("SYST:CAP?").find("MODEL=ZT702S,") == 0);
    CHECK(a.ask("SYST:CAP?").find(",CHAN=1,") != std::string::npos);
    CHECK(b.ask("SYST:CAP?").find(",CHAN=2,") != std::string::npos);
    CHECK(a.ask("*IDN?").find("OpenOSC,DS1052,") == 0);
    CHECK(a.ask("CHAN2:DISP?") == "0");
    CHECK(b.ask("CHAN2:DISP?") == "1");
    CHECK(a.error() == 0);
    CHECK(a.ask("NO:SUCH?") == "NAN" && a.error() == -113 && a.error() == 0);
    a.ask("CHAN2:DISP ON");
    CHECK(a.error() == -241);
    CHECK(split(b.ask("ACQ:STAT?"), '|').size() == 9);
    CHECK(split(b.ask("ACQ:SETT?"), '|').size() == 26 && b.error() == 0);
}

static void settings() {
    Client c(kZt702s);
    c.ask("TIM:SCAL 2.00e-04"); NEAR(c.value("TIM:SCAL?"), 2e-4, 1e-12);
    c.ask("TIM:SCAL 100"); CHECK(c.error() == -222);
    c.ask("CHAN1:PROB 10"); NEAR(c.value("CHAN1:SCAL?"), 10, 1e-9);
    c.ask("CHAN1:PROB 1"); c.ask("TRIG:EDGE:LEV 1"); c.ask("CHAN1:SCAL 2");
    NEAR(c.value("TRIG:EDGE:LEV?"), 2, 1e-9);        // the level follows V/div
    c.ask("CHAN1:OFFS 1"); NEAR(c.value("CHAN1:OFFS?"), 1, 1e-9);
    NEAR(c.value("TRIG:EDGE:LEV?"), 1, 1e-9);        // and the vertical position
    c.ask("CHAN1:OFFS 9"); CHECK(c.error() == -222);
    c.ask("CHAN1:DISP OFF"); CHECK(c.error() == -221); // the last input stays on
    c.ask("ACQ:MDEP 524288"); NEAR(c.value("ACQ:MDEP?"), 524288, 0);
    c.ask("TIM:SCAL 1e-3"); c.ask("TIM:OFFS 1e-3"); NEAR(c.value("TRIG:POS?"), 40, 1e-9);
    CHECK(c.error() == 0);
}

static void frames() {
    Client c(kZt703s);
    c.ask("SIM:CHAN1:SHAP SIN"); c.ask("SIM:CHAN1:AMPL 2"); c.ask("SIM:CHAN1:OFFS 0.5"); c.ask("SIM:CHAN1:NOIS 0");
    c.ask("CHAN1:SCAL 1"); c.ask("CHAN1:OFFS -0.5"); c.ask("TIM:SCAL 5e-4"); c.ask("TRIG:EDGE:LEV 0.5");
    const Frame f = decode(c.ask("WAV:FRAM?"));
    CHECK(f.good && f.traces.size() == 2);
    const Trace &t = f.traces[0];
    CHECK(t.low.size() == 32768 && t.type == 0);
    NEAR(t.dt * t.low.size(), 5e-3, 1e-9);
    double low = 9, high = -9, worst = 0;
    for (size_t i = 0; i < t.low.size(); ++i) {
        low = std::min(low, t.low[i]); high = std::max(high, t.low[i]);
        const double ideal = 0.5 + 2 * std::sin(6.283185307179586 * 1000 * (t.t0 + i * t.dt));
        worst = std::max(worst, std::fabs(t.low[i] - ideal));
    }
    NEAR(high, 2.5, 0.05); NEAR(low, -1.5, 0.05);
    NEAR(worst, 0, 0.04);                            // the whole trace, trigger at t = 0

    // A window, thinned three ways, agrees with the raw record of the same capture.
    c.ask("STOP");
    const Trace raw = decode(c.ask("WAV:FRAM?")).traces[0];
    c.ask("WAV:STAR 1001"); c.ask("WAV:STOP 5000"); c.ask("WAV:POIN 400");
    const Trace part = decode(c.ask("WAV:FRAM?")).traces[0];
    CHECK(part.low.size() == 400 && part.type == 0);
    NEAR(part.t0, raw.t0 + 1000 * raw.dt, 2e-11) /* replies carry 9 digits */;
    bool same = true;
    for (size_t i = 0; i < 400; ++i) same = same && part.low[i] == raw.low[1000 + i * 10];
    CHECK(same);
    c.ask("WAV:POIN:MODE PEAK");
    const Trace peak = decode(c.ask("WAV:FRAM?")).traces[0];
    c.ask("WAV:POIN:MODE MEAN");
    const Trace mean = decode(c.ask("WAV:FRAM?")).traces[0];
    CHECK(peak.type == 1 && mean.type == 2 && mean.mean.size() == 400);
    same = true;
    double meanError = 0;
    for (size_t i = 0; i < 400; ++i) {
        double lo = 99, hi = -99, sum = 0;
        for (size_t k = 0; k < 10; ++k) {
            const double v = raw.low[1000 + i * 10 + k];
            lo = std::min(lo, v); hi = std::max(hi, v); sum += v / 10;
        }
        same = same && peak.low[i] == lo && peak.high[i] == hi;
        meanError = std::max(meanError, std::fabs(mean.mean[i] - sum));
    }
    CHECK(same);
    NEAR(meanError, 0, 0.0005);
    CHECK(decode(c.ask("WAV:VIEW? 400")).traces[0].low.size() == 400);
    CHECK(decode(c.ask("WAV:ENV? 400")).traces[1].low.size() <= 400);
    c.ask("WAV:STOP 40000");
    CHECK(c.ask("WAV:FRAM?") == "NAN" && c.error() == -222);
    CHECK(c.ask("WAV:VIEW? 50") == "NAN" && c.error() == -222);
}

static void lease() {
    Client c(kZt703s);
    c.ask("SIM:CHAN2:FREQ 1234.5");
    c.ask("WAV:POIN 0"); c.ask("WAV:SNAP");
    const long first = std::atol(c.ask("WAV:SEQ?").c_str());
    c.clock.now += 5000;                              // the scope goes on, this client's record does not
    CHECK(std::atol(c.ask("WAV:SEQ?").c_str()) == first);
    const std::string a = c.ask("WAV:DATA?");
    c.clock.now += 5000;
    CHECK(a == c.ask("WAV:DATA?"));
    const auto pre = split(c.ask("WAV:PRE?"), ',');
    CHECK(pre.size() == 10 && pre[2] == "32768" && a.substr(0, 11) == "#9000032768");
    c.ask("WAV:SNAP");
    CHECK(std::atol(c.ask("WAV:SEQ?").c_str()) > first);
    CHECK(c.ask("WAV:DATA?") != a);
    CHECK(c.error() == 0);
}

static void runAndHold() {
    Client c(kZt702s);
    const Frame a = decode(c.ask("WAV:FRAM?")), b = decode(c.ask("WAV:FRAM?"));
    CHECK(b.sequence > a.sequence);
    c.ask("TIM:SCAL 0.1");                            // a 1 s record takes 1 s to come
    c.clock.waited = 0;
    CHECK(decode(c.ask("WAV:FRAM?")).good);
    CHECK(c.clock.waited > 900 && c.clock.waited < 1100);
    c.ask("STOP");
    CHECK(c.ask("TRIG:STAT?") == "STOP");
    const std::string held = c.ask("WAV:FRAM?");
    c.clock.now += 9000;
    CHECK(held == c.ask("WAV:FRAM?"));

    c.ask("TIM:SCAL 1e-4"); c.ask("TRIG:SWE NORM"); c.ask("CHAN1:SCAL 2"); c.ask("TRIG:EDGE:LEV 6"); c.ask("RUN");
    CHECK(c.ask("TRIG:STAT?") == "WAIT");
    c.clock.waited = 0;
    CHECK(c.ask("WAV:FRAM?") == "NAN" && c.error() == -230);
    CHECK(c.clock.waited >= 2000);
    c.ask("SING");
    c.clock.now += 1000;
    CHECK(c.ask("TRIG:STAT?") == "WAIT");
    c.ask("TRIG:EDGE:LEV 1.5");
    c.clock.now += 1000;
    CHECK(c.ask("TRIG:STAT?") == "STOP");
    CHECK(decode(c.ask("WAV:FRAM?")).good);
    c.ask("TRIG:SWE AUTO"); c.ask("RUN"); c.ask("TIM:SCAL 0.5");
    CHECK(c.ask("TRIG:STAT?") == "RUN");              // roll
    c.clock.waited = 0;
    const Frame roll = decode(c.ask("WAV:FRAM?"));
    CHECK(roll.good && c.clock.waited == 0);
    NEAR(roll.traces[0].t0 + (roll.traces[0].low.size() - 1) * roll.traces[0].dt, 0, 1e-6);
}

static void measuring() {
    Client c(kZt702s);
    c.ask("OUTP ON"); c.ask("SOUR:FREQ 2500"); c.ask("SOUR:PULS:DCYC 30"); c.ask("SIM:CHAN1:NOIS 0.01");
    c.ask("AUT");
    CHECK(c.ask("*OPC?") == "1");
    NEAR(c.value("ACQ:SRAT?"), 50e6, 1);
    c.ask("WAV:STOP 60000");                          // three whole periods of 20000 samples
    c.ask("WAV:SNAP");
    const auto m = split(c.ask("WAV:MEAS?"), ',');
    CHECK(m.size() == 17);
    if (m.size() == 17) {
        NEAR(std::atof(m[0].c_str()), 2500, 5);
        NEAR(std::atof(m[1].c_str()), 3, 0.15);
        NEAR(std::atof(m[4].c_str()), 0.9, 0.06);
        NEAR(std::atof(m[8].c_str()), 30, 0.2);
        NEAR(std::atof(m[12].c_str()), 3, 0.15);
        CHECK(m[15] == "0" && m[16] == "EDGE");
    }
    NEAR(c.value("MEAS:FCNT?"), 2500, 1e-6);
    c.ask("CHAN1:COUP AC"); c.ask("WAV:SNAP");
    NEAR(std::atof(split(c.ask("WAV:MEAS?"), ',')[4].c_str()), 0, 0.06);
    c.ask("SOUR:FUNC SIN"); CHECK(c.error() == -241); // the 702S only has a square
    CHECK(c.ask("SOUR:LEV:LOW?") == "NAN" && c.error() == -241);
}

static void serialText() {
    // The UART signal must decode to its text: bits are sampled at their centre.
    Client c(kZt702s);
    c.ask("SIM:CHAN1:SHAP UART"); c.ask("SIM:CHAN1:BAUD 9600"); c.ask("SIM:CHAN1:AMPL 1.65"); c.ask("SIM:CHAN1:OFFS 1.65");
    c.ask("CHAN1:SCAL 1"); c.ask("TRIG:EDGE:SLOP NEG"); c.ask("TRIG:EDGE:LEV 1.65"); c.ask("TRIG:POS 0"); c.ask("TIM:SCAL 5e-3");
    const Trace t = decode(c.ask("WAV:FRAM?")).traces[0];
    const auto level = [&](double s) { return t.low.at(size_t((s - t.t0) / t.dt)) > 1.65; };
    std::string got;
    double at = 0;
    const double bit = 1.0 / 9600;
    // Find an idle stretch (12 high bits), then read characters after the next start bit.
    double high = 0;
    for (at = 0; high < 12 * bit; at += bit / 20) high = level(at) ? high + bit / 20 : 0;
    for (int k = 0; k < 10; ++k) {
        while (level(at)) at += bit / 50;
        int value = 0;
        for (int b = 0; b < 8; ++b) value |= level(at + (1.5 + b) * bit) << b;
        got += char(value);
        at += 9.5 * bit;
    }
    CHECK(got == uartText());
}

static void multimeter() {
    Client c(kZt702s);
    CHECK(c.ask("SYST:DMM:RES?") == "NAN" && c.error() == -113);
    c.ask("SYST:MODE DMM");
    CHECK(c.ask("SYST:MODE?") == "DMM" && c.ask("SYST:PROF?") == "XDM1041");
    CHECK(c.ask("TIM:SCAL?") == "NAN" && c.error() == -113);
    auto r = split(c.ask("SYST:DMM:RES?"), ',');
    CHECK(r.size() == 11 && r[0] == "0" && r[2] == "0" && r[5] == "2" && r[6] == "1");
    NEAR(std::atof(r[1].c_str()), 5.012, 0.01);
    CHECK(split(c.ask("SYST:DMM:RANG:LIST?"), ',').size() == 5);
    c.ask("RANG 1");
    CHECK(split(c.ask("SYST:DMM:RES?"), ',')[2] == "6"); // 5 V on the 1 V range
    c.ask("AUTO"); c.ask("SIM:DMM:VAL 230");
    NEAR(std::atof(split(c.ask("SYST:DMM:RES?"), ',')[1].c_str()), 230, 1);
    c.clock.now += 3300;
    CHECK(std::atoi(c.ask("SYST:DMM:STAT?").c_str()) >= 10);
    c.ask("SYST:DMM:REL 1");
    NEAR(std::atof(split(c.ask("SYST:DMM:RES?"), ',')[1].c_str()), 0, 0.01);
    c.ask("CONF:VOLT:AC"); c.ask("FUNC2 \"FREQ\"");
    r = split(c.ask("SYST:DMM:RES?"), ',');
    CHECK(r[0] == "1" && r[4] == "5"); NEAR(std::atof(r[3].c_str()), 60, 0.1);
    c.ask("SYST:MODE SCOP"); c.ask("SYST:PAR ON");
    c.ask("DMM:CONF:TEMP");
    CHECK(split(c.ask("SYST:DMM:RES?"), ',')[0] == "12" && c.ask("TIM:SCAL?") != "NAN");
    CHECK(c.error() == 0);
}

static void faults() {
    Client c(kZt702s);
    c.ask("WAV:POIN 300"); c.ask("SIM:FAUL:TRUN 1");
    CHECK(!decode(c.ask("WAV:FRAM?")).good && decode(c.ask("WAV:FRAM?")).good);
    c.ask("SIM:FAUL:SIL 1");
    CHECK(c.ask("*IDN?").empty() && !c.ask("*IDN?").empty());
    // After a lost answer a client sends a marker and waits for it to come back.
    c.ask("SIM:FAUL:SIL 1"); c.ask("*IDN?");
    CHECK(c.ask("*ESE 171").empty() && c.ask("*ESE?") == "171" && c.error() == 0);
    c.ask("*ESE 256"); CHECK(c.error() == -222 && c.ask("*ESE?") == "171");
    c.ask("SIM:FAUL:DEL 700"); c.clock.waited = 0;
    c.ask("*IDN?"); CHECK(c.clock.waited == 700);
    c.ask("SIM:FAUL:CLE"); c.ask("SIM:FAUL:DROP 1");
    Buffer b;
    CHECK(c.sim.execute("*IDN?", b) && !b.dropped);
    CHECK(!c.sim.execute("*IDN?", b) && b.dropped);
    c.sim.openSession();
    CHECK(c.sim.execute("*IDN?", b));
}

static void framing() {
    LineReader lines;
    std::string got;
    const auto take = [&](const char *l) { got += std::string(l) + "|"; return true; };
    const std::string in = "*IDN?\r\nRU";
    lines.feed(reinterpret_cast<const uint8_t *>(in.data()), in.size(), take);
    lines.feed(reinterpret_cast<const uint8_t *>("N\n"), 2, take);
    CHECK(got == "*IDN?\r|RUN|");
    const std::string big(3000, 'x');
    got.clear();
    lines.feed(reinterpret_cast<const uint8_t *>(big.data()), big.size(), take);
    lines.feed(reinterpret_cast<const uint8_t *>("\nOK\n"), 4, take);
    CHECK(got == "OK|");

    WebSocketReader ws;
    const uint8_t frame[] = {0x81, 0x85, 0x37, 0xfa, 0x21, 0x3d, 0x7f, 0x9f, 0x4d, 0x51, 0x58}; // RFC 6455, 5.7
    WebSocketReader::Event e = WebSocketReader::Event::None;
    for (uint8_t b : frame) e = ws.feed(b);
    CHECK(e == WebSocketReader::Event::Data && ws.payload() == "Hello");
    const uint8_t ping[] = {0x89, 0x80, 1, 2, 3, 4}, unmasked[] = {0x81, 0x05};
    for (uint8_t b : ping) e = ws.feed(b);
    CHECK(e == WebSocketReader::Event::Ping && ws.payload().empty());
    for (uint8_t b : unmasked) e = ws.feed(b);
    CHECK(e == WebSocketReader::Event::Error);
    uint8_t h[10];
    CHECK(webSocketHeader(2, 100, h) == 2 && webSocketHeader(2, 300, h) == 4 && h[2] == 1 && h[3] == 44);
    CHECK(webSocketHeader(2, 70000, h) == 10 && h[7] == 1);
}

static void externalGenerator() {
    Client c(kZt702s);
    CHECK(c.ask("SIM:GEN?") == "INT");
    c.ask("SOUR:VOLT 1"); CHECK(c.error() == -241);
    c.ask("SIM:GEN EXT");
    CHECK(c.ask("SYST:CAP?").find(",GEN=AWG,") != std::string::npos);
    CHECK(c.ask("SYST:CAP?").find("MODEL=ZT702S,") == 0 && c.ask("OUTP?") == "1" && c.ask("SOUR:FUNC?") == "SIN");
    CHECK(c.ask("SOUR:LEV:LOW?") == "NAN" && c.error() == -241);
    c.ask("SIM:CHAN1:NOIS 0"); c.ask("SOUR:FREQ 2000");
    const auto meas = [&](unsigned item) {
        c.ask("WAV:SNAP");
        const auto all = split(c.ask("WAV:MEAS? REC"), ',');
        return item < all.size() ? std::atof(all[item].c_str()) : -1e9;
    };
    enum { FREQ = 0, VPP = 1, VRMS = 2, VAV = 4, VMIN = 5, VMAX = 6 };
    const double root = std::sqrt(2.0);
    NEAR(meas(VPP), 4, 0.1); NEAR(meas(VRMS), 2 / root, 0.05); NEAR(meas(FREQ), 2000, 20);
    c.ask("SOUR:VOLT 1"); c.ask("SOUR:VOLT:OFFS 1.5");
    NEAR(meas(VMAX), 2.5, 0.1); NEAR(meas(VMIN), 0.5, 0.1);
    c.ask("SOUR:VOLT 2"); CHECK(c.error() == -222); // 3.5 V in all
    c.ask("SOUR:VOLT:OFFS 0"); c.ask("SOUR:VOLT 2");
    c.ask("SOUR:FUNC RAMP"); CHECK(c.ask("SOUR:FUNC?") == "RAMP");
    for (const char *s : {"0", "20", "50", "100"}) {
        c.ask(std::string("SOUR:FUNC:RAMP:SYMM ") + s);
        NEAR(meas(VPP), 4, 0.1); NEAR(meas(VRMS), 2 / std::sqrt(3.0), 0.05); NEAR(meas(VAV), 0, 0.06);
    }
    c.ask("SOUR:FUNC TRAP"); c.ask("SOUR:TRAP:RISE 10"); c.ask("SOUR:TRAP:FALL 10"); c.ask("SOUR:TRAP:HIGH 60");
    NEAR(meas(VPP), 4, 0.1); NEAR(meas(VAV), 2 * 0.4, 0.06);
    c.ask("SOUR:TRAP:HIGH 81"); CHECK(c.error() == -222);
    c.ask("SOUR:FUNC TRI"); CHECK(c.error() == -241);
    c.ask("OUTP 0"); NEAR(meas(VPP), 0, 0.1);
    c.ask("*RST"); CHECK(c.ask("SIM:GEN?") == "EXT" && c.ask("OUTP?") == "1");
    c.ask("SIM:GEN INT"); c.ask("SIM:CHAN1:NOIS 0");
    CHECK(c.ask("SYST:CAP?").find(",GEN=PIN,") != std::string::npos);
    NEAR(meas(VMAX), 3, 0.1); NEAR(meas(VMIN), 0, 0.1);
    c.ask("SIM:CHAN1:SHAP HALF"); c.ask("SIM:CHAN1:AMPL 1"); c.ask("SIM:CHAN1:OFFS 1");
    NEAR(meas(VAV), 2 / 3.14159, 0.06); NEAR(meas(VPP), 2, 0.1);
    c.ask("SIM:CHAN1:SHAP POS"); NEAR(meas(VAV), 4 / 3.14159, 0.06); NEAR(meas(VPP), 2, 0.1);
    CHECK(c.error() == 0);
    for (const char *name : {"sine", "triangle", "ramp", "trapezoid", "own square", "sine"}) {
        c.sim.nextSignal();
        CHECK(std::string(c.sim.signalName()) == name);
        c.ask("SOUR:FREQ 2000");
        const bool own = std::string(name) == "own square"; // output off: the fixed 1 kHz reference
        NEAR(meas(VPP), own ? 3 : 4, 0.15); NEAR(meas(FREQ), own ? 1000 : 2000, 20);
    }
    Client b(kZt703s);
    b.ask("SOUR:FUNC TRAP"); CHECK(b.error() == -241);
    b.ask("SOUR:FUNC POS"); CHECK(b.ask("SOUR:FUNC?") == "POS" && b.error() == 0);
}

int main() {
    externalGenerator();
    text(); identity(); settings(); frames(); lease(); runAndHold(); measuring(); serialText(); multimeter(); faults(); framing();
    std::printf("%d checks, %d failures\n", checks, failures);
    return failures != 0;
}
