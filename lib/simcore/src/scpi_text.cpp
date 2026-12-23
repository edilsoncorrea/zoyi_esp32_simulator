#include "scpi_text.hpp"
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace sim {
namespace {

bool wordIs(const char *word, size_t size, const char *pattern, size_t patternSize) {
    size_t shortSize = 0;
    while (shortSize < patternSize && !std::islower((unsigned char)pattern[shortSize])) ++shortSize;
    if (size != shortSize && size != patternSize) return false;
    for (size_t i = 0; i < size; ++i)
        if (std::toupper((unsigned char)word[i]) != std::toupper((unsigned char)pattern[i])) return false;
    return true;
}

} // namespace

bool headerIs(const char *h, const char *p, unsigned *number) {
    if (*h == ':') ++h;
    for (;;) {
        const size_t hs = std::strcspn(h, ":"), ps = std::strcspn(p, ":");
        size_t word = hs, pattern = ps;
        if (ps && p[ps - 1] == '#') {
            if (!hs || !std::isdigit((unsigned char)h[hs - 1])) return false;
            if (number) *number = unsigned(h[hs - 1] - '0');
            --word;
            --pattern;
        }
        if (!wordIs(h, word, p, pattern)) return false;
        h += hs;
        p += ps;
        if (!*h || !*p) return !*h && !*p;
        ++h;
        ++p;
    }
}

bool parseNumber(const char *text, double &value) {
    while (std::isspace((unsigned char)*text)) ++text;
    if (!std::strchr("+-.0123456789", *text) || !*text) return false; // no "nan" or "inf"
    char *end = nullptr;
    const double v = std::strtod(text, &end);
    if (end == text || !std::isfinite(v)) return false;
    while (std::isspace((unsigned char)*end)) ++end;
    double factor = 1;
    static const char *const units[] = {"V", "s", "Hz", "A", "Ohm", "%"};
    const auto isUnit = [&](const char *t) {
        if (!*t) return true;
        for (const char *u : units) {
            size_t i = 0;
            while (t[i] && std::toupper((unsigned char)t[i]) == std::toupper((unsigned char)u[i])) ++i;
            if (!t[i] && !u[i]) return true;
        }
        return false;
    };
    if (!isUnit(end)) {
        switch (*end) {
        case 'n': factor = 1e-9; break;
        case 'u': factor = 1e-6; break;
        case 'm': factor = 1e-3; break;
        case 'k': case 'K': factor = 1e3; break;
        case 'M': factor = 1e6; break;
        default: return false;
        }
        if (!isUnit(++end)) return false;
    }
    value = v * factor;
    return true;
}

bool parseBool(const char *t, bool &value) {
    if (headerIs(t, "ON") || !std::strcmp(t, "1")) { value = true; return true; }
    if (headerIs(t, "OFF") || !std::strcmp(t, "0")) { value = false; return true; }
    return false;
}

std::string formatNumber(double value) {
    if (!std::isfinite(value)) return "NAN";
    char text[32];
    std::snprintf(text, sizeof text, "%.9g", value == 0 ? 0.0 : value);
    return text;
}

} // namespace sim
