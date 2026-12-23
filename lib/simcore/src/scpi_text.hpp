#pragma once
#include <cstddef>
#include <string>

namespace sim {

// Matches a header against a pattern such as "TIMebase:SCALe": the capitals are
// the short form, the whole word the long one, case is ignored and '#' stands
// for a channel number (written to `number`). A leading ':' is accepted.
bool headerIs(const char *header, const char *pattern, unsigned *number = nullptr);

// Number with an optional prefix and unit: 500mV, 1kHz, 2e-3, 10us. All of the text must be used.
bool parseNumber(const char *text, double &value);
bool parseBool(const char *text, bool &value);

std::string formatNumber(double value); // NAN when not finite

} // namespace sim
