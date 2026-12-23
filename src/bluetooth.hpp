#pragma once
#include <cstdint>
#include <string>
namespace bluetooth {
// SCPI over the Nordic UART Service. Pairing asks for the six-digit PIN.
void start(const std::string &name, uint32_t pin);
}
