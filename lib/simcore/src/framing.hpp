#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

namespace sim {

// Splits received bytes into command lines. Lines over the limit are dropped whole.
class LineReader {
public:
    static constexpr size_t kLimit = 1024;
    // Calls take(const char *line) for each complete line; stops when it returns false.
    template <class F> bool feed(const uint8_t *data, size_t size, F &&take) {
        for (size_t i = 0; i < size; ++i) {
            if (data[i] == '\n') {
                const bool good = !skipping_;
                std::string line;
                line.swap(line_);
                skipping_ = false;
                if (good && !take(line.c_str())) return false;
            } else if (line_.size() < kLimit) line_ += char(data[i]);
            else skipping_ = true;
        }
        return true;
    }
    void clear() { line_.clear(); skipping_ = false; }

private:
    std::string line_;
    bool skipping_ = false;
};

// Client-to-server WebSocket frames (RFC 6455), read one byte at a time.
class WebSocketReader {
public:
    static constexpr uint64_t kLimit = 1024;
    enum class Event { None, Data, Ping, Close, Error };
    Event feed(uint8_t byte);
    const std::string &payload() const { return payload_; } // valid after Data and Ping

private:
    uint8_t opcode_ = 0, mask_[4] = {};
    unsigned step_ = 0, lengthBytes_ = 0;
    uint64_t length_ = 0;
    std::string payload_;
};

// Header of an unmasked server frame; returns its size (up to 10).
size_t webSocketHeader(uint8_t opcode, size_t length, uint8_t (&out)[10]);

} // namespace sim
