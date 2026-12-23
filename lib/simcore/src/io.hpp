#pragma once
#include <cstddef>
#include <cstdint>

namespace sim {

// Where replies go. write() blocks while the link is busy and returns false once it is gone.
struct Sink {
    virtual ~Sink() = default;
    virtual bool write(const void *data, size_t size) = 0;
    virtual void drop() {}          // simulated fault: cut the link
};

// Time. wait() returns false when the client went away meanwhile.
struct Clock {
    virtual ~Clock() = default;
    virtual uint64_t ms() = 0;
    virtual bool wait(uint32_t ms) = 0;
};

} // namespace sim
