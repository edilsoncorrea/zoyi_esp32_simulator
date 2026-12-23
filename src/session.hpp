#pragma once
#include "simulator.hpp"
#include <atomic>

// The instrument has one wireless SCPI session, shared by TCP, WebSocket and Bluetooth.
namespace session {

// Time for the simulator. A wait ends early when the connected client is gone.
class Clock : public sim::Clock {
public:
    uint64_t ms() override;
    bool wait(uint32_t ms) override;
    void watch(bool (*connected)(void *), void *context) { context_ = context; connected_ = connected; }

private:
    bool (*connected_)(void *) = nullptr;
    void *context_ = nullptr;
};

extern Clock clock;
sim::Simulator &simulator();

bool claim(const char *who); // false: another client has it
void release();

} // namespace session
