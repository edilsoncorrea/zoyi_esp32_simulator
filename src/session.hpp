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

enum class Radio : uint8_t { Wifi, Bluetooth };
Radio radio(); // the one to start: the build's choice, or SIM:RADio since this firmware was written

// Runs one line. SIM:RADio WIFI|BLE is handled here: it is kept, and the board restarts with it.
bool execute(const char *line, sim::Sink &sink);

// Passes to the next signal of the simulator, at the next command or connection. The link
// stays: zoyi_gui sometimes hung when the board closed it.
void nextSignal();
void restoreGenerator(); // the choice kept from the last time; call it before any session

bool claim(const char *who); // false: another client has it
void release();

} // namespace session
