# zoyi_esp32_simulator

**English** | [Português](README.pt-BR.md)

An ESP32-C3 that answers like a ZOYI ZT-702S or ZT-703S scope meter running the
[OpenOSC](https://github.com/bve/OpenOSC) firmware, for developing and testing apps without the instrument. The board stands
alone, connected only to USB: **do not wire it to the multimeter**.

Independent project, not affiliated with ZOYI or OpenOSC. The protocol follows OpenOSC's documentation and behavior; the
code is its own.

## Why it exists

To develop and test apps that talk to OpenOSC **without needing the meter, and without putting one at risk**. The phone or
computer connects to the board over a real radio, so you can test what a PC-only simulator does not show: pairing with a
PIN, Bluetooth speed, dropped connections and reconnection. The signals are known and repeatable, and faults (delay,
silence, a truncated block, a dropped connection) are triggered by command. It was created for
[zoyi_android_gui](https://github.com/edilsoncorrea/zoyi_android_gui), but it serves any SCPI client.

It is not an oscilloscope, it measures nothing, and it does not replace testing on the real instrument.

> **Status:** the core passes its tests on a PC and both models compile. The 702S has been tested on an ESP32-C3 over Wi-Fi
> (about 14 frames per second) and Bluetooth (about 9), the latter also with `zoyi_gui` 0.1.31 on Windows. The 703S has
> been tested with the core running on a PC, over TCP, with `zoyi_android_gui` code and with `zoyi_gui`; on a board it has only
> been compiled.

## Building and flashing

One PlatformIO environment per instrument:

```
pio run -e c3_zt702s -t upload -t monitor
pio run -e c3_zt703s -t upload -t monitor
```

The USB console shows the network name, the password, the address and the Bluetooth PIN. The password and the PIN are drawn
at random on the first start and stored on the board.

Core tests on a PC, without a board (needs a GCC on the PATH):

```
pio run -e native -t exec
```

Board test over the network (needs only Python):

```
python test/link_test.py <address>
```

## Connecting

| | |
| --- | --- |
| Its own network | `OpenOSC-SIM-xxxx`, address `192.168.4.1` |
| Home network | Copy `include/secrets.example.h` to `include/secrets.h` (ignored by Git) and fill it in |
| WebSocket | `ws://<address>:5026/scpi` |
| TCP | `<address>:5025` |
| Bluetooth LE | `OpenOSC-SIM-xxxx`, Nordic UART Service, with a PIN |

### Wi-Fi or Bluetooth, one at a time

The C3 has a single radio. With Bluetooth on, Wi-Fi on the board tested lost most of its packets, so only one of them
runs. It starts with Wi-Fi; to change that:

- at build time: `#define SIM_RADIO Bluetooth` in `include/secrets.h`;
- with the board running: `SIM:RADIO BLE` or `SIM:RADIO WIFI`. It restarts and keeps the choice until it is next flashed.

### External generator

The ZT702S generator makes only a square wave, and the simulator respects that. To test other shapes there is a simulated
external generator, connected to the CH1 input. Each press of the **BOOT** button (GPIO9 to GND), with the board running,
moves on to the next signal without dropping the connection:

the meter's square → sine → triangle → ramp → trapezoid → the meter's square

With the external generator on (also with `SIM:GEN EXT`), the simulator reports `GEN=AWG`, and `zoyi_gui` shows shape,
amplitude and offset in volts on its generator page. It reads this only when connecting: use *Disconnect* and *Connect*
once. `SIM:GEN INT` turns it off. The board remembers whether the external generator was on and starts again from the sine.

There is **one session at a time**: a second one is refused (HTTP 409 on the WebSocket). Web pages are refused (403). The
name `openosc.local` is not announced yet.

## What is simulated

| | ZT-702S | ZT-703S |
| --- | --- | --- |
| Inputs | 1 | 2 |
| Generator | 3 V square | Several shapes, adjustable level |
| Record | up to 524,288 points | up to 524,288 points, shared between the inputs |

- **Oscilloscope:** scales, position, coupling, edge trigger, Auto/Normal/Single, Roll, Auto Setup, measurements and the
  `WAV:FRAM?`, `VIEW?`, `ENV?`, `PRE?`, `DATA?` and `MEAS?` queries. Waveforms are computed while being sent; the same
  capture always returns the same points.
- **Multimeter:** 13 functions, ranges, HOLD, REL, statistics and frequency.
- **Generator:** connected to input 1. When it is off, the input gets the 1 kHz reference.

**Not yet:** FFT, Bode, the meter's own decoder, calibration, menus and screen capture. `SYST:CAP?` does not announce them.
The other trigger types are accepted but behave as edge.

**Approximate:** sample rate, multimeter ranges, the reading's health code and the speed of the instrument. Do not use the
simulator to judge accuracy or performance.

## Simulator-only commands

| Command | Effect |
| --- | --- |
| `SIM:INFO?` | Identifies the simulator |
| `SIM:RADIO WIFI`, `SIM:RADIO BLE` | Switches the radio and restarts the board |
| `SIM:GEN EXT`, `SIM:GEN INT` | Turns the external generator on or off |
| `SIM:CHAN<n>:SHAP` | `GEN`, `SIN`, `SQU`, `TRI`, `RAMP`, `HALF`, `POS`, `TRAP`, `UART`, `CRSF`, `SBUS`, `DSH` (DShot), `MAVL` (MAVLink) or `DC` |
| `SIM:CHAN<n>:FREQ`, `AMPL`, `OFFS`, `DUTY`, `NOIS`, `BAUD` | Adjust the signal (amplitude and noise in peak volts) |
| `SIM:DMM:VAL <v>`, `SIM:DMM:OVER ON` | Fix the reading or force `OL` |
| `SIM:FAUL:DEL <ms>` | Delays every answer |
| `SIM:FAUL:SIL <n>` | Leaves the next `n` queries unanswered |
| `SIM:FAUL:TRUN <n>` | Cuts the next `n` blocks in half |
| `SIM:FAUL:DROP <n>` | Drops the connection after `n` commands |
| `SIM:FAUL:CLE` | Cancels the faults |

The `UART` signal sends `ZOYI SIM\r\n` in 8N1, at 9600 bit/s unless changed. `CRSF` (420 kbit/s) and `SBUS` (100 kbit/s,
inverted) carry 16 channels, the first four at 1000, 1500, 2000 and 1250 µs. `DSH` sends throttle 1046 at 300 kbit/s, and
`MAVL` a HEARTBEAT at 57600 bit/s. `SIM:CHAN<n>:BAUD` changes the rate of all of them.

## Layout

- `lib/simcore`: the simulation, with nothing from the ESP32. The differences between the models are in `profile.hpp`.
- `src`: Wi-Fi, Bluetooth and the single session.
- `test/core_test.cpp`: a client that sends commands and decodes the answers.

MIT license.
