# Tesla LilyGO T-2CAN garage door controller

Passive CAN logger for a Tesla Model 3 (2026 Highland). Tilting the right scroll wheel left/right opens/closes the left/right garage door through a Shelly Plus Uni per door
(Wi-Fi, HTTP RPC `Switch.Set` on output 1, pulse length from the Shelly's auto-off).
Door IPs are in `src/main.cpp` (`DOORS`);

## Hardware

- LilyGO T-2CAN, standard version (H784, MCP2515). Only the **ESP32-S3 TWAI port** is used
  (TX GPIO7, RX GPIO6). It runs in listen-only mode.
- It was hard to find a specialized harness so I went with individual wires between the Port B CAN-H, CAN-L and CAN-GND screw terminals of the board and the pins of the socket where the S3XY Commander is connected to (a tesla specific socket called [X179](https://service.tesla.com/docs/Model3/ElectricalReference/prog-233/connector/x179/))
  - In this socket are three different CAN pairs, the pair in the corner of the GND pin is the correct one (the vehicle CAN, where steering wheel inputs can be read)
- Both CAN ports of the board have a fixed 120 Ω terminator (RZ1/RZ2). The car's bus is already
  terminated at both ends, so a third terminator brings it from 60 Ω down to about 40 Ω. It is strongly recommended to remove / solder away this additional resistor

## Build / flash / monitor

Prerequisite: `pipx install platformio`, and `include/secrets.h` with the Wi-Fi
credentials (copy `include/secrets.example.h`).

```sh
pio run -t upload           # board shows up as "Espressif USB JTAG serial debug unit"
pio device monitor          # type commands + Enter
pio device monitor -f log2file   # same, also writes the session to a log file
```

If the upload fails with "Could not open /dev/ttyACM…", your user lacks serial access:
`sudo usermod -aG dialout $USER`, then log out and back in.

## Finding the button

1. Car awake, laptop on the board's USB port, `pio device monitor`.
2. Stats (default) should show a few thousand fr/s, state `running` and no `bus_err`.
   `bus_err` climbing while fr/s stays 0 points to a wrong bitrate (`b 500` is the default) or wiring.
3. `l 15` learns the background for 15 s. Don't touch anything while it runs.
   Counters, checksums, sensor values etc. are masked out.
4. Press / scroll the right wheel. Only frames with changed non-noise bits are printed:
   `  123.456  3C2 [8] 00 00 2A* 00 ...  b2:0C->2A` (`*` marks changed bytes, `NEW` an ID first seen).
5. Narrow down with `f 3c2` and repeat each gesture a few times.

`d` dumps every frame in candump log format (`(sec.usec) can0 ID#DATA`), which can be
loaded into SavvyCAN or decoded with the joshwardell/model3dbc DBC. `h` lists all commands.

### Result (Model 3 Highland 2026, Vehicle CAN)

The right scroll wheel's tilts are in `0x3C2` frames whose byte 0 is `0x29` (the message is
multiplexed; frames with another byte 0 carry other switches). Byte 1 holds 2-bit fields,
`01` = released, `10` = pressed:

| Gesture | Byte 1 | Bits |
|---|---|---|
| idle | `55` | — |
| tilt left | `56` | 0–1 = `10` |
| tilt right | `59` | 2–3 = `10` |

A press lasts ~0.3 s (about 3 frames).

The stats line shows the board's Wi-Fi IP (or `down`). Each tilt logs `# left door: trigger`
followed by the Shelly's HTTP status; `t l` / `t r` triggers a door from the serial console.

## TODO

- **Wi-Fi antenna:** the ESP32-S3-WROOM-1U has no on-board antenna, only a u.FL socket.
  Without one the board gets about −97 dBm inside the car, so some door requests need a retry.
  Fit a 2.4 GHz u.FL antenna, placed away from metal (e.g. near the windshield), and aim for −70 dBm or better.
- **Bluetooth in addition to Wi-Fi:** To increase the chance of requests coming through

## License

All files in this repository are licensed under the [Mozilla Public License 2.0](LICENSE)
(https://mozilla.org/MPL/2.0/).
