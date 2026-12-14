<div align="center">
  <img src="assets/sentinelnet-logo.png" alt="SentinelNet logo" width="620">
  <h1>SentinelNet</h1>
  <p><strong>IoT-Based Emergency Communication Network</strong></p>
  <p>
    A decentralized LoRa mesh network designed to carry messages between ESP32 nodes
    when conventional internet or cellular connectivity is unavailable.
  </p>
  <p>
    <a href="https://github.com/KotiVR/sentinelnet/issues">Report a Bug</a>
    ·
    <a href="https://github.com/KotiVR/sentinelnet/issues">Request a Feature</a>
    ·
    <a href="mailto:work.kotivr@gmail.com">Contact</a>
  </p>
  <p>
    <img src="https://img.shields.io/badge/Platform-ESP32-blue" alt="ESP32">
    <img src="https://img.shields.io/badge/Radio-433%20MHz%20LoRa-teal" alt="433 MHz LoRa">
    <img src="https://img.shields.io/badge/Status-In%20Development-orange" alt="In development">
    <img src="https://img.shields.io/badge/License-All%20Rights%20Reserved-lightgrey" alt="All Rights Reserved">
  </p>
</div>

---

> **Project status: In active development.** SentinelNet is functional on the current four-node hardware setup, but it is not a finished product. Additional features, further validation, power optimisation and a proper enclosure design are still planned. The hardware is currently a prototype.

## Table of Contents

- [About the Project](#about-the-project)
- [Current Capabilities](#current-capabilities)
- [Hardware](#hardware)
- [Repository Structure](#repository-structure)
- [Getting Started](#getting-started)
- [Wiring and Pin Configuration](#wiring-and-pin-configuration)
- [How It Works](#how-it-works)
- [Testing and Current Results](#testing-and-current-results)
- [Known Limitations and Ongoing Work](#known-limitations-and-ongoing-work)
- [Changelog](#changelog)
- [Contributors](#contributors)
- [Project Support](#project-support)
- [Contact](#contact)
- [License](#license)

## About the Project

SentinelNet is an **IoT-based emergency communication network** built around ESP32 microcontrollers and 433 MHz LoRa transceiver modules. It is intended to support short, text-based communication between nodes without depending on the internet, Wi-Fi or cellular infrastructure.

Nodes discover nearby peers and exchange network information. When a sender and destination cannot communicate directly, the network can forward messages through intermediate nodes. The firmware also includes message acknowledgements, retries, priority handling, duplicate suppression, route repair and store-and-forward behaviour to improve delivery reliability.

The project began with a software network simulation and progressed to a physical ESP32–LoRa implementation. The current repository focuses on the ESP32 firmware.

**SentinelNet is an experimental prototype, not a certified emergency service or a replacement for established emergency communication systems.**

<!-- Add project/hardware photographs here when ready. -->

## Current Capabilities

- **LoRa communication:** Peer-to-peer communication over 433 MHz SX1278 radio modules.
- **Automatic node discovery:** HELLO-based discovery and direct-neighbour liveness tracking.
- **Multi-hop forwarding:** Routes messages through intermediate nodes when the destination is not directly reachable.
- **Adaptive routing and repair:** Uses network topology information, route costs and alternate paths to recover from unusable links.
- **Priority-based messages:** SOS, HIGH and NORMAL priorities, with SOS receiving the highest priority.
- **Acknowledgements and retries:** Delivery and user-seen acknowledgement flows, with bounded retry behaviour.
- **Store-and-forward:** Retains messages when a destination is unavailable and attempts delivery when a suitable path or custodian becomes available.
- **Fragmentation and reassembly:** Supports larger logical messages split into smaller LoRa payloads.
- **Message integrity and authentication:** Authenticated packet handling using HMAC-SHA256-based authentication.
- **Duplicate and TTL protection:** Limits repeated processing and uncontrolled message propagation.
- **OLED interface:** Five-button interface for sending messages, viewing messages, browsing nodes and changing settings.
- **Node identity:** Technical node IDs with automatic or custom friendly names.
- **Status and alerts:** OLED status, LED and buzzer alerts, and battery monitoring.

## Hardware

The current prototype is based on the following components:

| Component | Purpose |
|---|---|
| ESP32 DevKit V1 (ESP-WROOM-32) | Main controller and network processing |
| SX1278 / Ra-02 LoRa module | 433 MHz wireless communication |
| LoRa antenna | Radio transmission and reception |
| SSD1306 I2C OLED | Local user interface |
| Five push buttons | PREV, NEXT, SELECT, BACK and SOS controls |
| Status LED and buzzer | Visual and audible alerts |
| 18650 Li-ion cell | Portable power source |
| TP4056 charging module | Battery charging |
| MT3608 boost converter | Power conversion |
| Schottky diodes and supporting components | Power-path arrangement |

The final power arrangement and enclosure are still being refined. Additional circuit details and photographs can be added as the hardware design is finalised.

## Repository Structure

```text
SentinelNet/
├── assets/
│   ├── sentinelnet-logo.png
│   └── sentinelnet-banner.png
├── SentinelNet_ESP32/
│   ├── SentinelNet_ESP32.ino
│   ├── Display.cpp
│   ├── Display.h
│   ├── Message.cpp
│   ├── Message.h
│   ├── Network.cpp
│   ├── Network.h
│   ├── Node.cpp
│   ├── Node.h
│   ├── Packet.cpp
│   ├── Packet.h
│   ├── Routing.cpp
│   ├── Routing.h
│   └── README.txt
├── README.md
└── LICENSE
```

The firmware ZIP supplied with this README contains the `SentinelNet_ESP32` sketch folder. Keep the sketch folder name and the main `.ino` filename aligned when opening it in Arduino IDE.

## Getting Started

### Requirements

- Arduino IDE
- ESP32 board support package installed in Arduino IDE
- ESP32 DevKit V1 or compatible ESP32 board
- SX1278 / Ra-02 433 MHz LoRa module
- SSD1306 I2C OLED display
- Five push buttons
- The supporting components listed in [Hardware](#hardware)

### Arduino libraries

The source includes the following external library header:

- `LoRa.h` — commonly provided by the Arduino LoRa library.

The remaining included headers are supplied by the project, the Arduino core, the ESP32 core or the toolchain (including `Arduino.h`, `Wire.h`, `Preferences.h` and ESP32 mbedTLS headers). Install the ESP32 board package and the LoRa library before compiling.

Library versions have not been pinned in this README. Verify the versions used by your own build environment before reporting a reproducible build.

### Installation

1. Download or clone this repository.
2. Open `SentinelNet_ESP32/SentinelNet_ESP32.ino` in Arduino IDE.
3. Install the required ESP32 board package and LoRa library.
4. Select the correct ESP32 board and serial port. The prototype has been used with **DOIT ESP32 DEVKIT V1**.
5. Check the wiring against the pin map below.
6. Compile and upload the same firmware to each node.
7. Open Serial Monitor to view startup and network diagnostics.

Each node derives its technical identity from its ESP32 eFuse MAC address. The same firmware can be flashed to multiple nodes; do not assign the same hard-coded technical node ID to every board.

> **Security note:** The packet-authentication key is configured manually in the firmware. Do not publish a real deployment key in a public repository. Before publishing, move the key into a private local configuration mechanism or replace it with a non-production example value.

## Wiring and Pin Configuration

### LoRa module (SX1278 / Ra-02)

| LoRa pin | ESP32 pin |
|---|---:|
| VCC | 3.3V |
| GND | GND |
| SCK | GPIO 18 |
| MISO | GPIO 19 |
| MOSI | GPIO 23 |
| NSS / CS | GPIO 5 |
| RESET | GPIO 14 |
| DIO0 | GPIO 26 |

**Radio frequency:** 433 MHz.

### OLED (SSD1306 I2C)

| OLED pin | ESP32 pin |
|---|---:|
| VCC | 3.3V |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |

The firmware expects the OLED at I2C address `0x3C`.

### Five-button interface

| Button | ESP32 pin |
|---|---:|
| PREV | GPIO 16 |
| NEXT | GPIO 17 |
| SELECT | GPIO 13 |
| BACK | GPIO 27 |
| SOS | GPIO 25 |

Buttons are active LOW and use the ESP32 internal pull-ups. Connect each button between its GPIO and GND. GPIO 16 and GPIO 17 are used as ordinary GPIO inputs in this firmware; do not use UART2 on those pins simultaneously.

### Other connections

| Component | ESP32 pin |
|---|---:|
| Status LED | GPIO 2 |
| Buzzer | GPIO 4 |
| Optional battery monitor | GPIO 34 |

The battery monitor uses a resistor divider from battery positive to GPIO 34, with the lower resistor connected to GND. **Never connect the battery positive terminal directly to GPIO 34.** Battery negative and ESP32 GND must share a common ground.

<!-- Add the final power schematic and wiring photographs here. -->

## How It Works

### 1. Discovery and topology

Nodes periodically transmit HELLO messages and maintain a view of live direct neighbours. Topology information is used to learn about destinations beyond direct radio range. The interface distinguishes **DIRECT** nodes (currently live direct RF neighbours) from **KNOWN** destinations learned through network information.

### 2. Routing and forwarding

When a message is sent, the node attempts to find a usable route. Intermediate nodes forward traffic toward the destination. If a route or next hop becomes unusable, the firmware can penalise or quarantine the failing link and select an alternate path.

### 3. Delivery and user-seen confirmation

Transport acknowledgements and the end-to-end SEEN acknowledgement flow serve different purposes. Transport ACKs support reliable packet/fragment transfer. SEEN_ACK and SEEN_CONFIRM support confirmation that the receiving user has seen the message.

### 4. Offline custody and store-and-forward

If the destination is offline, the sender can retain the message locally or transfer custody to a suitable reachable node based on recent topology information. When the destination becomes reachable again, the custodian can release the stored message for delivery. Message lifetime is based on the original message creation time; forwarding does not restart the expiry timer.

### 5. Fragmentation

The firmware supports logical messages up to **4096 bytes** and up to **128 authenticated fragments**. Unicast fragmentation uses stop-and-wait acknowledgement handling and a non-blocking **350 ms guard**. Broadcast fragmentation is best-effort and does not provide a single end-to-end acknowledgement because a broadcast has no single destination.

### 6. Message retention

Current firmware expiry settings:

| Priority | Retention |
|---|---:|
| NORMAL | 10 minutes |
| HIGH | 15 minutes |
| SOS | 5 minutes |

The firmware also supports a configurable local send delay for NORMAL, HIGH and broadcast traffic. SOS bypasses this delay.

## Testing and Current Results

The following physical tests have been reported as completed on the current prototype:

| Test | Reported result |
|---|---|
| Four ESP32 nodes operating together | Passed |
| Automatic node discovery | Passed |
| Direct node-to-node messaging | Passed |
| Multi-hop delivery through an intermediate node | Passed |
| ACK and SEEN acknowledgement behaviour | Passed |
| Offline destination retention and later delivery | Passed |
| Alternate route selection after a link/path failure | Passed |
| Fragmented message transmission and reassembly | Passed |
| OLED menus and five-button controls | Passed |
| Battery voltage and percentage display | Tested |

These results reflect the current prototype tests and are not a claim of formal certification, exhaustive field testing or guaranteed delivery under all radio conditions.

### Battery observation

In the current battery-powered prototype, the reported runtime is approximately **7 hours** on the tested 18650 setup. This is an observed result, not a guaranteed runtime. Consumption depends on battery condition, radio traffic, display use, node activity and power-conversion losses. Further power optimisation is still needed.

### Software-level validation

The development changelogs also record host-side compile/link checks and logic tests, including sanitizer-enabled checks for selected routing, acknowledgement, custody and message-integrity changes. These checks are separate from physical ESP32/LoRa testing and do not by themselves prove radio performance.

## Known Limitations and Ongoing Work

SentinelNet is still under active development. The current hardware and firmware demonstrate the core communication workflow, but the project is not complete.

Work still to be done includes:

- **Proper enclosure design:** Design and build a durable, practical enclosure for the ESP32, LoRa module, OLED, buttons, antenna and battery.
- **Power optimisation:** Reduce power consumption and improve battery runtime.
- **Additional firmware features:** Continue adding and refining capabilities as development progresses.
- **Extended field testing:** Test reliability, range, interference behaviour and recovery in more varied real-world environments.
- **Hardware refinement:** Finalise the power circuitry, wiring layout and physical assembly.
- **Documentation:** Add final circuit diagrams, photographs and setup details as the hardware design stabilises.

Features and implementation details may change as the project evolves.

## Changelog

This is a consolidated history based on the firmware's supplied development changelogs. It groups related updates rather than listing every intermediate build note.

### September 2026

- Improved message transport and fragmentation, including stop-and-wait handling, a non-blocking 350 ms fragment guard and recovery behaviour.
- Added and refined ACK, SEEN_ACK and SEEN_CONFIRM handling, including bounded retries and route-aware forwarding.
- Improved routing integrity, alternate-path selection and temporary link quarantine.
- Hardened custody handoff, route-prefix preservation, loop prevention and queue-full message preservation.
- Improved fragment reassembly behaviour under memory pressure.
- Added clearer Direct Nodes and Known Nodes network views with RSSI/SNR information.
- Improved OLED message viewing, navigation, recent sent/received history and status presentation.
- Added node identity and friendly-name handling, persistent settings and display/alert options.
- Improved battery monitoring and battery display styles.

### October 2026

- Refined neighbour discovery and direct/known node state.
- Improved known-offline destination retention and custody selection.
- Continued battery display, settings, OLED contrast and interface refinements.
- Added build-verification notes for selected UI, battery, routing, expiry and network-monitor changes.

> The changelog is a summary of the supplied development records, not a promise that every intermediate change is present as a separate release. The firmware source in this repository is the reference for the current implementation.

## Contributors

| Name | Profile | Contribution |
|---|---|---|
| K Koti Venkateswar Reddy | [GitHub](https://github.com/KotiVR) | Project Lead, Firmware Developer & Hardware Testing |
| K Jaswanth | [LinkedIn](https://www.linkedin.com/in/jaswanthkotha-kotha-75ba06389/) | Hardware & Circuit Integration |
| K V P Yaswanth Reddy | [LinkedIn](https://www.linkedin.com/in/kvp-yaswanth-reddy-7a121538a/) | Hardware Integration & System Integration |

## Project Support

Thanks to the other team members **T Sai Ram, Lakki Reddy Mahesh, P Lokesh** who invested their time and supported the project during its development.

## Contact

**K Koti Venkateswar Reddy**

- Email: [work.kotivr@gmail.com](mailto:work.kotivr@gmail.com)
- GitHub: [KotiVR](https://github.com/KotiVR)
- Issues and feature requests: [GitHub Issues](https://github.com/KotiVR/sentinelnet/issues)

## License

**All rights reserved.** This project is not released under an open-source license. No permission is granted to copy, modify, redistribute, sublicense, or use the project to create derivative works without prior written permission from the copyright holder(s), except where applicable law permits otherwise. See [`LICENSE`](LICENSE) for the full notice.

For permission requests, contact [work.kotivr@gmail.com](mailto:work.kotivr@gmail.com).
