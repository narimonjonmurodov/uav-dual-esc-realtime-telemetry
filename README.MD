<div align="center">

# Hobbywing HV 260A SBEC Dual-ESC Atomic Telemetry Bridge

A zero-loss, real-time onboard UAV telemetry pipeline engineered to capture, validate, log, and stream high-frequency propulsion telemetry from dual **Hobbywing Platinum HV 260A SBEC** Electronic Speed Controllers (ESCs) through an **ArduPilot (CubeBlack)** flight controller to an **NVIDIA Jetson AGX Orin** companion computer.


*Engineered by Murodov Narimonjon Muxtorovich*

[![ArduPilot](https://img.shields.io/badge/ArduPilot-Lua%20Scripting-blue.svg)](https://ardupilot.org/)
[![MAVLink](https://img.shields.io/badge/MAVLink-v2.0%20TUNNEL%20(ID%20385)-green.svg)](https://mavlink.io/)
[![Platform](https://img.shields.io/badge/Companion-NVIDIA%20Jetson%20AGX%20Orin-76B900.svg)](https://developer.nvidia.com/embedded/jetson-agx-orin)
[![Hardware](https://img.shields.io/badge/ESC-Hobbywing%20Platinum%20HV%20260A%20SBEC-orange.svg)](https://www.hobbywing.com/)

</div>

---

## 🎯 The Problem It Solves

Standard UAV ESC telemetry pipelines suffer from three critical engineering limitations when running high-power propulsion systems like the **Hobbywing Platinum HV 260A SBEC**:

1. **Telemetry Field Truncation:** Standard MAVLink messages (`ESC_TELEMETRY_1_TO_4`) only expose basic metrics (RPM, voltage, current, temperature) while discarding vital Hobbywing diagnostic fields such as **ESC Serial Number, Throttle Input %, Actual Throttle Output %, Motor Run State, Fault Status Flags, and Raw CRC**.
2. **Cross-Parameter Time Skew:** Splitting ESC parameters across multiple independent MAVLink messages causes asynchronous arrival on the companion computer, corrupting time-correlated power and efficiency calculations (`Voltage × Current` vs. `RPM` and `Throttle`).
3. **Silent Packet Corruption & Burst Drops:** High-current EMI noise on serial lines can corrupt telemetry frames, while fixed-rate polling timers drop frames during rapid `50 Hz` throttle transients.

**This system eliminates all three issues** by performing 4-stage hardware-level validation on the flight controller and encapsulating all **12 ESC telemetry fields** into a single **19-byte atomic MAVLink 2.0 `TUNNEL` (ID `385`)** packet per valid frame—guaranteeing **0 ms intra-frame parameter skew**, **zero healthy packet loss**, and **11–16 ms end-to-end latency**.

---

## 🏗️ System Architecture

```text
┌─────────────────────────────┐      UART (115200 bps)      ┌──────────────────────────────────────────┐
│  Hobbywing Platinum HV      │ ──────────────────────────► │  CubeBlack Flight Controller (ArduPilot) │
│  260A SBEC (ESC 1 & ESC 2)  │   32-Byte Proprietary Frame │  • 200 Hz (5 ms) Bounded UART Poll       │
└─────────────────────────────┘   (up to 50 Hz per ESC)     │  • 4-Stage Validation & CRC-16/MODBUS    │
                                                            │  • Onboard SD DataFlash Log ('HW26')     │
                                                            │  • Atomic 19B MAVLink TUNNEL (ID 385)    │
                                                            └────────────────────┬─────────────────────┘
                                                                                 │
                                                                    TELEM2 (/dev/ttyTHS1)
                                                                      MAVLink v2.0 Wire
                                                                                 │
                                                                                 ▼
┌─────────────────────────────┐      UDP JSON Stream        ┌──────────────────────────────────────────┐
│  Ground Control Station     │ ◄────────────────────────── │  NVIDIA Jetson AGX Orin                  │
│  & ESC Telemetry Analyzer   │   Event-Driven + Seq ID     │  • Non-Blocking Full-Drain RX Loop       │
└─────────────────────────────┘   (0 ms Hold Latency)       │  • Double CRC-16 Integrity Verification  │
                                                            │  • Real-Time mAh Energy Integration      │
                                                            │  • 0 / 1 / 2 ESC Auto-Discovery & Watchdog│
                                                            └──────────────────────────────────────────┘
```

---

## ✨ Key Features

* **Exact Hardware Support:** Tailored specifically for the **Hobbywing Platinum HV 260A SBEC** 32-byte serial telemetry protocol (`0xFE 0x01` header, `0x00 0x03` function code, `10 × 0xFF` padding, Little-Endian `CRC-16/MODBUS`).
* **Atomic Zero-Skew Framing:** Packs `esc_id`, `serial`, `voltage`, `current`, `rpm`, `temp`, `status`, `thr_in`, `thr_out`, `motor_on`, `reserved`, and `crc16` (`<BIHHHBBBBBBH`) into a single MAVLink `TUNNEL` message so every value in a JSON frame originates from the exact same millisecond and ESC packet.
* **Dual-Layer Corruption Rejection:**
  * *Layer 1 (Flight Controller):* Drops malformed headers, invalid padding bytes, and `CRC-16/MODBUS` mismatches before transmission.
  * *Layer 2 (Jetson Companion):* Rejects any UART electrical noise via MAVLink v2.0 `CRC-16` validation (`BAD_DATA` filtering).
* **Event-Driven Zero-Loss Streaming:** Replaces fixed-rate decimation with immediate event-driven UDP forwarding and monotonic sequence numbers (`seq`), preserving 100% of healthy frames at any ESC output rate (`2.5 Hz` idle up to `100 Hz` combined dual-ESC bursts).
* **Flight-Controller Black-Box Logging:** Simultaneously writes all 13 verified fields at full raw rate to the ArduPilot SD card DataFlash log (`HW26` message) and feeds ArduPilot's internal `esc_telem` backend.
* **Plug-and-Play Fault Tolerance:** Automatically handles `0`, `1`, or `2` connected ESCs, survives mid-flight FC power cycles without restarting, zeros stale readings after a `1.5 s` link timeout, and emits `1 Hz` keepalive heartbeats when idle.

---

## 📦 Repository Structure

| File | Target Platform | Description |
| :--- | :--- | :--- |
| `Hobbywing_HV260A_Dual.lua` | CubeBlack (ArduPilot) | Real-time Lua serial driver, CRC-16/MODBUS validator, DataFlash (`HW26`) logger, and atomic MAVLink `TUNNEL` sender. |
| `esc_forwarder.py` | Jetson AGX Orin | Burst-safe, non-blocking `pymavlink` receiver, `mAh` integrator, and event-driven UDP JSON streamer. |

---

## ⚙️ Installation & Configuration

### 1. Flight Controller Setup (ArduPilot / CubeBlack)

1. Copy `Hobbywing_HV260A_Dual.lua` to your flight controller's SD card under `/APM/scripts/`.
2. Configure the serial ports and driver parameters via MAVProxy or Mission Planner:

```text
param set SCR_ENABLE 1
param set SERIAL1_PROTOCOL 28        # Scripting protocol for ESC 1
param set SERIAL1_BAUD 115           # 115200 bps
param set SERIAL4_PROTOCOL 28        # Scripting protocol for ESC 2 (if dual-ESC)
param set SERIAL4_BAUD 115           # 115200 bps
param set SERIAL2_PROTOCOL 2         # MAVLink 2 on TELEM2 -> Jetson
param set SERIAL2_BAUD 115           # 115200 bps (or 921 for 921600 bps)
param set SR2_EXTRA3 0               # Disable redundant standard ESC telemetry
```

3. Reboot the flight controller and verify the custom `ESC_HW_*` parameter table:

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `ESC_HW_ENABLE` | `1` | `1` = Enable driver, `0` = Disable |
| `ESC_HW_POLES` | `14` | Motor magnetic pole count (`14` poles $\rightarrow$ $\text{eRPM} / 7$) |
| `ESC_HW_OFS` | `0` | Starting ArduPilot ESC index (`0` = Motor 1 & Motor 2) |
| `ESC_HW_LOG` | `1` | `1` = Record all valid frames to SD DataFlash (`HW26`) |
| `ESC_HW_GCS_MS` | `0` | GCS console debug print interval in ms (`0` = silent) |
| `ESC_HW_CRC` | `1` | `1` = Enforce strict `CRC-16/MODBUS` check |
| `ESC_HW_TX_MS` | `0` | Min interval ms between `TUNNEL` packets (`0` = immediate zero-loss) |
| `ESC_HW_CHAN` | `1` | MAVLink channel for `TELEM2` (`1` if `SERIAL1` is ESC; `2` if `SERIAL1` is MAVLink) |

---

### 2. Companion Computer Setup (NVIDIA Jetson AGX Orin)

1. Install `pymavlink`:
   ```bash
   pip3 install pymavlink
   ```
2. Run the forwarder directly on `/dev/ttyTHS1` (or via `udpin:127.0.0.1:14551` if splitting MAVLink with `mavproxy.py`):
   ```bash
   # Production mode
   python3 esc_forwarder.py --port /dev/ttyTHS1 --baud 115200

   # Live terminal diagnostics
   python3 esc_forwarder.py --port /dev/ttyTHS1 --baud 115200 --debug
   ```

---

## 📡 Output Telemetry Schema (JSON over UDP)

Each validated ESC frame emits an immediate, self-contained JSON payload:

```json
{
  "seq": 1042,
  "timestamp": 1735689612.481,
  "trigger_esc": 1,
  "active_escs": 2,
  "esc1": {
    "connected": true,
    "serial": "305C1706",
    "rpm": 14850,
    "voltage": 50.4,
    "current": 42.6,
    "temp": 46,
    "total_mah": 612.4,
    "status": 0,
    "thr_in": 65,
    "thr_out": 65,
    "motor_on": 1,
    "rsv": 0,
    "crc16": 41928,
    "frames_ok": 521
  },
  "esc2": {
    "connected": true,
    "serial": "305C1709",
    "rpm": 14820,
    "voltage": 50.4,
    "current": 42.1,
    "temp": 45,
    "total_mah": 608.9,
    "status": 0,
    "thr_in": 65,
    "thr_out": 65,
    "motor_on": 1,
    "rsv": 0,
    "crc16": 19304,
    "frames_ok": 521
  }
}
```

---

## 🔗 Ground Station Visualization & Post-Flight Analysis

This UAV onboard telemetry bridge is designed to pair seamlessly with the Ground Control Station monitoring and post-flight analysis suite:

👉 **[ESC Telemetry Analyzer (`narimonjonmurodov/esc-telemetry-analyzer`)](https://github.com/narimonjonmurodov/esc-telemetry-analyzer)** — Real-time GCS dashboard, multi-ESC comparison plots, sequence loss monitoring, and flight-log diagnostics built to consume this exact UDP JSON stream and `HW26` DataFlash schema.
