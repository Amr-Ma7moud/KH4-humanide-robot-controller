# Phase 1: Research & Architecture Specification — KHR-4HV Python Robotics Control Framework

> **Epistemic Tagging Legend**
> Throughout this document, technical claims are explicitly tagged:
> - **[VERIFIED]**: Confirmed directly from source code (`iory/rcb4`, Kondo official `Rcb4BaseLib.py`), datasheet/manual references, or hardware measurements documented in those sources.
> - **[ASSUMED]**: Reasonable engineering assumption derived from community conventions or standard KHR-3HV configurations; requires confirmation on the target hardware.
> - **[UNKNOWN]**: Not publicly documented or cannot be determined without physical inspection of the user's robot.

---

## 1. Hardware Architecture Explanation

### 1.1 Robot Identity: KHR-3HV (`KH4` project nickname)
- **[VERIFIED]** Kondo Kagaku's official humanoid series consists of KHR-1HV, KHR-2HV, and **KHR-3HV**; there is **no official Kondo product named "KHR-4HV"**.
- **[VERIFIED]** The **RCB-4HV** is the controller board introduced with the KHR-3HV generation.
- **[VERIFIED (User Confirmed)]** The target physical robot is a **Kondo KHR-3HV** humanoid robot using the **RCB-4HV** controller board. Software-wise, communication and servo control use the standard RCB-4HV and ICS protocols.

### 1.2 System Topology

```text
+-------------------------------------------------------------------+
| Host PC (Linux: Arch / Ubuntu  |  Windows 10 / 11)                |
|   Python >= 3.11 + khr4 framework + PySerial                      |
+-------------------------------------------------------------------+
                 |  USB (Virtual COM: /dev/ttyUSB* or COMx)
                 v
+-------------------------------------------------------------------+
| Kondo Dual USB Adapter HS (FTDI, VID=0x165C, PID=0x0008 / 0x0007) |
|   Must be in Serial Mode (not ICS direct mode)                    |
+-------------------------------------------------------------------+
                 |  UART TTL 5V (8E1: 8 data, Even parity, 1 stop)
                 v
+-------------------------------------------------------------------+
| RCB-4HV Controller Board (6-12V, 45x35x13mm, 12g)                 |
|   - COM Port (PC link: 115,200 / 625,000 / 1,250,000 bps)         |
|   - EEPROM (compiled HTH4 motions & startup config)               |
|   - RAM (config, 11x ADC, PIO, 35x servo records, ICS relay buf)  |
|   - 8x SIO ports (2 bus systems: SIO1-4 and SIO5-8)               |
|   - 10x external AD analog inputs (AD1-AD10) + AD0 battery sense  |
|   - 10x PIO digital I/O ports (0/5V, 1kohm series resistor)       |
+-------------------------------------------------------------------+
        |                            |                        |
        v (ICS 3.0/3.5/3.6)          v (Analog 0-5V)          v (Digital)
  Daisy-chained Servos         AD0: Battery Voltage      PIO 1-10
  (up to 35 ICS slots,         AD1-10: KRG-4 Gyro,
   e.g., KRS-2552RHV)          Analog Accel, etc.
```

### 1.3 Confirmed Hardware Specs
- **KHR-3HV baseline** **[VERIFIED]**: 17 DOF standard (expandable to 22 DOF); KRS-2552RHV servos (ICS 3.0/3.5, 9–12V HV, ~14.0 kg·cm @ 11.1V); ROBO Power Cell F3-850 Li-Fe (9.9V).
- **RCB-4HV board** **[VERIFIED]**: Up to 35 serial servos across 8 SIO ports (2 systems); 11 ADC channels (AD0 internal battery + AD1–AD10 external); 10 PIO ports; 1 COM port; EEPROM storage for HeartToHeart4 (HTH4) projects.
- **Board internals** **[UNKNOWN]**: Exact microcontroller/processor part number and total internal RAM/EEPROM capacity are proprietary/undisclosed by Kondo.

---

## 2. RCB-4HV & ICS Communication Protocol Overview

### 2.1 Host ↔ RCB-4HV Serial Parameters
| Parameter | Value | Status |
|---|---|---|
| Power-on / erased default baud | `115,200` bps | **[VERIFIED]** |
| Recommended working baud | `625,000` bps | **[VERIFIED]** (0/1024 read errors measured on RCB-4mini vs losses at 1.25M) |
| High-speed baud | `1,250,000` bps | **[VERIFIED]** (supported, some boards drop frames) |
| Framing | **8E1** (8 bits, **Even parity (`parity='E'`)**, 1 stop bit) | **[VERIFIED]** (Kondo `Rcb4BaseLib.py`) |
| Flow control | None | **[VERIFIED]** |
| Signal level | Inverted 5V TTL | **[ASSUMED]** (handled by Kondo USB adapter) |

> [!CAUTION]
> Even parity (`parity='E'`) is mandatory. Standard `8N1` connections will be ignored by the RCB-4HV.

### 2.2 Packet Framing & Checksum
**[VERIFIED]** from Kondo `Rcb4BaseLib.py` and `iory/rcb4`:
```text
[LEN] [BODY...] [CHECKSUM]
```
- `LEN` (1 byte): Total packet byte length including `LEN` and `CHECKSUM` (`len(BODY) + 2`).
- `BODY` (variable): `[OPCODE] [SUBCOMMAND / ARGS...]`.
- `CHECKSUM` (1 byte): `(LEN + sum(BODY)) & 0xFF`.
- Status responses: `ACK = 0x06`, `NAK = 0x15`.

### 2.3 Verified Command Opcodes
| Opcode | Name | Purpose | Notes |
|---|---|---|---|
| `0x00` | `Move` | Memory/device transfer | Subcommands: `0x02` `ComToRam`, `0x20` `RamToCom`, `0x12` `ComToDevice`, `0x21` `DeviceToCom` **[VERIFIED]** |
| `0x0B` | `Jump` | Jump to ROM address | Program control **[VERIFIED]** |
| `0x0C` | `Call` | Call ROM subroutine/motion | Program control **[VERIFIED]** |
| `0x0E` | `ICS Relay` | Relay raw ICS bytes via RAM (`0x0400`+) | Allows direct ICS EEPROM R/W; 2.5s host timeout recommended **[VERIFIED]** |
| `0x0F` | `SingleServo` | Move single servo by ICS number | Includes velocity + 16-bit target **[VERIFIED]** |
| `0x10` | `ConstFrameServo` | Move multiple servos with shared frame count | Safe multi-servo command (bitmap + positions) **[VERIFIED]** |
| `0x11` | `MultiServoMultiVelocities` | Multi-servo per-velocity move | **DO NOT USE** — measured to crash/brick RCB-4mini until power cycle **[VERIFIED]** |
| `0x12` | `ServoParam` | Set servo Stretch (`0x01`) or Speed (`0x02`) | Values `1..127` **[VERIFIED]** |
| `0xFD` | `Version` | Read firmware version string | Returns e.g. `CB-4 V1.0 ...` **[VERIFIED]** |
| `0xFE` | `AckCheck` | Ping / connection handshake | `[04, FE, 06, 08]` -> echoes `[04, FE, 06, 08]` **[VERIFIED]** |

### 2.4 RAM Address Map (Selected Key Addresses)
**[VERIFIED]** from `Rcb4BaseLib.py` and `iory/rcb4`:
- `0x0000` (2B): System Config Word (`EnableSio`, `EnableRunEeprom`, `EnableServoResponse` [bit 2], `Frame` cycle [bits 4–5: `00`=10ms, `01`=15ms, `10`=20ms, `11`=25ms], `Baudrate` [bits 6–7], `IcsBaudrate` [bits 13–14]).
- `0x0022` (22B): ADC channels `AD0..AD10` (11 × 2 bytes). `AD0` is battery voltage (`raw * 25.0 / 1024.0` V **[VERIFIED]**).
- `0x0038` / `0x003A`: PIO mode / PIO port data.
- `0x0044` (70B): ICS Assignment Table (35 × 2 bytes; `0xFFFF` = unassigned).
- `0x0090` (700B): Servo Records (35 × 20 bytes: ID, trim, `current_angle`, `ref_angle`, speed/frame, mixing sources/ratios).
- `0x0400`: ICS Relay buffer (must be aligned to `0x100`).

### 2.5 ICS 3.0 / 3.5 / 3.6 Servo Protocol & Position Encoding
- **Addressing** **[VERIFIED]**: `ics_number = servo_id * 2 + (sio - 1)`, where `sio = 1` for SIO1–4 and `sio = 2` for SIO5–8. Slots `0..34` (35 max; slot 35 reserved for KRR).
- **Position Units** **[VERIFIED]**:
  - Center (`0°`): `7500`
  - Practical range (`±135°`): `3500` (`-135°`) to `11500` (`+135°`), scale `4000 / 135 ≈ 29.6296` counts/deg.
  - Special values: `0` = FREE (torque off), `32767` (`0x7FFF`) = Servo ON, `32768` (`0x8000`) = Servo OFF.
- **ICS 3.6 vs 3.0/3.5** **[VERIFIED]**: ICS 3.6 adds read-only `SC_POSITION` (`0x05`) for passive position read-back without commanding torque; KRS-2552RHV uses ICS 3.0/3.5.

### 2.6 Timing & Cycle Constraints
- **Board output cycle** **[VERIFIED]**: `15 ms` default (`Frame=01`; configurable `10/15/20/25 ms`).
- **Full state cycle** **[VERIFIED]**: ~`17 ms` (`~58.8 Hz`) at `625,000` bps; ~`76 ms` (`~13 Hz`) at `115,200` bps.
- **Interpolation constraint** **[VERIFIED]**: Do not stream commands faster than the board cycle (`15–20 ms` minimum period, and practically `20–50 ms` per interpolated waypoint at 115.2k/625k).

### 2.7 Sensor Support
- **ADC (`AD0..AD10`)** **[VERIFIED]**: 11 channels × 10-bit/16-bit raw counts (`0x0022` base, 0–5V external on AD1–10).
- **Gyroscope** **[VERIFIED]**: Analog 1-axis gyros (e.g., Kondo **KRG-4**) connect to AD ports.
- **Accelerometer** **[ASSUMED]**: Analog 3-axis accelerometers can occupy 3 AD channels; **[VERIFIED]** there is **no native I2C/SPI bus** on RCB-4HV.

---

## 3. Available Python Libraries Comparison

| Library | Maintainer / Source | Status | Python 3.11+ | Dependencies | Strengths | Gaps / Limitations | License |
|---|---|---|---|---|---|---|---|
| **`rcb4`** (`iory/rcb4`) | Iori Yanokura (JSK Lab) | Active (v0.2.2) | Likely compatible (pure Python; classifiers stop at 3.7) | `pyserial`, `numpy` | Verified framing, servo discovery, `angle_vector`, `hold`/`free`, ICS relay, `rcb4-shell`, `rcb4-rom` | Pulls `numpy`; `auto_open()` is Linux udev-centric; no ADC/gyro/battery API; `curses` CLI not native on Windows | MIT |
| **`Rcb4BaseLib.py`** | Kondo Kagaku / StarkitRobots | Unmaintained (v1.0.0B) | Port needed (2/3 era) | `pyserial` | Official reference opcodes & RAM addresses | Minimal error handling; legacy code style; no high-level motion/safety | MIT / Freeware |
| **`libkondo4`** | Community (C + SWIG) | Stale | No | `libusb`, `libftdi`, SWIG | C-level speed | Build complexity; stale Python 2 bindings; poor Windows ergonomics | Open-source |
| **`robotlearn/khr3hv`** | Community (Cython) | Stale | No | `libkondo4`, Cython | KHR-3HV mapping | Python 2.7 origin; broken on modern Python/Windows | Unknown |
| **`jsk_robot` (`kxr_controller`)** | JSK Lab | Active (ROS) | ROS Python | ROS / `rcb4` | Production humanoid trajectory integration | Heavy ROS coupling; unsuitable for lightweight standalone Python | BSD |

---

## 4. Recommended Communication Implementation (Selected: `rcb4` Adapter)

**Selected Approach**: Wrap **`iory/rcb4`** (`rcb4` package) inside `khr4.hardware.rcb4_controller.RCB4Controller` behind our `ControllerInterface` abstraction, combined with cross-platform port discovery via `pyserial` (`serial.tools.list_ports`) and thin RAM-read helpers (via `rcb4`'s `Rcb4BaseLib`) for ADC/battery/sensor channels not exposed by `RCB4Interface`.

**Justification**:
1. **No custom protocol maintenance**: Avoids re-implementing and debugging low-level RCB-4 packet framing, checksums, ICS addressing, and `ACK`/`NAK` retries.
2. **Hardware-proven**: `rcb4` is MIT-licensed, pure Python, and actively used on real Kondo RCB-4 boards.
3. **Cross-platform support**: `pyserial`'s `list_ports.comports()` (`VID=0x165C`) discovers the port on both Windows (`COMx`) and Linux (`/dev/ttyUSB*`), then passes the resolved port into `RCB4Interface.open(port)` rather than relying solely on Linux `udev` symlinks.
4. **Full feature coverage via escape hatch**: `Rcb4BaseLib.move_ram_to_com` / `synchronize` lets us read `AD0` battery voltage (`0x0022`) and `AD1–AD10` sensors without rewriting the transport layer.
5. **Isolated dependency**: Wrapping `rcb4` inside `RCB4Controller` (with lazy import) keeps `MockController`, `MotionEngine`, `SafetyManager`, and unit tests independent of `rcb4` internals.

*(Alternative considered: implementing a standalone `pyserial`-only `rcb4_protocol.py` from scratch to avoid `numpy`; deferred in favor of reusing `rcb4` per project preference.)*

---

## 5. Known Hardware Limitations

1. **Opcode `0x11` crash**: Multi-servo multi-velocity (`0x11`) can brick/hang RCB-4mini boards until power cycle — restrict multi-servo moves to `0x10` (`ConstFrameServo`). **[VERIFIED]**
2. **RAM read limit**: Reads `>126` bytes in one transaction can hang the board — chunk all RAM reads to `<=126` bytes. **[VERIFIED]**
3. **Servo OFF → ON sequence**: Transitioning from OFF (`0x8000`) directly to a position command corrupts interpolation; must command ON (`0x7FFF`) first. **[VERIFIED]**
4. **Unsolicited response bit**: `EnableServoResponse` (config bit 2) causes unsolicited bytes on COM; must be cleared/handled cleanly. **[VERIFIED]**
5. **Unconfigured ICS assignment table**: Boards without an HTH4 configuration have `0xFFFF` in `0x0044` and will not address servos until assigned. **[VERIFIED]**
6. **Serial disconnect does not stop motion**: Closing the serial port does **not** halt an in-progress board interpolation or ROM routine — software E-stop must explicitly command `FREE`/`OFF` or hold current position. **[VERIFIED]**
7. **No native I2C/SPI**: Digital IMUs cannot attach directly to RCB-4HV without an external bridge microcontroller. **[VERIFIED]**
8. **Servo passive read-back**: ICS 3.0/3.5 servos (KRS-2552RHV) lack ICS 3.6's read-only `SC_POSITION` (`0x05`); reading position relies on RCB-4 RAM records (`0x0090`) or torque-on polling. **[VERIFIED]**

---

## 6. Linux & Windows Compatibility Considerations

| Aspect | Linux (Arch & Ubuntu) | Windows 10 / 11 |
|---|---|---|
| Port device name | `/dev/ttyUSB*` (or `/dev/kondo_ttyUSB*` symlink) | `COMx` (e.g., `COM3`) |
| USB driver | Kernel `ftdi_sio` does **not** bind custom Kondo PIDs (`0x165C:0x0008`/`0x0007`) automatically; requires `udev` rule writing `new_id` | Requires Kondo **KO Driver** (signed FTDI wrapper from `kondo-robot.com`); generic FTDI driver may not bind |
| Permissions | User must belong to serial group: **`uucp`** on Arch Linux, **`dialout`** on Ubuntu/Debian (or `udev` `MODE="0660", GROUP="..."`) | No group config needed; avoid conflicting HTH4 / serial terminal locks |
| Port discovery | `serial.tools.list_ports.comports()` matching `vid == 0x165C` | Same `serial.tools.list_ports.comports()` API |
| App code rule | Zero OS-specific shell commands or hardcoded device paths in `khr4` | Same Python codebase |

---

## 7. Assumptions Requiring Physical Hardware Confirmation

Before running real hardware commands on the robot, someone with physical access must verify:
1. **Robot DOF variant**: Model is confirmed as **KHR-3HV** **[VERIFIED]**; still confirm whether this unit is the standard **17-DOF** kit, the **22-DOF** expanded kit, or has custom joints. **[UNKNOWN]**
2. **Servo models & ICS version**: Confirm exact servo models (typically KRS-2552RHV on KHR-3HV, or any upgraded servos) and whether passive position read-back works when torque is off. **[UNKNOWN]**
3. **Physical servo map**: Confirm active ICS IDs (`0–31`), SIO bus assignment (`SIO1–4` vs `SIO5–8`), logical joint names, neutral/center positions, reverse flags, and safe min/max angle limits for every joint. **[UNKNOWN]**
4. **Current RCB-4HV settings**: Confirm active COM baud rate (`115200` vs `625000` vs `1250000`), Config word (`0x0000`), and whether an HTH4 startup program is flashed to EEPROM (`EnableRunEeprom`). **[UNKNOWN]**
5. **USB adapter**: Confirm adapter model (`Dual USB Adapter HS` PID `0x0008` vs `0x0007`) and verify the physical switch is in **Serial mode** (green LED). **[ASSUMED]**
6. **Sensors**: Confirm which `AD1..AD10` ports (if any) have gyroscopes (e.g., KRG-4) or accelerometers wired, their axis orientation, zero-rate offset, and scale factors; confirm whether hardware sensor mixing is active in EEPROM. **[UNKNOWN]**
7. **Battery & power supply**: Confirm battery pack chemistry/nominal voltage (e.g., 9.9V Li-Fe vs 11.1V Li-Po) to set safe low-voltage warning thresholds on `AD0`. **[UNKNOWN]**

---

## 8. Proposed Final Software Architecture

### 8.1 Directory Structure
```text
khr4-python/
├── pyproject.toml                  # PEP 621 config, Python >=3.11, deps: rcb4, pyserial, pyyaml
├── README.md                       # Beginner-friendly guide (Linux + Windows + safety)
├── LICENSE
├── .gitignore
├── config/
│   └── robot.example.yaml          # Uncalibrated template (defaults to simulation mode)
├── docs/
│   └── phase1_research_and_architecture.md
├── src/
│   └── khr4/
│       ├── __init__.py
│       ├── config.py               # YAML config loader & dataclasses
│       ├── hardware/
│       │   ├── __init__.py
│       │   ├── controller_interface.py  # Abstract ControllerInterface ABC + data models
│       │   ├── port_discovery.py        # Cross-platform PySerial VID/PID port discovery
│       │   ├── rcb4_controller.py       # Adapter wrapping rcb4.RCB4Interface + RAM sensor reads
│       │   └── servo.py                 # Servo abstraction (limits, raw<->deg conversion, state)
│       ├── control/
│       │   ├── __init__.py
│       │   ├── robot.py                 # High-level Robot facade (connect, hold/free, e-stop)
│       │   ├── motion_engine.py         # Timed interpolation (linear/smoothstep/cubic) & cancel
│       │   └── motion_sequence.py       # MotionFrame, MotionSequence, composition
│       ├── motions/
│       │   ├── __init__.py
│       │   ├── stand.py
│       │   ├── wave.py
│       │   └── bow.py
│       ├── sensors/
│       │   ├── __init__.py
│       │   ├── analog.py                # Generic AD channel + battery voltage reader
│       │   ├── gyro.py                  # Raw -> deg/s calibration wrapper over AD channels
│       │   └── accelerometer.py         # Raw -> m/s^2 (or g) calibration wrapper over AD channels
│       ├── simulation/
│       │   ├── __init__.py
│       │   └── mock_controller.py       # Stateful in-memory ControllerInterface simulation
│       ├── safety/
│       │   ├── __init__.py
│       │   ├── limits.py                # Joint limits, speed caps, hardware-calibrated guard
│       │   └── safety_manager.py        # Pre-motion validation, comms watchdog, E-stop
│       └── utils/
│           ├── __init__.py
│           └── logging.py               # Structured logging configuration
├── examples/
│   ├── connection_test.py
│   ├── servo_test.py
│   └── wave_motion.py
└── tests/
    ├── test_config.py
    ├── test_port_discovery.py
    ├── test_rcb4_controller.py
    ├── test_servo.py
    ├── test_motion_engine.py
    ├── test_safety.py
    └── test_simulation.py
```

### 8.2 Key Architectural Adjustments & Decisions
1. **Wrapping `rcb4` behind `ControllerInterface`**: `RCB4Controller` acts as a thin adapter over `rcb4.RCB4Interface` (with lazy import so simulation and unit tests work cleanly even without hardware drivers) plus `port_discovery.py` (`serial.tools.list_ports` matching `VID=0x165C`) for identical Windows/Linux auto-detection and `move_ram_to_com` helpers for ADC/battery/sensor reads.
2. **Explicit `config.py` with safety-first defaults**: Typed dataclass configuration loaded from `config/robot.yaml`; until `calibrated: true` and an explicit hardware port/auto-detect mode are configured, `Robot.from_config(...)` defaults to **simulation mode** and refuses physical motion commands if uninitialized or unvalidated.
3. **Interpolation strategy**: Motion engine generates discrete timed waypoints (e.g., 20–50 ms intervals) using `linear`, `smoothstep`, or `cubic` (Hermite/Catmull-Rom with zero end-velocities) interpolation and dispatches each step via `RCB4Controller` (`angle_vector`), preventing abrupt jumps while respecting the 15 ms board cycle and serial throughput limits.
4. **Sensors distinguish raw vs. calibrated**: `analog.py` exposes raw ADC counts and volts (`AD0` battery scale `25.0 / 1024.0`); `gyro.py` and `accelerometer.py` apply user-configured `zero_offset` and `sensitivity` only when calibrated, flagging uncalibrated channels explicitly.
