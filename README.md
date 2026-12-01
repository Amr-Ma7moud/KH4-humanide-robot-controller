# KHR-4HV / KHR-3HV Python Control Framework (`khr4`)

A safe, cross-platform Python robotics framework for controlling a **Kondo KHR-3HV** humanoid robot (referred to as `KH4` in this repository) via the **RCB-4HV** controller board—without relying on Kondo's HeartToHeart4 (HTH4) GUI.

Built with a **simulation-first** design: every configuration, motion sequence, safety check, and example script can be developed and verified offline before powering real servos.

---

## 1. Architecture Overview

```text
+----------------------------------------------------------------------+
| Application / Examples (examples/wave_motion.py, custom scripts)     |
+----------------------------------------------------------------------+
| Robot Facade           (src/khr4/control/robot.py)                   |
|   MotionEngine         (linear / smoothstep / cubic interpolation)   |
|   MotionSequence       (composable MotionFrame waypoints)            |
+----------------------------------------------------------------------+
| Safety Layer           (src/khr4/safety/)                            |
|   SafetyManager        (calibration guard, E-stop, battery monitor)  |
|   Servo                (logical<->hardware angle, trim, reversed)    |
+----------------------------------------------------------------------+
| ControllerInterface    (src/khr4/hardware/controller_interface.py)   |
|   ├── MockController   (src/khr4/simulation/mock_controller.py)      |
|   └── RCB4Controller   (src/khr4/hardware/rcb4_controller.py)        |
|         wraps iory/rcb4 + PySerial VID=0x165C port discovery         |
+----------------------------------------------------------------------+
```

### Repository Structure

```text
KH4-humanide-robot-controller/
├── config/
│   └── robot.yaml                        # Default simulation-safe configuration
├── docs/
│   ├── development_phases.md             # Incremental roadmap & completion log
│   ├── hardware_validation_checklist.md  # Pre-flight checklist for physical testing
│   └── phase1_research_and_architecture.md
├── examples/
│   ├── connection_test.py                # Safe read-only link, servo & battery check
│   ├── servo_test.py                     # Conservative single-joint test
│   └── wave_motion.py                    # Full stand + wave/bow simulation demo
├── src/khr4/
│   ├── config.py                         # Typed YAML loader & config validation
│   ├── constants.py                      # ICS slot & degree/count conversions
│   ├── exceptions.py                     # Domain exception hierarchy
│   ├── control/                          # Robot, MotionEngine, MotionSequence
│   ├── hardware/                         # ControllerInterface, RCB4Controller, Servo, port discovery
│   ├── motions/                          # Pure-Python starter motions (stand, wave, bow)
│   ├── safety/                           # Angle/speed/step limits & SafetyManager
│   ├── sensors/                          # Battery (AD0), analog inputs, gyro, accelerometer
│   ├── simulation/                       # Stateful MockController
│   └── utils/                            # Logging helpers
└── tests/                                # Offline pytest suite (74 tests, 100% coverage)
```

---

## 2. How PC ↔ RCB-4HV Communication Works

1. **Physical Link**:
   `PC (USB)` → **Kondo Dual USB Adapter HS** (`VID=0x165C`, `PID=0x0008` or `0x0007`) → **RCB-4HV COM Port** → **Daisy-chained ICS 3.0/3.5/3.6 servos** (e.g., KRS-2552RHV) and **AD0–AD10** analog sensors.
2. **Serial Parameters**:
   - Framing: **8E1** (8 data bits, **Even parity**, 1 stop bit, no flow control).
   - Baud rates: `115,200` bps (power-on default), `625,000` bps (recommended high speed), or `1,250,000` bps.
   - The adapter switch **must** be in **Serial mode** (green LED), not ICS direct mode.
3. **Board Cycle & Interpolation**:
   - The RCB-4HV runs on a `15 ms` default output frame cycle (`10/15/20/25 ms` configurable).
   - `MotionEngine` paces trajectory waypoints at `>= 15–20 ms` intervals (`20 ms` default) so the serial link is never flooded.
4. **ICS Slot Addressing**:
   - Up to 35 servo slots (`0..34`) across two SIO bus groups (`sio=1` for SIO1–4, `sio=2` for SIO5–8):
     $$\text{ics\_slot} = \text{ics\_id} \times 2 + (\text{sio} - 1)$$
   - `Servo` handles logical degrees (`-135° .. +135°` hardware limit), `trim_deg`, and `reversed` polarity automatically.
5. **Sensors**:
   - `AD0` is reserved internally for battery voltage (`raw * 25.0 / 1024.0` V).
   - `AD1–AD10` read 0–5 V external analog inputs (e.g., KRG-4 gyroscopes or analog accelerometers).

---

## 3. Installation — Linux (Arch & Ubuntu / Debian)

Requires **Python >= 3.11**.

### 3.1 Create Virtual Environment & Install

```bash
git clone <your-repo-url>
cd KH4-humanide-robot-controller

python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -e ".[dev]"
```

### 3.2 Serial Port Group Permissions

Your user must belong to the OS serial group, then **log out and log back in** (or reboot):

- **Arch Linux**:
  ```bash
  sudo usermod -aG uucp "$USER"
  ```
- **Ubuntu / Debian**:
  ```bash
  sudo usermod -aG dialout "$USER"
  ```

### 3.3 `udev` Rule for Kondo USB Adapter (`VID=0x165C`)

The Linux kernel `ftdi_sio` driver does not bind Kondo's custom USB PIDs (`0x0008` Dual USB Adapter HS, `0x0007` Serial USB Adapter HS) automatically. Create `/etc/udev/rules.d/99-kondo-usb.rules`:

```udev
# Kondo Dual USB Adapter HS (PID 0x0008)
SUBSYSTEM=="usb", ATTR{idVendor}=="165c", ATTR{idProduct}=="0008", MODE="0666"
ACTION=="add", SUBSYSTEM=="usb", ATTR{idVendor}=="165c", ATTR{idProduct}=="0008", RUN+="/sbin/modprobe ftdi_sio", RUN+="/bin/sh -c 'echo 165c 0008 > /sys/bus/usb-serial/drivers/ftdi_sio/new_id'"

# Kondo Serial USB Adapter HS (PID 0x0007)
SUBSYSTEM=="usb", ATTR{idVendor}=="165c", ATTR{idProduct}=="0007", MODE="0666"
ACTION=="add", SUBSYSTEM=="usb", ATTR{idVendor}=="165c", ATTR{idProduct}=="0007", RUN+="/sbin/modprobe ftdi_sio", RUN+="/bin/sh -c 'echo 165c 0007 > /sys/bus/usb-serial/drivers/ftdi_sio/new_id'"
```

Reload `udev` rules and replug the adapter:

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
ls -l /dev/ttyUSB*
```

---

## 4. Installation — Windows 10 / 11

Requires **Python >= 3.11**.

### 4.1 Create Virtual Environment & Install

```powershell
git clone <your-repo-url>
cd KH4-humanide-robot-controller

py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -e ".[dev]"
```

### 4.2 Install the Kondo KO Driver

1. Download and install the official **KO Driver** (signed FTDI driver for Kondo Dual USB Adapter HS) from Kondo Kagaku (`kondo-robot.com`).
2. Plug in the USB adapter (with its switch in **Serial mode**) and verify a `COMx` port (e.g., `COM3`) appears under **Ports (COM & LPT)** in Windows Device Manager.
3. Make sure **HeartToHeart4 (HTH4)** and any serial terminal tools are closed before running Python scripts, since Windows allows only one process to open a `COM` port at a time.

---

## 5. Running in Simulation Mode (No Hardware Required)

`config/robot.yaml` defaults to `mode: "simulation"` and `calibrated: false`, so running examples or tests will **never** touch physical serial ports unless you explicitly switch `mode` to `"hardware"`.

Run the automated test suite:

```bash
pytest
```

Run all three built-in examples in simulation:

```bash
# 1. Read-only connection, servo discovery, and battery/PIO check
python examples/connection_test.py

# 2. Conservative single-joint test (head_pan -> +15 deg -> neutral)
python examples/servo_test.py

# 3. Full starter humanoid motion demo (stand + wave)
python examples/wave_motion.py
python examples/wave_motion.py --motion bow
python examples/wave_motion.py --motion all
```

---

## 6. Connecting to Real Hardware Safely

> [!WARNING]
> **Never enable `mode: "hardware"` on a free-standing robot with unverified servo IDs.** Place the robot on a **bench stand with feet off the ground** and complete [docs/hardware_validation_checklist.md](docs/hardware_validation_checklist.md) first.

1. Copy `config/robot.yaml` to your own hardware config (e.g., `config/my_robot.yaml`).
2. Set `mode: "hardware"` while keeping `calibrated: false` initially.
3. Leave `serial.port: null` for automatic `VID=0x165C` port discovery (or set `"/dev/ttyUSB0"` / `"COM3"` manually) and confirm `serial.baudrate` (`115200` default, or `625000` if configured on your RCB-4HV).
4. Run the read-only connection check:
   ```bash
   python examples/connection_test.py --config config/my_robot.yaml
   ```
   Confirm the discovered ICS slots and `AD0` battery voltage match your robot. While `calibrated: false`, any `hold()` or motion command is intentionally blocked with `CalibrationError`.

---

## 7. Servo & Sensor Configuration / Calibration

In `config/robot.yaml`, each logical joint maps to a physical ICS servo:

```yaml
servos:
  head_pan:
    ics_id: 0              # Physical ICS ID (0..31)
    sio: 1                 # 1 = SIO1-4, 2 = SIO5-8
    min_angle_deg: -60.0   # Conservative software lower bound
    max_angle_deg: 60.0    # Conservative software upper bound
    neutral_deg: 0.0       # Logical ready/park angle
    trim_deg: 0.0          # Mechanical zero offset in degrees
    reversed: false        # Set true if +angle rotates opposite to convention
    speed: 35              # 1..127 (capped by safety.max_speed)
    stretch: 60            # 1..127 holding stiffness
    calibrated: false      # Must be true for hardware motion
```

Recommended per-joint calibration workflow (on a bench stand):
1. Verify `ics_id` and `sio` for one joint.
2. Mark that joint `calibrated: true` (along with top-level `calibrated: true` in your test config) and run:
   ```bash
   python examples/servo_test.py --config config/my_robot.yaml --joint head_pan --angle 10.0
   ```
3. Confirm direction (`reversed`), adjust mechanical zero (`trim_deg` / `neutral_deg`), and measure safe collision-free bounds (`min_angle_deg`, `max_angle_deg`).
4. For analog sensors on `AD1–AD10` (`gyro`, `accelerometer`, `analog`), keep `calibrated: false` until you measure `zero_offset_raw` (e.g., via `CalibratedAnalogSensor.measure_zero_offset()`) and physical `scale`.

---

## 8. Writing and Combining Motions

Motions are hardware-independent `MotionSequence` objects composed of `MotionFrame` waypoints:

```python
from khr4 import MotionFrame, MotionSequence, Robot
from khr4.motions import bow, stand, wave

# Define a custom sequence
nod = MotionSequence(
    name="salute",
    interpolation="smoothstep",  # "linear" | "smoothstep" | "cubic"
    frames=[
        MotionFrame(
            targets={"right_shoulder_pitch": 45.0, "right_elbow": -45.0},
            duration_s=0.6,
            pause_s=0.2,
        ),
        MotionFrame(
            targets={"right_shoulder_pitch": 0.0, "right_elbow": 0.0},
            duration_s=0.6,
        ),
    ],
)

# Compose sequences with +, .then(), .repeat(), .reversed(), .scaled()
routine = stand + wave + nod.repeat(2) + bow.scaled(1.2) + stand

with Robot.from_config("config/robot.yaml") as robot:
    robot.hold()
    routine.execute(robot)
    robot.free()
```

---

## 9. Hardware Safety Precautions & Emergency Stop

- **Calibration Gate**: `SafetyManager` blocks physical `hold()` and motion unless both top-level `calibrated: true` and every target joint's `calibrated: true` are set (when `safety.require_calibration_for_hardware` is `true`).
- **Limits & Step Guards**: All targets are validated against `min_angle_deg`..`max_angle_deg` before a sequence begins (`MotionEngine` pre-flight check); un-interpolated `duration_s=0.0` moves also enforce `safety.max_step_deg`.
- **Emergency Stop**:
  ```python
  robot.emergency_stop("obstacle detected", mode="free")  # or mode="hold"
  # Inspect robot before clearing latch:
  robot.reset_emergency_stop()
  ```
- **Serial Disconnect Warning**: On real RCB-4HV hardware, simply closing the USB serial port does **not** halt an active board interpolation or EEPROM routine. Always call `robot.emergency_stop()` or `robot.disconnect(free_on_disconnect=True)` (and keep physical power kill switch access nearby).
- **Low-Voltage Monitoring**: `robot.connect()` and `robot.read_battery()` monitor `AD0` against `safety.min_battery_volts` and log warnings if the pack drops below threshold.

---

## 10. Troubleshooting

| Symptom | Likely Cause | Fix |
|---|---|---|
| `No Kondo USB serial adapter (VID 0x165C) found` | Adapter unplugged, wrong switch mode, missing Linux `udev` rule, or missing Windows KO Driver | Flip adapter switch to **Serial mode** (green LED); install `udev` rule (Linux) or KO Driver (Windows); or set `serial.port` explicitly. |
| Permission denied on `/dev/ttyUSB0` (Linux) | User not in serial group or `udev` rule missing | Add user to `uucp` (Arch) or `dialout` (Ubuntu), apply `99-kondo-usb.rules`, then re-login. |
| Access denied on `COMx` (Windows) | HeartToHeart4 or another serial monitor has the port open | Close HTH4 / terminal apps and retry. |
| Handshake fails / `CommunicationTimeoutError` | Board powered off, wrong baud rate (`115200` vs `625000`), or `8N1` adapter issue | Verify RCB-4HV battery power, check `serial.baudrate`, and confirm `rcb4` uses `8E1` framing. |
| `CalibrationError: Hardware motion blocked` | `calibrated: false` in config | Expected safety lock; verify joints on a bench stand per [docs/hardware_validation_checklist.md](docs/hardware_validation_checklist.md) before setting `calibrated: true`. |
| `ControllerError: ... while torque is OFF` | `move_to()` / `execute()` called before `robot.hold()` | Call `robot.hold()` after connecting and before commanding motion. |
| `LimitExceededError` | Target angle outside `[min_angle_deg, max_angle_deg]` or instant jump `> max_step_deg` | Keep targets within joint limits and use `duration_s > 0` for interpolated moves. |

---

## 11. Remaining Hardware Confirmation Before Live Testing

All software layers have been verified offline in simulation (`MockController`) and with mocked `rcb4` interfaces. Before running on a physical robot, confirm the items in [docs/hardware_validation_checklist.md](docs/hardware_validation_checklist.md) and [docs/phase1_research_and_architecture.md](docs/phase1_research_and_architecture.md#L176-L186):
- Exact KHR-3HV DOF configuration (17-DOF vs 22-DOF) and servo models.
- Physical `ics_id`, `sio` bus, `neutral_deg`, `trim_deg`, `reversed`, and mechanical limits for every joint.
- Active RCB-4HV baud rate (`115200` vs `625000`) and EEPROM startup settings (`EnableRunEeprom`).
- Wired `AD1–AD10` sensor channels/scales and battery pack chemistry threshold.

---

## 12. License

MIT License — see [LICENSE](LICENSE).
