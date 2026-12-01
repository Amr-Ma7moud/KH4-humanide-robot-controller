# Physical Hardware Validation Checklist (KHR-3HV / RCB-4HV)

Complete every step below **before** setting `mode: "hardware"` and `calibrated: true` in `config/robot.yaml`.

> [!WARNING]
> Place the robot on a **bench stand with feet off the ground** (or support harness) during all initial torque and single-joint tests so unexpected servo polarity or neutral offsets cannot cause the robot to fall or collide with itself.

---

## 1. Host Drivers, Permissions & Physical Link
- [ ] **USB Adapter Mode**: Confirm the Kondo Dual USB Adapter HS switch is set to **Serial mode** (green LED, not ICS direct mode).
- [ ] **Linux Permissions**: Confirm user is in `uucp` (Arch) or `dialout` (Ubuntu/Debian) and the `udev` rule binds `VID=0x165C` (`PID=0x0008` or `0x0007`) to `ftdi_sio`.
- [ ] **Windows Driver**: Confirm the Kondo **KO Driver** is installed and the COM port appears in Device Manager without HeartToHeart4 holding it open.
- [ ] **Battery Voltage**: Verify pack chemistry and voltage (e.g., 9.9 V Li-Fe ROBO Power Cell F3-850 or 11.1 V Li-Po) and set `safety.min_battery_volts` accordingly.

## 2. Read-Only Connection & Telemetry Check
- [ ] Create a copy of `config/robot.yaml` with `mode: "hardware"`, `calibrated: false`, and your `serial.baudrate` (`115200` default or `625000`).
- [ ] Run `python examples/connection_test.py --config <your-config.yaml>`.
- [ ] Verify:
  - [ ] Handshake succeeds cleanly without timeout errors.
  - [ ] Discovered ICS slot numbers match your physical daisy-chain (`ics_slot = ics_id * 2 + (sio - 1)`).
  - [ ] `AD0` battery reading matches a multimeter measurement within expected tolerance.
  - [ ] All motion/hold commands remain blocked while `calibrated: false` (`CalibrationError`).

## 3. Per-Joint Mapping & Calibration (On Stand, One Joint at a Time)
- [ ] Confirm robot DOF configuration (17-DOF vs 22-DOF vs custom) and servo models (e.g. KRS-2552RHV).
- [ ] Verify RCB-4HV Config word (`0x0000`) settings (`EnableRunEeprom`, `EnableServoResponse`, frame period `15 ms`, COM baudrate).
- [ ] For **each** physical joint in `servos:`:
  - [ ] Confirm `ics_id` (`0..31`) and `sio` (`1` for SIO1-4, `2` for SIO5-8).
  - [ ] Mark ONLY that joint `calibrated: true` temporarily (alongside top-level `calibrated: true` in a test config) and run `python examples/servo_test.py --config <your-config.yaml> --joint <name> --angle 10.0`.
  - [ ] Confirm positive logical angles move in the expected anatomical direction; set `reversed: true` if inverted.
  - [ ] Measure mechanical zero alignment and set `trim_deg` / `neutral_deg`.
  - [ ] Measure safe mechanical stop bounds without self-collision and set conservative `min_angle_deg` / `max_angle_deg`.
  - [ ] Keep `speed <= safety.max_speed` conservative (`30..50`) during initial testing.

## 4. Sensor Calibration (If AD1..AD10 Sensors Are Wired)
- [ ] Identify which `AD1..AD10` ports have KRG-4 gyroscopes or accelerometers attached.
- [ ] Verify whether hardware gyro mixing is active in EEPROM (HeartToHeart4) to avoid double-compensation.
- [ ] Measure stationary `zero_offset_raw` (e.g., via `sensor.measure_zero_offset()`) and physical `scale` factor before setting `calibrated: true` on each sensor.

## 5. Full-Body Dry Run
- [ ] Verify `stand`, `wave`, and `bow` in simulation mode first (`python examples/wave_motion.py --motion all`).
- [ ] Keep one hand near the hardware power switch / E-stop before running `stand` or `wave` on the supported robot on the stand.
- [ ] Confirm smooth motion at `15-25 ms` step intervals with no overheating, chattering, or link drops.
