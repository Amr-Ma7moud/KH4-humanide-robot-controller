# Development Roadmap & Phases — KHR-4HV Python Control Framework

This document tracks the incremental development phases for the `khr4-python` control framework using **`rcb4` (`iory/rcb4`)** as the underlying RCB-4HV communication backend.

> **Workflow Rule**: Each phase is implemented and verified before advancing to the next. At the end of every phase, report:
> 1. What was implemented
> 2. Important design decisions
> 3. Tests performed and results
> 4. Remaining issues
> 5. What is needed for the next phase

---

## Phase 1: Research and Architecture — **COMPLETED**
**Goal**: Verify hardware, protocol capabilities, available libraries, OS compatibility, and finalize the architecture before writing application code.

- **Deliverables**:
  - Hardware topology (`PC -> Kondo Dual USB Adapter HS -> RCB-4HV -> ICS Servos / ADC / PIO`).
  - RCB-4HV & ICS 3.0/3.5/3.6 protocol details (`8E1`, baud rates, opcodes, RAM map, timing limits).
  - Python library evaluation and selection of `rcb4` (`iory/rcb4`) wrapped behind `ControllerInterface`.
  - Linux (Arch `uucp` / Ubuntu `dialout` + `udev`) and Windows (`KO Driver` + `COMx`) compatibility notes.
  - Epistemic classification (`[VERIFIED]` / `[ASSUMED]` / `[UNKNOWN]`) and physical confirmation checklist.
  - Proposed package structure (`docs/phase1_research_and_architecture.md`).
- **Exit Criteria**: Architecture and hardware backend decision approved.

---

## Phase 2: Project Foundation — **COMPLETED**
**Goal**: Set up packaging, configuration, logging, hardware abstraction, and the simulation backend.

- **Implemented**:
  - `LICENSE` (MIT) and `pyproject.toml` (PEP 621, Python `>=3.11`, deps: `rcb4>=0.2.2`, `pyserial>=3.5`, `pyyaml>=6.0`, dev: `pytest>=7.4`).
  - `config/robot.yaml` (safe uncalibrated simulation-first defaults).
  - `src/khr4/exceptions.py`: Explicit domain exception hierarchy (`KHR4Error`, `ConfigError`, `ControllerError`, `ControllerConnectionError`, `CommunicationTimeoutError`, `SafetyError`, `CalibrationError`, `LimitExceededError`, `MotionCancelledError`).
  - `src/khr4/utils/logging.py`: Idempotent `configure_logging()` and `get_logger()`.
  - `src/khr4/config.py`: Typed dataclasses (`SerialSettings`, `SafetyConfig`, `ServoConfig`, `AnalogSensorConfig`, `RobotConfig`) and YAML loader/validator.
  - `src/khr4/hardware/controller_interface.py`: `ControllerInterface` ABC, `ServoState`, `compute_ics_slot()`, `split_ics_slot()`.
  - `src/khr4/simulation/mock_controller.py`: Stateful in-memory `MockController` with virtual-clock interpolation, ADC/battery/PIO simulation, E-stop, and fault injection.
  - Unit tests: `tests/test_config.py`, `tests/test_logging.py`, `tests/test_simulation.py` (22 passed).
- **Exit Criteria**: Package installs cleanly (`pip install -e .`), `rcb4-0.2.5` verified on Python 3.14.10, and all 22 foundation tests pass offline.

---

## Phase 3: Hardware Communication (`rcb4` Adapter & Sensors) — **COMPLETED**
**Goal**: Implement cross-platform port discovery and the `RCB4Controller` adapter around `rcb4.RCB4Interface`, plus raw analog/battery sensor reads.

- **Implemented**:
  - `src/khr4/hardware/port_discovery.py`: Cross-platform USB serial port discovery via `serial.tools.list_ports.comports()` matching Kondo `VID=0x165C` (`PID=0x0008` prioritized over `PID=0x0007`), with explicit port override and OS-helpful diagnostics.
  - `src/khr4/hardware/rcb4_controller.py`:
    - Thread-safe `RCB4Controller` adapter lazily importing and wrapping `rcb4.RCB4Interface` (`open`, `close`, `is_opened`, `search_servo_ids`, `hold`, `free`, `angle_vector`, `wait_interpolation`, `interpolating_servo_ids`, `send_stretch`, `set_servo_parameters_command`, `serial_write`, `stop_rom_program`).
    - Chunked RAM read helper (`<=126` bytes) using `write_move_ram_to_com_command` for `AD0` battery voltage (`0x0022`, `25.0 / 1024.0` V/count), `AD1–AD10` channels, and PIO (`0x003A`).
    - Explicit handshake return checks and error translation (`CommunicationTimeoutError`, `ControllerConnectionError`, `ControllerError`).
  - `src/khr4/sensors/analog.py`, `gyro.py`, `accelerometer.py`: Raw vs. calibrated sensor wrappers (`BatteryMonitor`, `AnalogInput`, `GyroSensor`, `AccelerometerSensor`).
  - Unit tests: `tests/test_port_discovery.py`, `tests/test_rcb4_controller.py`, `tests/test_sensors.py` (39 total tests passing).
- **Exit Criteria**: Full controller adapter, port discovery, and sensor reading tests pass without physical hardware.

---

## Phase 4: Servo Control & Safety Layer — **COMPLETED**
**Goal**: Implement logical servo abstraction, joint limit validation, and safety enforcement before any motion execution.

- **Implemented**:
  - `src/khr4/constants.py`: Extracted shared hardware/protocol constants (`ICS_CENTER_POSITION`, `ICS_MIN_POSITION`, `ICS_MAX_POSITION`, `ICS_COUNTS_PER_DEG`) and `compute_ics_slot` / `split_ics_slot` / `deg_to_ics_position` / `ics_position_to_deg` into a leaf module to keep the package dependency graph acyclic.
  - `src/khr4/hardware/servo.py`: `Servo` class mapping logical joint names to physical ICS slots, neutral pose (`neutral_deg`), mechanical zero trim (`trim_deg`), reverse polarity, speed/stretch parameters, angle limits, ICS count conversion, `get_state()`, optional `SafetyManager` enforcement, and controller-backed `hold`/`free`/`move_to`/`read_angle`/`apply_parameters`.
  - `src/khr4/safety/limits.py`: Angle bounds validation (`validate_servo_angle`, `validate_servo_targets`), speed cap validation (`validate_speed`), step-delta guard (`validate_step_deltas`), and hardware calibration guard (`validate_hardware_calibration`).
  - `src/khr4/safety/safety_manager.py`: `SafetyManager` enforcing initialization/connection checks, hardware calibration requirements, required current-angle checks when `enforce_step_limit=True`, battery voltage warnings (`check_battery`, `check_battery_if_available`), motion cancellation hook, and latched `emergency_stop(mode="free" | "hold")` / `reset_emergency_stop()`.
  - Unit tests: `tests/test_servo.py`, `tests/test_safety.py` (60 total tests passing, 100% statement and branch coverage).
- **Exit Criteria**: Invalid angles, uncalibrated hardware writes, uninitialized moves, and E-stop transitions are verified by unit tests.

---

## Phase 5: Motion Engine & Robot Facade — **COMPLETED**
**Goal**: Build the hardware-independent motion engine and the high-level `Robot` API.

- **Implemented**:
  - `src/khr4/control/motion_sequence.py`: Immutable `MotionFrame` (target joint dict, duration, optional pause, per-frame interpolation override) and composable `MotionSequence` (`then`, `+`, `repeat`, `reversed`, `scaled`, `execute(robot)`).
  - `src/khr4/control/motion_engine.py`:
    - `MotionEngine` with `linear`, `smoothstep`, and zero-velocity `cubic` (`cubic_hermite`) interpolation helpers.
    - Board cycle pacing enforcing `step_interval_s >= 0.015 s` (20 ms default) and pre-flight validation of all frames before starting motion.
    - Thread-safe cancellation (`cancel()` + `threading.Event` wakeup), `SafetyManager` cancel-callback integration, concurrent execution guard, and `MotionStatus` snapshots.
  - `src/khr4/control/robot.py`: High-level `Robot` facade (`from_config`, context manager, `connect`, `disconnect`, `hold`, `free`, `apply_servo_parameters`, `emergency_stop`, `reset_emergency_stop`, `move_to`, `move_to_neutral`, `execute`, `cancel_motion`, `get_angles`, `get_servo_states`, and battery/ADC/PIO/gyro/accelerometer sensor accessors).
  - `src/khr4/hardware/servo.py` & `src/khr4/__init__.py`: Added `Servo.sync_torque_state()` for batched `Robot.hold()`/`free()`/`emergency_stop()` synchronization and exported control primitives at package root.
  - Unit tests: `tests/test_motion_engine.py` (70 total tests passing, 100% statement and branch coverage).
- **Exit Criteria**: Multi-joint interpolated sequences run, compose, and cancel cleanly against `MockController`.

---

## Phase 6: Example Motions & Offline Validation — **COMPLETED**
**Goal**: Define starter humanoid motions in pure Python and validate them end-to-end in simulation.

- **Implemented**:
  - `config/robot.yaml`: Added illustrative `right_hip_pitch` and `left_hip_pitch` placeholders (`calibrated: false`) so `stand`, `wave`, and `bow` all run out-of-the-box in simulation.
  - `src/khr4/motions/stand.py`, `wave.py`, `bow.py`, `__init__.py`: Pure Python starter `MotionSequence` definitions (`stand`, `wave`, `bow`) and parameterized builders (`build_stand_sequence`, `build_wave_sequence`, `build_bow_sequence`) with zero auto-execution on import.
  - `examples/connection_test.py`: Safe read-only connection, ICS servo slot discovery, battery (`AD0`), PIO, and joint angle readout check.
  - `examples/servo_test.py`: Conservative single-joint simulation-by-default test (`head_pan`, `15.0°`, returning to `neutral_deg` and freeing torque on exit).
  - `examples/wave_motion.py`: Full `Robot.from_config` → `connect` → `hold` → `wave.execute(robot)` → `disconnect` example runnable offline in simulation (`--motion stand|wave|bow|all`).
  - `docs/hardware_validation_checklist.md`: Step-by-step physical robot pre-flight and calibration checklist before enabling hardware mode.
  - `tests/test_motions_and_examples.py`: Tests verifying all starter motions and examples against safety limits, simulation state, and CLI subprocess execution (74 total tests passing, 100% statement and branch coverage).
- **Exit Criteria**: All examples run cleanly in simulation mode; hardware validation checklist prepared for physical robot testing.

---

## Phase 7: Documentation & Cross-Platform Verification — **COMPLETED**
**Goal**: Finalize beginner-friendly documentation and verify packaging, tests, and setup instructions for Linux and Windows.

- **Implemented**:
  - `README.md`: Complete documentation covering architecture, PC ↔ RCB-4HV serial/ICS protocol, Linux (Arch `uucp` & Ubuntu `dialout` + `udev`) and Windows 10/11 (KO Driver) installation, simulation quick start, safe hardware connection, servo/sensor calibration, motion composition, emergency stop & safety precautions, troubleshooting, and remaining physical verification items.
  - Verified `LICENSE` (MIT) and `.gitignore` coverage.
  - Verified editable package installation (`khr4 0.1.0`), full `pytest` suite (74 passed, 100% statement and branch coverage), and all three `examples/` scripts in simulation mode.
- **Exit Criteria**: Full test suite passes, documentation is complete and accurate, and all hardware prerequisites are clearly documented.
