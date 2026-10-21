# Elektor Robot

C++ firmware for the Elektor Mini-Wheelie self-balancing robot, built with ESP-IDF on an ESP32-S3.

The firmware integrates startup diagnostics, sensor calibration, tilt estimation, PD balance control, motor control, wheel encoder measurements, and LCD logging. The robot has completed a 60-second balancing test without physical support. Wheel-speed regulation and Wi-Fi phone control are the next development stages.

## Current status

Implemented and tested on the robot:

- Startup checks (POST), displayed on the LCD and USB serial terminal.
- Motor outputs disabled at startup; explicit arming and test commands required before actuation.
- ST7789 LCD with scrolling logs using LVGL.
- Shared I2C communication with the MPU6050 and INA219.
- MPU6050 identity verification and sensor configuration.
- Six-position accelerometer calibration with matrix correction saved through NVS.
- Gyroscope bias calibration at each startup.
- Tilt estimation combining accelerometer and gyroscope readings.
- Signed PWM control, with both motors verified in both directions.
- Quadrature encoder counting, with forward rotation positive for both wheels.
- Wheel-speed calculation in counts per second and RPM.
- PD balance control with motor friction compensation and an output limit.
- Arming checks, fall cutoff, runtime supply-voltage checks, and fault handling.
- Buffered control traces, transmitted over USB after the motors stop.
- Ultrasonic distance measurement.
- Firmware version reported at startup.

The current application uses a supervised, timed balancing test. Encoder measurements are available but do not yet regulate wheel speed or position. Recovery from pushes, drift reduction, and phone-controlled driving remain unfinished.

## Verified balancing milestone

On 21 October 2026, the robot completed a **60-second balancing test without being touched or physically supported**, with USB connected for the terminal. The run ended because the programmed test duration expired.

| Measurement | Recorded result |
| --- | --- |
| Active test duration | 60.003 seconds |
| Sampled tilt over the full run, including the initial lean | −4.347° to +1.987° |
| Sampled tilt in the retained final 12.8 seconds | −1.038° to +1.204° |
| Maximum sampled absolute motor PWM | 45.99% |
| Minimum sampled motor-supply voltage | 11.996 V |
| Maximum recorded control-loop interval | 20.050 ms |

Small forward and backward wheel corrections are part of balancing. This result verifies standing balance under the tested conditions; it does not establish reliable recovery from disturbances or position holding.

## Hardware

- ESP32-S3 with 16 MB flash and 8 MB embedded PSRAM. PSRAM is not currently enabled in the project configuration.
- MPU6050 accelerometer and gyroscope.
- INA219 voltage/current monitor. The firmware currently reads supply voltage only.
- ST7789 LCD.
- Trigger/Echo ultrasonic sensor.
- Two DC motors with quadrature encoders.
- L298P motor driver.

Motor A is the right wheel; motor B is the left wheel. Pin assignments are defined in `components/robot_hardware/include/robot_board.hpp`.

### Encoder resolution

Wheel-speed calculations use **1,320 counts per wheel revolution** with quadrature ×4 decoding.

Manual measurements over five wheel revolutions produced:

- Right wheel: 6,598 counts, or 1,319.6 counts per revolution.
- Left wheel: 6,585 counts, or 1,317.0 counts per revolution.

The selected value is consistent with these measurements. The exact encoder resolution and gearbox ratio of the supplied motor variant have not been independently confirmed from the kit specifications.

## Development setup

The workflow uses VS Code Remote SSH to an Ubuntu workstation, with the project opened in a Dev Container.

- Docker image: `espressif/idf:v5.5.1`
- ESP-IDF target: `esp32s3`
- Container workspace: `/workspaces/elektor-robot`
- USB serial device passed into the container: `/dev/ttyUSB0`

Connect the robot through its USB-to-serial port. On the tested robot, this is the connector farther from the microSD slot and enumerates as a CH340 converter. Confirm the device on the Ubuntu host because serial device numbering can change.

The current Dev Container configuration requires `/dev/ttyUSB0` to exist before the container starts.

## Build, flash, and monitor

Run these commands inside the Dev Container, from the project directory.

If the ESP-IDF environment is not already active:

```bash
source /opt/esp/idf/export.sh
```

Build:

```bash
idf.py build
```

Flash and open the serial monitor:

```bash
idf.py -p /dev/ttyUSB0 flash monitor
```

Exit the monitor with **Ctrl+]**. Reset the ESP32 from the monitor with **Ctrl+T**, then **Ctrl+R**.

## Startup and calibration

Support the robot and keep it stationary during gyroscope calibration. Place a suitable target in front of the ultrasonic sensor.

Startup checks configure the motor outputs as disabled, initialize the hardware, and check sensor communication and motor-supply voltage. With sufficient supply voltage, the output includes:

```text
Firmware version: 0.1.0
POST started
Motor disable configuration: PASS
Display setup: PASS
Encoder counter setup: PASS
I2C setup: PASS
IMU setup: PASS
Ultrasonic response: PASS (40.0 cm)
Voltage monitor connection: PASS
Motor supply voltage: PASS (12.20 V; minimum 10.50 V)
POST passed; motors remain disabled
```

Distances, voltages, and timestamps vary. Encoder setup confirms counter configuration; it does not verify wheel movement. A missing ultrasonic echo can mean no suitable target is present and does not by itself establish a sensor fault.

On USB power with the battery switch off, the measured motor supply is approximately 4.7 V. The application can continue calibration and monitoring, but insufficient supply voltage prevents arming.

When a saved accelerometer calibration exists, the firmware offers a ten-second window to press **R** and repeat the guided six-position calibration. Otherwise, it starts that calibration automatically. A successful calibration replaces the saved matrix in NVS; subsequent boots load it.

Gyroscope bias calibration runs at every startup. Keep the robot stationary when prompted.

## Timed balancing test

Use the battery supply and keep the USB cable slack so it does not pull on the robot. Place the wheels on a clear, level surface and support the body near upright before starting.

| Command | Action |
| --- | --- |
| **A**, then Enter | Request arming permission near upright, with adequate supply voltage. This alone does not activate the motors. |
| **T**, then Enter | Start the 60-second PD balancing test after arming. |
| **S**, then Enter | Stop the test and disable motor outputs. |

Stay ready to catch the robot during the test and before the timer expires. Timeout deliberately disables the motors, so balancing stops at that point.

After a test stops, the application prints its summary and retained trace. **Reset the robot before another test.**

### Current control settings

These settings produced the verified result and remain subject to further tuning.

| Setting | Value |
| --- | --- |
| Proportional gain, `kp` | 0.06 |
| Derivative gain, `kd` | 0.004 |
| Target tilt | 0° |
| Maximum absolute motor duty | 50% |
| Friction compensation | Add 0.20 in the command direction outside the neutral zone, then clamp |
| Raw command neutral zone | Absolute command ≤ 0.01 |
| Motor PWM frequency | 1,000 Hz |
| Nominal control-loop period | 10 ms |
| Wheel-speed update interval | Approximately 50 ms |
| Runtime supply-voltage update interval | Approximately 250 ms |

The PD controller combines tilt error and angular velocity. The result is a motor-duty command, not a requested wheel speed. Both wheels receive commands for the same travel direction, accounting for their opposite mounting orientations.

### Logging and control traces

Routine application logging to the terminal and LCD pauses during an active test to reduce interference with control timing. The LCD retains its last displayed messages.

Control samples are recorded in a 512-entry rolling RAM buffer at approximately 20–30 ms intervals, with actual timestamps. Once full, the buffer replaces its oldest samples. Summary measurements cover the full run; detailed CSV output contains the retained final portion.

After motor outputs are disabled, the firmware sends the trace directly to the USB terminal. It includes tilt, angular velocity, PD command, last applied PWM, supply voltage, encoder counts, wheel RPM, and timing information. The CSV trace is not copied to the LCD.

## Current safety behaviour

- POST passing does not activate the motors.
- Arming requires a tilt within ±5°, adequate supply voltage, and a suitable safety state.
- Motor-supply voltage below **10.50 V** prevents arming and stops an armed test when detected.
- A tilt magnitude reaching **30°** faults the armed controller and disables motor outputs.
- Invalid sensor or controller results, communication failures, motor-command failures, and excessive control delays trigger shutdown handling.
- A control interval above **100 ms** is rejected. This is a fault cutoff, not the intended operating interval.
- Operator stop and the 60-second timeout disable motor outputs.
- A latched safety fault requires a reset.

Disabling the motor outputs allows the wheels to coast; it does not apply active braking or disconnect the battery. The voltage threshold is an operating limit, not a measurement of remaining battery percentage. Independent battery protection has not been established by these firmware tests.

USB-terminal connection-loss handling and Wi-Fi command timeouts are not implemented. Ultrasonic distance is checked during startup but does not yet guard movement. The current firmware requires supervised operation.

## Project structure

```text
main/                       ESP-IDF application entry point
components/robot_app/        Startup, calibration, test coordination, and traces
components/robot_hardware/   Board pins, sensor interfaces, motors, and display
components/robot_control/    Tilt estimation, PD balance, safety, and wheel speed
components/robot_remote/     Reserved for phone control
.devcontainer/              Container configuration
```

## Configuration and versioning

- `sdkconfig`: tracked ESP-IDF project configuration.
- `sdkconfig.defaults.robot-lcd`: LCD-related defaults. Existing `sdkconfig` settings take priority.
- `dependencies.lock`: resolved managed-component versions.
- Top-level `CMakeLists.txt`: firmware version defined through `PROJECT_VER`.
- Git tag `v0.1.0`: the earlier startup-check and LCD-logging milestone.

The current firmware adds calibration, tilt estimation, motor control, encoder measurements, and balancing beyond the `v0.1.0` tag. The configured firmware version remains `0.1.0`; that earlier tag does not identify the balancing implementation.

Build output, downloaded managed components, and original firmware backups are excluded from Git. Keep the original firmware backup separately. Calibration values are stored on the robot in NVS and are not backed up by committing the source code.

## Next milestones

- Integrate wheel-speed feedback to reduce drift while balancing.
- Improve balance tuning and verify recovery from disturbances.
- Add controlled forward, backward, and turning commands.
- Implement local Wi-Fi phone control with authentication and connection-loss handling.
- Add ultrasonic obstacle protection during manual driving.
- Add LCD operating status for battery, connection, and robot state.
- Complete integration testing and operating documentation.

Autonomous navigation and wander mode are outside the project scope.

## License

See [LICENSE](LICENSE).
