# Elektor Robot

C++ firmware for the Elektor Mini-Wheelie self-balancing robot, built with ESP-IDF on an ESP32-S3.

The project integrates sensor calibration, tilt estimation, motor control, wheel encoder feedback, startup diagnostics, and LCD logging. Self-balancing control and Wi-Fi phone control are the next development stages.

## Current status

Implemented and tested on the robot:

- Startup checks (POST), with results displayed on the LCD and USB serial terminal.
- Motor outputs disabled during startup and diagnostic monitoring.
- ST7789 LCD with scrolling logs using LVGL.
- Shared I2C communication with the MPU6050 and INA219.
- MPU6050 identity verification and sensor configuration.
- Six-position accelerometer calibration with matrix correction saved in flash through NVS.
- Gyroscope bias calibration at startup.
- Tilt estimation combining accelerometer and gyroscope readings.
- Signed PWM motor control, with both motors tested in both directions.
- Quadrature encoder counting, with forward rotation positive for both wheels.
- Wheel-speed calculation in counts per second and RPM.
- Ultrasonic distance measurement.
- INA219 motor-supply voltage measurement.
- Startup voltage validation against a 10.50 V minimum.
- Firmware version reported at startup.

The current application runs diagnostic monitoring and leaves the motors disabled. Motor actuation was verified separately using a temporary test routine.

Self-balancing and phone-controlled driving are not implemented yet.

## Hardware

- ESP32-S3 with 16 MB flash and 8 MB embedded PSRAM. PSRAM is not currently enabled in the project configuration.
- MPU6050 accelerometer and gyroscope.
- INA219 voltage/current monitor. The firmware currently reads supply voltage only.
- ST7789 LCD.
- Trigger/Echo ultrasonic sensor.
- Two DC motors with quadrature encoders.
- L298P motor driver.

Motor A is the right wheel; motor B is the left wheel.

Pin assignments are defined in `components/robot_hardware/include/robot_board.hpp`.

### Encoder resolution

Wheel-speed calculations use **1,320 counts per wheel revolution** with quadrature ×4 decoding.

Manual measurements over five wheel revolutions produced:

- Right wheel: 6,598 counts, or 1,319.6 counts per revolution.
- Left wheel: 6,585 counts, or 1,317.0 counts per revolution.

The selected value is consistent with these measurements. The exact encoder resolution and gearbox ratio of the supplied motor variant have not been independently confirmed from the kit specifications.

## Development setup

The development workflow uses VS Code Remote SSH to an Ubuntu workstation, with the project opened in a Dev Container.

- Docker image: `espressif/idf:v5.5.1`
- ESP-IDF target: `esp32s3`
- Container workspace: `/workspaces/elektor-robot`
- USB serial device passed into the container: `/dev/ttyUSB0`

Connect the robot through its USB-to-serial port. On the tested robot, this is the USB connector farther from the microSD slot and enumerates as a CH340 converter.

Confirm the device on the Ubuntu host because serial device numbering can change.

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

Exit the monitor with **Ctrl+]**.

Reset the ESP32 from the monitor with **Ctrl+T**, then **Ctrl+R**.

## Startup and diagnostic monitoring

Keep the robot supported with the wheels clear of the surface. Place a suitable target in front of the ultrasonic sensor and keep the robot stationary during gyroscope calibration.

Startup checks configure the motor outputs as disabled, initialize the hardware, and check sensor communication and motor-supply voltage.

On USB power with the battery switch off, the measured motor supply is approximately 4.7 V. The firmware reports that the supply is below the driving threshold but continues diagnostic monitoring with the motors disabled.

With sufficient battery voltage, the startup output includes:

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

Distances, voltages, and timestamps vary. Encoder setup confirms that the counters were configured; wheel movement is verified separately. A missing ultrasonic echo can mean no suitable target is present and does not by itself establish a sensor fault.

### Calibration

When a saved accelerometer calibration exists, the firmware offers a ten-second window to press **R** and repeat calibration. Otherwise, it starts the guided six-position calibration.

A successful calibration replaces the saved accelerometer correction in NVS. It is loaded on subsequent boots.

Gyroscope bias calibration runs at every startup. Keep the robot stationary when prompted.

### Live monitoring

After calibration, the application reports:

- Estimated tilt, accelerometer-derived tilt, and angular velocity.
- Accumulated encoder counts for both wheels.
- Wheel speed in RPM.

Forward wheel rotation produces positive counts and RPM; backward rotation produces negative values. Counts retain accumulated rotation, while RPM returns to zero when the wheels stop.

The monitoring loop targets a 10 ms period. Wheel speed is calculated approximately every 50 ms, and diagnostic results are logged approximately every 500 ms.

## Current safety behaviour

The current diagnostic application does not enable the motors, including after POST passes.

The startup supply threshold is **10.50 V**. This is an operating threshold, not a measurement of remaining battery percentage.

Continuous battery monitoring, fall detection, driving safeguards, and connection-loss handling remain to be implemented. The firmware does not currently switch off battery power.

## Project structure

```text
main/                       ESP-IDF application entry point
components/robot_app/       Startup, calibration workflow, and diagnostics
components/robot_hardware/ Board pins, sensor interfaces, motors, and display
components/robot_control/  Tilt estimation and wheel-speed calculations
components/robot_remote/   Reserved for phone control
.devcontainer/             Container configuration
```

## Configuration and versioning

- `sdkconfig`: tracked ESP-IDF project configuration.
- `sdkconfig.defaults.robot-lcd`: LCD-related defaults. Existing `sdkconfig` settings take priority.
- `dependencies.lock`: resolved managed-component versions.
- Top-level `CMakeLists.txt`: firmware version defined through `PROJECT_VER`.
- Git tag `v0.1.0`: the earlier startup-check and LCD-logging milestone.

The current branch includes calibration, tilt estimation, motor control, and encoder RPM monitoring beyond the `v0.1.0` tag. The configured firmware version remains `0.1.0`.

Build output, downloaded managed components, and original firmware backups are excluded from Git. Keep the original firmware backup separately.

## Next milestones

- Balance controller implementation, tuning, and hardware testing.
- Encoder feedback integration into motion control.
- Runtime battery monitoring, fall detection, and sensor fault handling.
- Local Wi-Fi phone control with authentication and connection-loss handling.
- Ultrasonic obstacle protection during manual driving.
- LCD operating status for battery, connection, and robot state.
- Integration testing and documentation.

Autonomous navigation and wander mode are outside the project scope.

## License

See [LICENSE](LICENSE).
