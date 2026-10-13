# Elektor Robot

C++ firmware for the Elektor Mini-Wheelie self-balancing robot, built with ESP-IDF on an ESP32-S3. This is a learning project focused on embedded robotics, sensor integration, control, and safety.

## Current milestone: v0.1.0

The firmware runs startup checks (POST), displays their results on the robot's LCD and the USB serial terminal, and leaves the motors disabled.

Verified on the robot:

- Motor enable pins configured LOW at startup.
- LCD initialization and rolling log display using LVGL.
- Shared I2C bus initialization.
- MPU6050 identity check.
- Ultrasonic distance reading, with readings changing as the target moves.
- INA219 connection and motor-supply voltage reading.
- Startup voltage validation against a 10.50 V minimum.
- Firmware version printed at startup.

POST passing does not enable the motors. The robot does not balance or drive with this firmware yet.

## Hardware

- ESP32-S3 with 16 MB flash and 8 MB embedded PSRAM; PSRAM is not currently enabled in the project configuration.
- MPU6050 accelerometer and gyroscope.
- INA219 voltage/current monitor; the firmware currently reads supply voltage only.
- ST7789 LCD.
- Trigger/Echo ultrasonic sensor.
- Two DC motors with encoders and an L298P driver.

Pin definitions are kept in `components/robot_hardware/include/robot_board.hpp`.

## Development setup

The current workflow uses VS Code Remote SSH to an Ubuntu workstation, with the project opened in a Dev Container.

- Docker image: `espressif/idf:v5.5.1`
- ESP-IDF target: `esp32s3`
- Container workspace: `/workspaces/elektor-robot`
- USB serial device passed into the container: `/dev/ttyUSB0`

Connect the robot using its USB-to-serial port. On the verified robot, this enumerates as a CH340 converter and is the USB connector farther from the microSD slot. Confirm the device on the Ubuntu host; serial device numbering can change.

The current Dev Container configuration requires `/dev/ttyUSB0` to exist before the container starts.

## Build, flash, and monitor

Run these commands inside the Dev Container, from the project directory.

If the ESP-IDF environment is not already active:

```bash
source /opt/esp/idf/export.sh
```

Build the firmware:

```bash
idf.py build
```

Flash and open the serial monitor:

```bash
idf.py -p /dev/ttyUSB0 flash monitor
```

Exit the monitor with **Ctrl+]**. Reset the ESP32 from the monitor with **Ctrl+T**, then **Ctrl+R**.

## Startup test

Keep the wheels supported and place a flat target in front of the ultrasonic sensor.

Sensor checks can run on USB power with the battery switch off. In this state, the motor supply reads approximately 4.7 V, so POST reports that the supply is below the driving threshold.

With the battery switched on and sufficient voltage, the expected application output is similar to:

```text
Firmware version: 0.1.0
POST started
Motor disable configuration: PASS
Display setup: PASS
I2C setup: PASS
IMU identity: PASS
Ultrasonic response: PASS (40.0 cm)
Voltage monitor connection: PASS
Motor supply voltage: PASS (12.20 V; minimum 10.50 V)
POST passed; motors remain disabled
```

Distances and voltages vary. A missing ultrasonic echo can mean no suitable target is present; it does not by itself establish a sensor fault.

The voltage check runs once at startup. Continuous battery monitoring and runtime protection are not implemented yet.

## Project structure

```text
main/                       ESP-IDF application entry point
components/robot_app/       Startup sequence and application coordination
components/robot_hardware/ Board pins, sensor interfaces, motors, and display
components/robot_control/  Reserved for balancing and motion control
components/robot_remote/   Reserved for phone control
.devcontainer/              Container configuration
```

## Configuration and versioning

- `sdkconfig`: current complete ESP-IDF configuration, tracked for this milestone.
- `sdkconfig.defaults.robot-lcd`: LCD-related defaults. Existing `sdkconfig` settings take priority.
- `dependencies.lock`: resolved managed-component versions.
- Top-level `CMakeLists.txt`: firmware version defined by `PROJECT_VER`.
- Git tag `v0.1.0`: verified startup-check milestone.

Build output, downloaded managed components, and original firmware backups are excluded from Git. Keep the original firmware backup separately.

## Next milestones

- Live IMU readings, calibration, and tilt estimation.
- Motor PWM and encoder feedback.
- Balance control and tuning.
- Runtime battery, fall, sensor, and connection safeguards.
- Secured local Wi-Fi phone control.
- Ultrasonic obstacle guard during manual driving.
- Operational LCD status and project documentation.

Autonomous navigation and wander mode are outside this project's scope.

## License

See [LICENSE](LICENSE).
