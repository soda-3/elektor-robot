# Elektor Robot

C++ firmware for the Elektor Mini-Wheelie self-balancing robot, built with ESP-IDF on an ESP32-S3.

The firmware uses the MPU6050 Digital Motion Processor (DMP), an angle PID, and signed motor PWM for balancing. It also includes USB serial drive controls and startup hardware checks.

## Current status

The Elektor DMP baseline is implemented. Local checks passed for calibration, FIFO handling, PID calculations, and motor commands. The ESP-IDF build and powered testing of this baseline are pending.

**Balancing starts automatically after DMP setup.** Secure the robot with both wheels clear of the floor before flashing, resetting, or powering it on. Use the battery switch to stop a powered test and disconnect USB if it is also supplying power.

## Hardware

- ESP32-S3 with 16 MB flash and 8 MB embedded PSRAM. PSRAM is not currently enabled in the project configuration.
- MPU6050 accelerometer and gyroscope.
- INA219 voltage/current monitor. The firmware currently reads supply voltage only.
- ST7789 LCD.
- Trigger/Echo ultrasonic sensor.
- Two DC motors with quadrature encoders.
- L298P motor driver.

Motor A is the right wheel. Motor B is the left wheel.

Pin assignments are defined in `components/robot_hardware/include/robot_board.hpp`.

### Encoder resolution

Wheel-speed calculations use **1,320 counts per wheel revolution** with quadrature ×4 decoding.

Manual measurements over five wheel revolutions produced:

- Right wheel: 6,598 counts, or 1,319.6 counts per revolution.
- Left wheel: 6,585 counts, or 1,317.0 counts per revolution.

The selected value is consistent with these measurements. Encoder counts and wheel speed are available in the firmware components for future motion control. The balance loop uses DMP pitch.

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

For the existing offline configuration with cached components, run the build with the component manager disabled.

```bash
IDF_COMPONENT_MANAGER=0 idf.py build
```

With both wheels raised, flash and open the serial monitor. Apply the same environment prefix when using the offline configuration.

```bash
idf.py -p /dev/ttyUSB0 flash monitor
```

Exit the monitor with **Ctrl+]**.

Reset the ESP32 from the monitor with **Ctrl+T**, then **Ctrl+R**.

## Startup and calibration

Startup configures the motors, checks the MPU6050 identity, and reports the motor-supply voltage when the INA219 is available. The voltage reading is informational. The LCD initializes at startup, and the calibration and startup messages appear in the USB serial monitor.

On first boot with this baseline, the firmware waits for calibration. When offsets are already saved, it allows ten seconds to press **R** to recalibrate before loading them and starting balance.

1. Leave the motor battery off and keep both wheels clear. Position the robot so the IMU sits horizontal with its **Z axis pointing up**. Elektor recommends letting the sensor warm up for 5–10 minutes.
2. Keep the robot still and press **C** in the serial monitor. The quick PI pass prints sets of six numbers on lines beginning with `Quick offsets`.
3. Keep it still until the independent search finishes and prints a `Search offsets` line. The search can take several minutes.
4. Copy just the six numbers from the set you choose. Paste them into the serial monitor, separated by spaces, and press **Enter**. The order is accelerometer X, Y, Z, then gyroscope X, Y, Z.
5. Wait for `Selected IMU offsets: SAVED`. The firmware writes the selected values into the MPU6050 before enabling the DMP. Subsequent boots load the same values from flash.

Calibration targets zero on the three gyro axes and **(0, 0, +1 g)** on the accelerometer. It uses 100 kHz I2C. The firmware then switches to 400 kHz I2C and resets the MPU6050 before configuring the DMP.

## Balance and drive

| Serial key | Action |
| --- | --- |
| **F** | Drive forward |
| **B** | Drive backward |
| **L** | Turn left |
| **R** | Turn right after startup |
| **N** | Return to upright balance |

A direction stays selected until another command is sent. **N** requests upright balance and keeps the controller active. Use the physical power controls to stop.

GPIO6 signals new MotionApps 2.0 packets. The controller reads the FIFO in order and checks the **10 ms** PID interval while waiting for data. It uses **180°** as the upright pitch target, shifts it by **±2°** for forward and backward motion, and adjusts one wheel by **40 PWM counts** for turning. Motor PWM runs at **1 kHz** with **8-bit** resolution.

The controller continues using the last pitch after a failed IMU transfer and resets the FIFO on overflow. A failed motor write is retried on the next update. The control loop runs on core 1 with a 1 ms FreeRTOS tick. Core 1's idle-task watchdog is disabled for continuous polling. Core 0's idle-task watchdog stays enabled.

## Project structure

```text
main/                       ESP-IDF application entry point
components/robot_app/       Startup, calibration, and USB serial controls
components/robot_hardware/ Board pins, sensor interfaces, motors, and display
components/robot_control/  Balance PID and wheel-speed calculations
.devcontainer/             Container configuration
```

## Configuration and versioning

- `sdkconfig`: tracked ESP-IDF project configuration.
- `dependencies.lock`: resolved managed-component versions.
- Top-level `CMakeLists.txt`: firmware version defined through `PROJECT_VER`.
- Git tag `v0.1.0`: the earlier startup-check and LCD-logging milestone.

The configured firmware version remains `0.1.0`.

Build output, downloaded managed components, and original firmware backups are excluded from Git. Keep the original firmware backup separately.

## Next milestones

- Build, flash, and validate the Elektor balance baseline on the robot.
- Encoder feedback integration into motion control.
- Runtime battery monitoring, fall detection, and sensor fault handling.
- Local Wi-Fi phone control with authentication and connection-loss handling.
- Ultrasonic obstacle protection during manual driving.
- LCD operating status for battery, connection, and robot state.
- Integration testing and documentation.

Autonomous navigation and wander mode are outside the project scope.

## License

See [LICENSE](LICENSE).
