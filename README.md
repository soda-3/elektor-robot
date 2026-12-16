# Elektor Robot

C++ firmware for the Elektor Mini-Wheelie on the ESP32-S3. The robot balances automatically and accepts drive commands from a phone over home Wi-Fi, its own access point, or from a USB serial monitor.

**Balancing starts automatically after calibration, network startup and DMP setup.** For bench work, secure the chassis with both wheels clear of the surface. USB alone can power the wheels on this robot. Disconnect USB and switch off the battery to remove power completely.

## Phone controls

1. On first boot, forget any old **Elektor-Robot** entry on the phone. Scan the LCD Wi-Fi QR code to join the WPA2 access point. Stay connected even if the phone reports no internet. One device can join at a time.
2. Open [the direct dashboard](http://192.168.4.1) or use the address on the LCD. The QR joins Wi-Fi only. A replacement phone can scan the same code after the old phone disconnects.
3. Hold one arrow to drive or turn. Release it to return to neutral balance. Allow space for slowing down. Opening a new dashboard takes over the session and cancels the previous hold.

### Wi-Fi setup

Support the robot and press **STOP MOTORS** before opening **Wi-Fi settings**. Changing networks ends the session. The motors remain off until reset.

- **Connect and save** selects a protected 2.4 GHz network. Scan or type the exact network name and enter its password. Join the same network on your phone and open the HTTPS address shown on the robot. A failed join returns to the AP and leaves the previous saved network intact.
- **Forget home Wi-Fi** deletes the saved home profile and starts Elektor-Robot. If the router is unavailable, use the fallback AP to do this.
- **Generate new Elektor password** replaces the random 16-character AP password. In AP mode, forget the old phone entry and scan the new QR. In home mode, the new QR becomes visible next time AP mode starts.
- The home dashboard has **no login**. Anyone with network access to the robot can drive, stop motors or change Wi-Fi settings. Use a trusted LAN without isolation between the phone and robot. Do not expose the dashboard to the internet.

At normal startup the network task makes one attempt with saved credentials, allowing up to ten seconds for an address. Otherwise it starts Elektor-Robot. The dashboard must start before balancing. No phone is required. If the router drops during use, the phone command returns to neutral and balancing continues. The AP stays active until reboot or a manual change. The robot does not poll for the router.

### Credentials and build

This version uses the original ESP-IDF single large app layout and stores Wi-Fi settings in the default NVS partition. The first boot creates a fresh Elektor password and removes the old AP password entry. IMU and motor calibration are left alone. Passwords are stored unencrypted. Anyone with a full flash dump could read them. Keep dumps and the LCD QR private. If you tried the separate encrypted partition build, this version neither imports nor wipes its old data. Set up home Wi-Fi again.

The build uses OpenSSL to create a self-signed HTTPS certificate and private key in the build directory. Keep the build output and firmware binary private. The browser may warn about the certificate on home Wi-Fi. Check its SHA-256 fingerprint against this local command before trusting it. If you cannot verify it, use the direct AP on a trusted device. Rebuilding from a clean build directory generates another certificate.

```bash
openssl x509 -in build/esp-idf/robot_remote/robot_cert.pem -noout -fingerprint -sha256
```

The direct AP uses HTTP inside the password-protected wireless link. Only enter home credentials while connected directly to your robot or through a verified home HTTPS connection.

The phone renews a held command. The robot requests neutral when the Wi-Fi client disconnects or a held command goes 450 ms without renewal. Press **STOP MOTORS** to disable both motors. Support the robot first because it will lose balance. Reset the ESP32 to resume.

### Dashboard and LCD

| Reading | Meaning |
| --- | --- |
| Tilt | DMP pitch relative to the calibrated 178° upright target |
| Motor supply | INA219 reading updated about once a second. With USB alone the reading may be around 4.7 V. |
| Front distance | Latest ultrasonic reading in centimetres, displayed to one decimal place |
| Forward drive | Whether the controller currently permits a forward command |

The dashboard polls about every 300 ms. A dash means the reading is unavailable. The LCD displays motor supply, Wi-Fi connection and robot state. Voltage is informational. The firmware does not estimate battery percentage or enforce a low-voltage cutoff.

### Front obstacle detection

The robot cancels forward drive at **50 cm or closer**. After a block, it allows forward drive again at **60 cm or farther**. Between those thresholds it keeps its previous state. Release and press Forward again after an obstacle clears.

The sensor faces forward. The robot still needs space to slow down, and balance corrections can move it toward an obstacle. Reverse has no distance protection. If a measurement fails or is at least 500 ms old, the phone clears the distance. A failed measurement leaves the previous drive permission in effect. Treat an unavailable distance as unknown clearance.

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

Run these commands in the Dev Container from `/workspaces/elektor-robot`. If ESP-IDF is inactive, run `source /opt/esp/idf/export.sh` first. The component manager resolves LVGL and its ESP-IDF port using `dependencies.lock`. The first build may require network access.

```bash
idf.py reconfigure && idf.py build
```

With both wheels raised and the battery switched off, flash the firmware and open the monitor.

```bash
idf.py -p /dev/ttyUSB0 flash monitor
```

Exit with **Ctrl+]**. To reset from the monitor, press **Ctrl+T**, then **Ctrl+R**.

## Startup and calibration

During the ten-second startup selection window, press **M** for motor calibration when encoders are available or **R** to repeat saved IMU calibration. Otherwise the firmware loads saved calibration and starts balancing. An uncalibrated IMU requires the following steps.

### IMU calibration

1. Leave the motor battery off and keep both wheels clear. Position the robot so the IMU sits horizontal with its **Z axis pointing up**. Elektor recommends letting the sensor warm up for 5–10 minutes.
2. Keep the robot still and press **C** in the serial monitor. The quick PI pass prints sets of six numbers on lines beginning with `Quick offsets`.
3. Keep it still until the independent search finishes and prints a `Search offsets` line. The search can take several minutes.
4. Copy just the six numbers from the set you choose. Paste them into the serial monitor, separated by spaces, and press **Enter**. The order is accelerometer X, Y, Z, then gyroscope X, Y, Z.
5. Wait for `Selected IMU offsets: SAVED`. The firmware writes the selected values into the MPU6050 before enabling the DMP. Subsequent boots load the same values from flash.

Calibration targets zero on the three gyro axes and **(0, 0, +1 g)** on the accelerometer. It uses 100 kHz I2C. The firmware then switches to 400 kHz I2C and resets the MPU6050 before configuring the DMP.

### Motor calibration

Secure the robot with both wheels raised. Select **M** during startup, then turn on motor power. Enter one command per line in the serial monitor. PWM magnitudes use a 0–255 scale.

| Command | Purpose |
| --- | --- |
| `L 65` or `R 65` | Test whether one wheel starts. Use a negative value for reverse. |
| `R 65 50` | Start the right wheel at 65 and check whether it keeps turning at 50. This test does not save a separate holding value. |
| `C 255 255` | Compare both wheels. Use the steady counts per second to compare speed. |
| `W 65 255 255` | Save a minimum of 65 and equal wheel factors. These are the tested robot's settings. |
| `S` | Cancel the current calibration run |
| `Q` | Exit calibration with motors off. Switch off the battery and reset to return to normal startup. |

## Balance and drive

| Serial key | Action |
| --- | --- |
| **F** | Drive forward |
| **B** | Drive backward |
| **L** | Turn left |
| **R** | Turn right after startup |
| **N** | Return to upright balance |

Serial commands stay active until replaced or cancelled. Send **N** to return to neutral. The phone uses hold-to-drive controls.

GPIO 6 signals new MPU6050 MotionApps 2.0 packets. The balance loop runs on core 1 with a 10 ms PID interval and gains Kp = 22, Ki = 40 and Kd = 2. The motors use 1 kHz, 8-bit PWM. Core 0 handles the ultrasonic and live status tasks.

| Command | Controller behavior |
| --- | --- |
| Neutral | Target 178°. Every 50 ms the average wheel speed adjusts the target by −0.02° per RPM, limited to ±1°. |
| Forward / Reverse | Fixed targets of 179° and 177°. Holding a direction can increase speed. |
| Phone Left / Right | Start at the neutral angle and apply opposite 40-count steering adjustments before the calibrated motor minimum. |

The firmware uses the last pitch after a failed IMU read and resets the FIFO on overflow. There is no automatic fall shutdown. Keep the physical power controls accessible.

## Project structure

| Path | Purpose |
| --- | --- |
| `main/` | ESP-IDF entry point |
| `components/robot_app/` | Startup, calibration, drive commands and background tasks |
| `components/robot_hardware/` | Board pins, sensors, motors and LCD |
| `components/robot_control/` | Balance PID, steering and wheel-speed estimation |
| `components/robot_remote/` | Wi-Fi management, credential storage, web endpoints and phone dashboard |
| `.devcontainer/` | VS Code container configuration |

## Configuration and versioning

- `sdkconfig`: tracked ESP-IDF project configuration.
- `dependencies.lock`: resolved managed-component versions.
- Top-level `CMakeLists.txt`: firmware version defined through `PROJECT_VER`.
- Git tag `v0.1.0`: the earlier startup-check and LCD-logging milestone.

The configured firmware version remains `0.1.0`.

Build output, downloaded managed components, and original firmware backups are excluded from Git. Keep the original firmware backup separately.

## Validation

The new networking changes still require testing on hardware. Flash the full project including the partition table. Do not erase flash. With the wheels secured clear of the bench, verify the calibration loads, AP QR works and STOP MOTORS disables drive. Check a wrong password, a successful join, reboot with the router available, router loss and fallback. Verify no automatic switch back, then forget home Wi-Fi, rotate the AP password and confirm it survives reset.

### Earlier firmware

The robot has completed unsupported balance and phone driving tests. Live voltage and LCD status were verified on the robot. To check the front distance display after flashing, support the robot with both wheels raised and move a flat target in front of the sensor. Start at 70 cm, move to 45 cm, then 55 cm, then back to 70 cm. Expect Allowed, Blocked, Blocked, then Allowed. Compare the displayed distance with a ruler measured from the sensor face.

Forward and reverse speed regulation remains future work.

## License

See [LICENSE](LICENSE).
