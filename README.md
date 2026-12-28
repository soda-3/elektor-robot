# Elektor Robot

ESP-IDF 5.5.1 C++ firmware for the ESP32-S3 Elektor Mini-Wheelie. The robot balances using an MPU6050 and a pitch PID. A phone dashboard sends drive commands over secure WebSockets (WSS). Wheel encoders adjust the requested lean, and PlotJuggler can display live telemetry over home Wi-Fi.

> **Before powering on**
> Balancing starts automatically after calibration, network startup and IMU setup. Secure the chassis with both wheels raised for bench work. USB alone can turn the wheels. To remove power completely, switch off the battery and disconnect USB.
>
> **Driving limits**
> Automatic obstacle blocking is disabled. The motors do not shut down automatically after a fall. A sustained Forward or Reverse command can accelerate the robot until it falls. Use short presses in a clear area and keep the power switch accessible.

## Install or update

- **New 16 MB Mini-Wheelie** — Download `elektor-factory.bin` from [Releases](https://github.com/soda-3/elektor-robot/releases/latest) and follow the [first USB installation guide](FOTA.md#first-usb-installation). The merged image **erases Wi-Fi and calibration data**.
- **Already running FOTA** — Use **STOP MOTORS → Firmware → Check for updates** on home Wi-Fi. The dashboard retrieves the signed update and preserves the device identity and calibration.

## Phone controls

1. **Home Wi-Fi** — Join the same network as the robot. Open the HTTPS address shown on its LCD.
2. **Direct connection** — If the robot shows a QR code, scan it to join the WPA2 **Elektor-Robot** access point (AP). Stay connected even without internet access. Open [https://192.168.4.1](https://192.168.4.1). The QR code joins Wi-Fi only. The AP accepts one device at a time.
3. Verify the certificate as described under [Credentials and build](#credentials-and-build). Wait for the dashboard to report a drive connection.
4. Hold one arrow to move or turn. Release to return to **neutral balance**. The robot needs space to slow down. Opening another dashboard takes over the session and cancels the previous hold.

**STOP MOTORS** disables both motors and ends balancing. Support the chassis first. Reset the ESP32 to resume. A neutral command keeps balancing active.

### Wi-Fi setup

Support the robot and press **STOP MOTORS** before opening **Wi-Fi settings**. Changing networks ends the session. The motors remain off until reset.

- **Connect and save** selects a protected 2.4 GHz network. Scan or type the exact network name and enter its password. Join the same network on your phone and open the HTTPS address shown on the robot. A failed join returns to the AP and leaves the previous saved network intact.
- **Forget home Wi-Fi** deletes the saved home profile and starts Elektor-Robot. If the router is unavailable, use the fallback AP to do this.
- **Generate new Elektor password** replaces the random 16-character AP password. In AP mode, forget the old phone entry and scan the new QR. In home mode, the new QR becomes visible next time AP mode starts.
- The home dashboard has **no login**. Anyone with network access to the robot can drive, stop motors or change Wi-Fi settings. Use a trusted LAN without isolation between the phone and robot. Do not expose the dashboard to the internet.

At startup the robot allows up to 20 seconds to join the saved home network and obtain an IP address. If there is no saved network or the connection fails, it starts the AP. The dashboard server must start before balancing. No phone connection is required. If the home link drops, the robot cancels phone motion and switches to the AP. It stays there until reset or a manual network change.

### Credentials and build

The two 3 MiB app slots share the original NVS partition for Wi-Fi settings and calibration. See [Firmware updates](FOTA.md) before building or changing the partition table. The AP password is generated on first use. Wi-Fi credentials are stored unencrypted in flash. Keep the LCD QR code and device flash dumps private. A wireless update preserves these settings.

Both network modes use a self-signed HTTPS certificate. On first dashboard startup, the robot generates a unique P-256 key and certificate in the separate identity partition. Existing robots reuse their saved pair. Compare the fingerprint shown by your browser with the `Dashboard certificate SHA-256` line in the USB serial log before entering credentials. A self-signed certificate can still trigger a browser trust warning.

The browser renews a held command over WSS at `/drive`. If the connection closes or renewals lapse for 450 ms, the firmware requests neutral. Status polling and Wi-Fi settings use HTTPS separately. The project requires `CONFIG_HTTPD_WS_SUPPORT=y` in `sdkconfig`. Bluetooth and Dabble are outside this build.

### Dashboard and LCD

| Reading | Meaning |
| --- | --- |
| Tilt | DMP pitch relative to the calibrated 178° upright target |
| Motor supply | INA219 reading updated about once a second. With USB alone the reading may be around 4.7 V. |
| Front distance | Latest ultrasonic reading in centimetres, displayed to one decimal place |
| Forward drive | Whether the controller currently permits a forward command |

The dashboard polls about every 300 ms. A dash means the reading is unavailable. The LCD displays motor supply, Wi-Fi connection and robot state. Voltage is informational. The firmware does not estimate battery percentage or enforce a low-voltage cutoff.

### Front obstacle detection

**Distance display only.** The front ultrasonic task still measures distance. The 50 cm detection and 60 cm clearance thresholds are used for sensor state and logging. With `obstacle_protection_enabled = false` in `components/robot_app/robot_app.cpp`, these thresholds do not cancel driving commands. An allowed command does not indicate a clear path. There is no rear sensor.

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

First-time setup requires the signing public key, rollback bootloader and partition layout. Follow [FOTA.md](FOTA.md) before flashing.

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
| `W 65 255 255` | Example that saves a minimum of 65 and equal wheel factors. This overwrites the current calibration. |
| `S` | Cancel the current calibration run |
| `Q` | Exit calibration with motors off. Switch off the battery and reset to return to normal startup. |

The tested robot loads **minimum PWM 65, left multiplier 0.920 and right multiplier 1.000** from NVS. These values are specific to this robot. Confirm them in the startup log after flashing. A Git checkout alone cannot reproduce another robot’s NVS settings.

## Balance and drive

| Serial key | Action |
| --- | --- |
| **F** / **B** | Forward / reverse |
| **L** / **R** | Turn left / right after startup |
| **N** | Return to neutral balance |

Serial directions stay active until replaced or cancelled. Send **N** to return to neutral. The phone’s 450 ms renewal timeout applies only to phone commands.

GPIO 6 signals new MotionApps 2.0 packets from the MPU6050 digital motion processor (DMP). Core 1 runs the balance loop with a 10 ms PID interval. Core 0 handles the front sensor, live status and telemetry. The motors use 1 kHz, 8-bit PWM.

| Setting | Tested value |
| --- | --- |
| Balance gains | Kp 22, Ki 40, Kd 2 |
| Upright reference | 178° |
| Forward / reverse base target | 180° / 176° |
| Encoder update interval | 50 ms |
| Speed correction | −0.02° per average wheel RPM, limited to ±1° |
| Phone steering | Start at 178° and apply opposite 40-count adjustments before motor calibration |

### How encoder feedback affects motion

The controller averages signed left and right wheel speeds. In Neutral, Forward and Reverse, it adds the same correction to the base target. Turning clears the correction. The pitch PID converts the difference between target and measured pitch into a motor command. Steering, minimum PWM and wheel multipliers are applied separately.

```text
mean_rpm   = (left_rpm + right_rpm) / 2
correction = clamp(-0.02 × mean_rpm, -1°, +1°)
target     = base_target + correction
```

| Example | Base | Correction | PID target |
| --- | ---: | ---: | ---: |
| Stationary in neutral | 178° | 0° | 178° |
| Forward at +30 RPM | 180° | −0.6° | 179.4° |
| Release at +30 RPM | 178° | −0.6° | 177.4° |
| Reverse at −30 RPM | 176° | +0.6° | 176.6° |

**50 RPM is the correction threshold, not a speed limit.** Above +50 RPM, holding Forward still requests 179°, one degree ahead of upright. The equivalent reverse target is 177°. The controller does not track a requested RPM. If an encoder read fails, the correction clears and the base target remains active.

The firmware keeps the last pitch after a failed IMU read and resets the FIFO on overflow. If the robot falls, the wheels may keep spinning. Disconnect power before handling it.

## PlotJuggler telemetry

The robot streams JSON over UDP on home Wi-Fi when encoders are available. The sender runs independently of the balance loop and uses the latest queued sample. Its nominal period is 20 ms. It does not stream in AP mode.

1. Check `destination` and `port` in [robot_telemetry.cpp](components/robot_telemetry/robot_telemetry.cpp). The tested receiver was `192.168.1.147:9870`. Set the receiver address to your computer’s LAN address and rebuild if it differs.
2. On the receiving computer, start PlotJuggler. With the ROS 2 package installed, run `ros2 run plotjuggler plotjuggler`.
3. Select **UDP Server**, choose JSON and listen on port **9870**. Allow incoming UDP on that port from the robot.
4. Start streaming before loading a saved layout so the series names are available. For longer runs, increase the buffer before testing and export the recording to CSV.

| Plot | Fields | Interpretation |
| --- | --- | --- |
| Direction | `command` | Neutral 0, Forward +1, Reverse −1, Left −2, Right +2 |
| Balance | `tilt`, `target` | Degrees relative to 178°. A displayed target of +2° means 180° internally. |
| PID | `pid_p`, `pid_i`, `pid_d`, `pid_output` | Signed contributions and limited output before motor mapping |
| Motors | `pwm_left`, `pwm_right` | Signed commands after steering and calibration |
| Wheel speed | `rpm_left`, `rpm_right` | Independently sampled encoder speeds. Instantaneous values can differ from the 50 ms control estimate. |
| Power | `voltage` | Motor supply in volts |

The command trace shows the direction accepted by the controller. Compare it with wheel RPM to check actual wheel response.

## Project structure

| Path | Purpose |
| --- | --- |
| `main/` | ESP-IDF entry point |
| `components/robot_app/` | Startup, calibration, drive commands and background tasks |
| `components/robot_hardware/` | Board pins, sensors, motors and LCD |
| `components/robot_control/` | Balance PID, steering and wheel-speed estimation |
| `components/robot_remote/` | Wi-Fi management, credential storage, HTTPS dashboard and WSS driving |
| `components/robot_telemetry/` | UDP JSON sender for PlotJuggler |
| `.devcontainer/` | VS Code container configuration |

## Configuration and versioning

- `sdkconfig`: tracked ESP-IDF project configuration.
- `dependencies.lock`: resolved managed-component versions.
- Top-level `CMakeLists.txt`: firmware version defined through `PROJECT_VER`.
- Git tag `v0.1.0`: the earlier startup-check and LCD-logging milestone.

Local builds default to `0.1.0`. Release builds use the Git tag without the leading `v`.

Build output, downloaded managed components, and original firmware backups are excluded from Git. Keep the original firmware backup separately.

## Validation

The tested robot balanced independently and responded to phone commands. Short Forward and Reverse presses worked better with the ±2° base offset and ±1° encoder correction than with the smaller offsets tested. Prolonged driving can still cause a fall.

After flashing, check the following before floor testing.

1. With wheels raised, confirm the stored IMU offsets and motor calibration load, and verify the dashboard address and telemetry destination in the serial log.
2. Verify the LCD and command trace follow short arrow presses and return to neutral on release. Confirm that disconnecting the dashboard cancels a held command.
3. Support the chassis and test **STOP MOTORS**. Reset to resume.
4. Test on battery power with USB disconnected in an open area. Start in neutral, then use brief Forward and Reverse presses. Check that speed decreases on release. Stop the test if the robot accelerates unexpectedly.

## License

See [LICENSE](LICENSE).
