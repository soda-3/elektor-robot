# Elektor firmware updates over Wi-Fi

A stable Git tag such as `v0.2.0` starts the release workflow. A normal push to main does not publish firmware. The robot stays on its current version until you choose to install an update. Firmware checks are on demand to avoid competing with WSS and balancing for memory.

## First USB installation

For a fresh Elektor Mini-Wheelie with an ESP32-S3 and 16 MB flash, use the [official release assets](https://github.com/soda-3/elektor-robot/releases/latest).

| Asset | Use |
| --- | --- |
| `elektor-factory.bin` | First USB installation at offset 0x0 |
| `elektor.hdr` | Signed release metadata checked by the dashboard |
| `elektor.ota` | Signed update for an existing robot |

**Already using wireless updates?** Skip to [Install on home Wi-Fi](#install-on-home-wi-fi). Flashing the merged factory file overwrites the bootloader, partition table, calibration, Wi-Fi settings, both app slots and boot selection. It ends just before the identity partition. Use it only on a fresh board. Back up existing data before repurposing any device.

1. Secure both wheels off the ground, switch off the battery and connect USB. USB alone can turn the wheels. Close other serial monitors.
2. Download `elektor-factory.bin`. Compare its SHA-256 with the digest displayed on GitHub. This checks download integrity. The raw USB image does not carry the dashboard OTA signature.
3. With Python and esptool 4.x installed, run these commands from the download folder. Replace the example serial port as needed.

   ```bash
   sha256sum elektor-factory.bin
   python3 -m esptool --chip esp32s3 --port /dev/ttyUSB0 write_flash 0x0 elektor-factory.bin
   python3 -m serial.tools.miniterm /dev/ttyUSB0 115200
   ```

4. Follow [startup and calibration](README.md#startup-and-calibration). When the dashboard first starts, the robot generates its own HTTPS identity. Compare the SHA-256 fingerprint in the serial log with your browser. After a reset the fingerprint should remain unchanged. The identity is stored unencrypted in flash. Protect physical access to the robot and any flash backups.

## Build from source

The checked-in configuration and release verification key support local builds without the maintainer's private signing key. Use the [ESP-IDF 5.5.1 build instructions](README.md#build-flash-and-monitor). To produce the same merged layout after building, run the following from the project root.

```bash
(cd build && python -m esptool --chip esp32s3 merge_bin -o elektor-factory.bin @flash_args)
```

The merged file includes the bootloader, partition table, firmware and OTA initialization data. It contains blank padding between sections. No device key is generated during compilation. Existing robots retain their HTTPS key when updated through FOTA.

## Publish a release

Review the workflow and restrict who can push version tags or change release code. Anyone able to run modified workflows with signing credentials can authorize firmware. On a trusted development machine authenticated to the repository with GitHub CLI, add the repository Actions secret once. Never paste the private key in chat or commit it.

```bash
gh secret set ELEKTOR_SIGNING_KEY --repo soda-3/elektor-robot < ~/.config/elektor/release.pem
```

For a new release, tag a reviewed commit with a version above the installed version. For example, after 0.2.1 use the following.

```bash
git tag v0.2.2
git push origin v0.2.2
```

The tag sets PROJECT_VER in the temporary CI checkout. The root CMakeLists.txt should still contain the original single-line `set(PROJECT_VER "0.1.0")` or an equivalent version line. The workflow checks the built version and project name before publishing. Use increasing stable versions with up to four digits per part. Do not reuse a tag. Local USB builds use the version in your local CMakeLists.txt.

## Install on home Wi-Fi

1. Secure the robot on a stand, keep stable power connected, open the dashboard and press **STOP MOTORS**. Wait until it reports stopped. Use **Firmware**.
2. Select **Check for updates**. The robot fetches the signed version header from the latest public [GitHub release](https://github.com/soda-3/elektor-robot/releases). It needs internet access, DNS and time synchronization. No GitHub credentials are stored on the robot.
3. Confirm the displayed version. Enter the six-digit LCD code within two minutes, then select **Install and restart**. Do not interrupt power. The dashboard may pause during download. A failed check can be retried after five seconds.
4. Wait for the LCD to show motors off, reload the dashboard and check the installed version. The first update boot skips the calibration menu. After successful startup checks the motors remain off until a separate physical reset. The following boot resumes normal automatic balancing. Keep the wheels raised through verification.

## Recovery and limits

The signed header covers the Elektor package identifier, release version, size and SHA-256 digest. The device requires a newer version and validates the signature, digest and ESP image before switching slots. Only the app is updated. Bootloader, partition table and key changes require separate planning. This is application-level verification without hardware Secure Boot or hardware anti-rollback.

An incomplete transfer leaves the running slot selected. A trial boot that exits early requests rollback. A reset before confirmation lets the ESP-IDF bootloader roll back. A hang may require a physical reset. The saved stop flag also holds motors off on the first rollback boot. Check the version after reconnecting. Startup checks cover motor initialization, encoders, IMU calibration presence, network/dashboard startup including fallback AP, and DMP startup. They cannot detect poor driving or balancing after confirmation. Keep a known-good USB build for recovery.

Validate on the bench before driving. Check that the controls are unavailable while balancing, a wrong code fails, the signed update installs, the saved calibration and Wi-Fi remain, and rechecking the same version is rejected. Test a deliberately failed trial only on a secured development board with USB recovery available.

[ESP-IDF OTA reference](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/system/ota.html) · [GitHub Releases](https://docs.github.com/en/rest/releases/releases)
