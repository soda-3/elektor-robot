# Elektor firmware updates over Wi-Fi

A stable Git tag such as `v0.2.0` starts the release workflow. A normal push to main does not publish firmware. The robot stays on its current version until you choose to install an update. Firmware checks are on demand to avoid competing with WSS and balancing for memory.

## First installation

These files replace the corresponding saved baseline files. Start on a clean branch from the tested firmware. Review the changes, especially if your local build differs from commit `da7de56`. Include the hidden `.github/workflows` directory. Keep your existing project CMakeLists.txt, sdkconfig, Wi-Fi storage files and control code.

1. On **dv1**, as your regular user in `~/projects/elektor-robot`, run the setup once.

   ```bash
   python3 tools/setup_ota.py
   git diff --stat
   git status --short
   ```

   This changes the tracked sdkconfig in place and creates `components/robot_ota/release_public.pem`. Commit that **public** key. The private signing key lives at `~/.config/elektor/release.pem` outside Git. Securely back it up. Keep it off the robot and outside the container. A second build host only needs the committed public key and configured sdkconfig.

2. In the ESP-IDF 5.5.1 container, build in a new directory. Save the fingerprint of this first local build. Do not use the release flag for USB provisioning.

   ```bash
   idf.py -B build/ota-usb reconfigure
   idf.py -B build/ota-usb build
   idf.py -B build/ota-usb partition-table
   openssl x509 -in build/ota-usb/esp-idf/robot_remote/robot_cert.pem -noout -fingerprint -sha256
   ```

   Confirm NVS at 0x9000 with size 0x6000, PHY at 0xf000, app slots at 0x10000 and 0x310000, OTA data at 0x610000 and identity at 0x612000. Use this only for the 16 MB board with the original single-app layout. Back up the existing NVS privately before changing the layout. With serial monitor closed, for example, run `python -m esptool --chip esp32s3 -p /dev/ttyUSB0 read_flash 0x9000 0x6000 build/ota-usb/nvs-backup.bin`. Copy the backup outside the project to private storage.

3. Secure the chassis with **both wheels raised**. Switch off the battery. USB alone can spin the motors. The initial USB boot uses normal automatic balancing. Use a full flash so the bootloader and table change together. Do not erase flash.

   ```bash
   idf.py -B build/ota-usb -p /dev/ttyUSB0 flash monitor
   ```

   Check the IMU offsets, motor settings and home Wi-Fi. Verify the dashboard certificate against the saved fingerprint. Select **STOP MOTORS** and check that Firmware shows the installed version. Never distribute a local USB binary or its build folder. It includes the initial HTTPS private key. The release build omits it and loads the existing device identity. The identity partition is unencrypted, like the existing NVS. Use a trusted LAN.

## Publish the first release

Review the workflow and restrict who can push version tags or change release code. Anyone able to run modified workflows with signing credentials can authorize firmware. On a trusted development machine authenticated to the repository with GitHub CLI, add the repository Actions secret once. Never paste the private key in chat or commit it.

```bash
gh secret set ELEKTOR_SIGNING_KEY --repo soda-3/elektor-robot < ~/.config/elektor/release.pem
```

Commit and push the changes including sdkconfig, public key, tools and hidden workflow. After testing the USB baseline, tag that reviewed commit with a version above the installed version. If the dashboard shows 0.1.0, for example, use the following.

```bash
git tag v0.2.0
git push origin v0.2.0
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
