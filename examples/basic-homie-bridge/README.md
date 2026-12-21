# Labo Smart Home · Bridge

This folder is a standalone PlatformIO project for an ESP32-S3-DevKitC-1 N16R2. Open it,
select **Build** and look for `.pio/build/release/firmware.bin`. The terminal equivalent
is `platformio run -e release`. The first build downloads the pinned packages. You can
compile without the controller, launcher or broker.

## Match your controller

Open `platformio.ini`. Review the three `CONFIG_MAX_*` limits, UART pins, baud rate and
serial codec. The example accepts up to 12 actuators, 12 buttons and seven characters
for the controller name. It matches the `kitchen` example at 250000 baud with
MessagePack on the serial link and JSON on MQTT. Wi-Fi and broker settings are
provisioned on the ESP32 after upload. Keep credentials out of this project.

For another board or wiring, put your own values in `platformio.local.ini`. The
following example uses a classic ESP32. Verify pin availability on your module.

```ini
[hardware]
board = esp32dev
rx_pin = 16
tx_pin = 17
```

Use `[local]` with `flags =` for additional compiler options. Keep the existing
`build_flags` so every profile inherits the same serial link and limits.

If you only changed which existing relay a local button controls, rebuild that Core. The
Bridge learns the topology from the controller. Rebuild this project if you exceed a
limit or change the link settings.

The optional profiles in `profiles.ini` cover other codecs and build settings. See the
[configuration reference](https://github.com/labodj/lsh-bridge/blob/main/docs/compile-time-configuration.md)
and [hardware notes](https://github.com/labodj/lsh-bridge#hardware-integration) before
connecting boards.
