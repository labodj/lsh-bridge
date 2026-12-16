# Labo Smart Home · Bridge

This folder is a standalone PlatformIO project for an ESP32 Dev Module. Open the folder,
select **Build** and look for `.pio/build/release/firmware.bin`. The terminal equivalent
is `platformio run -e release`. The first build downloads the pinned packages. You can
compile without the controller, launcher or broker.

## Match your controller

Open `platformio.ini`. Review the three `CONFIG_MAX_*` limits, UART pins, baud rate and
serial codec. The example accepts up to 12 actuators, 12 buttons and seven characters
for the controller name. It matches the `kitchen` example at 250000 baud with
MessagePack on the serial link and JSON on MQTT. Wi-Fi and broker settings are
provisioned on the ESP32 after upload. Keep credentials out of this project.

If you only changed which existing relay a local button controls, rebuild that Core. The
Bridge learns the topology from the controller. Rebuild this project if you exceed a
limit or change the link settings.

The optional profiles in `profiles.ini` cover other codecs and build settings. See the
[configuration reference](https://github.com/labodj/lsh-bridge/blob/main/docs/compile-time-configuration.md)
and [hardware notes](https://github.com/labodj/lsh-bridge#hardware-integration) before
connecting boards.
