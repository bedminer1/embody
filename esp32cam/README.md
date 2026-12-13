# Embody on the AI-Thinker ESP32-CAM (OV3660 / OV2640)

Arduino firmware that speaks the same desktop protocol as `pi/agent.py` and
`esp/` (TCP 8765): `V` JPEG frames and `T` telemetry out, `C` key commands in.
Video, telemetry and WASD raw-motor driving are implemented. `vel` and
`reset_pose` (odometry skills) are not; they need the RVR locator stream that
only `esp/` and the Pi agent have.

## Build and flash (macOS)

```sh
brew install arduino-cli
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index && arduino-cli core install esp32:esp32
cp esp32cam/secrets.example.h esp32cam/secrets.h   # edit: Wi-Fi name + password (gitignored)
cd esp32cam
arduino-cli compile --fqbn esp32:esp32:esp32cam .
arduino-cli upload -p /dev/cu.usbserial-* --fqbn esp32:esp32:esp32cam .
```

The serial console (115200) prints `Listening on <ip>:8765`. Then run the
desktop with `EMBODY_ROVER=<ip>:8765` (or `--rover <ip>`).
`tools/camtest/wifi_probe.py <ip> out.jpg` is a read-only check (never drives).

Frame rate is about 5 fps indoors at 640x480 (the sensor's exposure time is
the limit, not Wi-Fi). Set `CAMERA_VFLIP` / `CAMERA_HMIRROR` if the picture is
upside down for your mounting.

## Wiring to the RVR

Only four wires go to the RVR's 4-pin UART port. Verify the port's pin order
against Sphero's documentation and your unit before powering anything.

| ESP32-CAM pin | RVR UART port | Note |
| --- | --- | --- |
| GPIO14 | RX | ESP TX to RVR RX (cross over) |
| GPIO13 | TX | RVR TX to ESP RX |
| GND | GND | common ground, required |
| 5V | 5V | powers the board; 3.3 V logic on both sides |

Why GPIO13/14: the camera uses GPIO 0, 5, 18, 19, 21, 22, 23, 25, 26, 27, 32,
34, 35, 36, 39. GPIO1/3 are the USB console, GPIO12 and GPIO15 are boot
strapping pins (a pull-up on GPIO12 stops the board booting), GPIO16 is
PSRAM, GPIO2/4 are the boot-mode pin and flash LED. GPIO13 and GPIO14 are
the clean free pair (they are the SD-card pins; no SD card is used).

## Programmer base (ESP32-CAM-MB)

- The base's USB-serial chip uses GPIO1/GPIO3 (console), GPIO0 and reset for
  flashing. Nothing else on it is needed, so detach it for the rover.
- **For the rover, remove the module from the programmer base** and power it
  from the RVR's 5V pin. Do not power it from USB and the RVR at once.
- GPIO0 must be floating (or high) in normal use. Only tie it to GND to force
  download mode, which the base does automatically when flashing.
- Flash with the RVR wires unplugged or powered off; GPIO13/14 are not used
  by flashing, but the RVR's 5V should not be connected during USB flashing.
- Put a 100-470 uF capacitor across 5V/GND near the board. Wi-Fi bursts and
  motor noise cause brownout resets otherwise (the `reset` field in telemetry
  shows `BrownOut`).
- USB between the two is not a control path (unverified against Sphero docs,
  but both ends are USB devices). Use the 4-pin UART port.

## Safety

Boot sends only `wake`, a control timeout and battery queries. Motors move
only after the desktop sends keys; keys older than 500 ms count as released
and a lost connection stops the tracks. Test with the tracks lifted first.
