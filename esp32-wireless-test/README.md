# ESP32 wireless link test

Tests the radio link between two ESP32 boards using ESP-NOW (no router needed).

- The **initiator** sends 10 numbered pings per second (200-byte payload).
- The **responder** echoes each ping back straight away, along with the signal strength it received the ping at.
- The initiator prints a report every second: packet loss, round-trip time and RSSI in both directions.

Frames are broadcast with no link-layer retries, so the loss figure is what the radio link really delivers.

## Flashing

### PlatformIO

```sh
cd esp32-wireless-test
pio run -e responder -t upload -t monitor   # board B
pio run -e initiator -t upload -t monitor   # board A
```

Add `--upload-port /dev/ttyUSBx` if both boards are plugged in at once.

### Arduino IDE

1. Copy `src/main.cpp` into a new sketch (`wireless_test.ino`).
2. Uncomment `#define ROLE_RESPONDER` and upload to board B.
3. Change it to `#define ROLE_INITIATOR` and upload to board A.
4. Open Serial Monitor at 115200 baud.

The code works with Arduino-ESP32 core 2.x and 3.x.

## Running the 6 m test

1. Power both boards and set them next to each other. Check the initiator reports about 0 % loss. This is your baseline.
2. Move them 6 m apart, with the antennas pointing the same way (both vertical, for example).
3. Let it run for a minute or two. Watch the `total loss` column.
4. Repeat with the boards where they'll be installed, e.g. with the engine bay, cab walls or metal panels in between.

Sample initiator output:

```
[    12s] sent  10  recv  10  loss   0.0%  rtt  2.10/ 2.45/ 3.02 ms  rssi here  -58 (min  -61)  there  -57 (min  -60)  total loss  0.00%  EXCELLENT
```

| Field | Meaning |
|---|---|
| `loss` | Pings with no pong back in this 1 s window |
| `rtt` | Round-trip time, min/avg/max |
| `rssi here` | Signal strength of pongs at the initiator (dBm) |
| `rssi there` | Signal strength of pings at the responder (dBm) |
| `total loss` | Loss since boot |
| `late` / `CORRUPT` | Pongs arriving after 500 ms, or with a damaged payload. Both should be 0 |

### Reading RSSI

| RSSI | Link |
|---|---|
| better than -65 dBm | Excellent |
| -65 to -75 dBm | Good |
| -75 to -85 dBm | Marginal, expect occasional loss |
| worse than -85 dBm | Poor |

At 6 m with clear line of sight and external antennas, expect about -45 to -65 dBm and 0 % loss. If the reading is much worse, check that:

- The antenna is actually connected. On boards with a U.FL connector, check that the board is set to use the external antenna, not the PCB one; on some modules that means moving a 0 Ω resistor.
- The two antennas have the same polarization.
- Metal isn't blocking the path.

## Settings

These are at the top of `src/main.cpp`. Settings marked **both** must be the same on both boards.

| Setting | Default | Notes |
|---|---|---|
| `WIFI_CHANNEL` | 1 | **both**. Try 6 or 11 if channel 1 is busy |
| `LONG_RANGE_MODE` | false | **both**. Espressif's LR PHY: longer range, lower data rate |
| `PAYLOAD_SIZE` | 200 | Bytes per frame, 16 to 250 |
| `PING_INTERVAL_MS` | 100 | Ping rate |
| `LED_PIN` | 2 | On-board LED, flashes when a packet arrives |
