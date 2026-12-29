# ESPHome RYSE SmartShade

An [ESPHome](https://esphome.io) external component that controls a **RYSE SmartShade**
directly over Bluetooth LE from an ESP32. The ESP32 pairs and bonds with the shade, keeps
the encrypted link open, and exposes a normal **cover** entity to Home Assistant.

This is **not** a Bluetooth proxy setup. No RYSE bridge, cloud account or MQTT broker is needed. Designed to be used after shade is initially configured with RYSE app.

## Features

- Open, close, stop and set position from Home Assistant
- Bonds once; reconnects by itself after reboots and power cuts
- Automatic retry while waiting for the first pairing
- Optional *closed threshold*, so a shade that stops at 1% shows as **Closed**
- Diagnostic entities: link status, BLE RSSI, shade firmware version, refresh position, forget pairing
- BLE connection switch to release the shade for the RYSE phone app (firmware updates, re-pairing)

## Tested with

| Item | Detail |
|---|---|
| Shade | RYSE SmartShade (one unit, firmware as shipped in 2026) |
| Board | ESP32 (`esp32dev`), ESP-IDF framework |
| ESPHome | 2026.12.2 |

Other ESP32 boards with Bluetooth should work. Reports from other setups are welcome.

## Installation

1. Copy [`example.yaml`](example.yaml) into the ESPHome Device Builder as a new device.
2. Set `shade_mac` to your shade's Bluetooth MAC address.
3. Make sure your `secrets.yaml` has `wifi_ssid`, `wifi_password`, `ryse_kitchen_api_key`
   and `ryse_kitchen_ap_password` (or rename them in the YAML). OTA updates are encrypted
   with the API key, so no separate OTA password is needed.
4. Install to the ESP32.

The component is loaded straight from this repository:

```yaml
external_components:
  - source: github://KBrodock/esphome-ryse-shade
    components: [ryse_shade]
```

## Pairing

1. Flash the ESP32 and watch its log.
2. Press the **PAIR** button on the shade while the ESP32 is retrying.
3. The log shows the link being encrypted and bonded, then the shade is ready.

The bond is stored on both devices, so you only do this once.

> **Important:** RYSE shades need legacy bonding. Use `auth_req_mode: bond` under
> `esp32_ble:`. With `sc_bond` the pairing fails with `auth fail reason=102`.

```yaml
esp32_ble:
  io_capability: none
  auth_req_mode: bond
```

## Cover options

| Option | Default | Description |
|---|---|---|
| `ble_client_id` | required | The `ble_client` connected to the shade |
| `pairing_timeout` | `30s` | Give up on a connection that doesn't encrypt in time |
| `retry_delay` | `10s` | Wait between connection attempts |
| `closed_threshold` | `0%` | Report the shade as fully closed when it is less than this % open (e.g. `5%`). `0%` turns it off |
| `firmware_version` | none | Optional text sensor with the shade's firmware version, requested from the shade once per boot (the same version the RYSE app shows) |
| `battery_level` | none | Optional battery % sensor (battery device class), read when the ESP32 connects and then every `battery_interval` |
| `battery_interval` | `6h` | How often to ask the shade for its battery level (minimum `5min`) |
| `invert_position` | `false` | Set to `true` if open and close come out backwards |

Plus the usual [cover options](https://esphome.io/components/cover/) such as `name` and `id`.

## Troubleshooting

- **Phone app can't connect / installing a shade firmware update:** the shade accepts one Bluetooth connection at a time. Turn off the *BLE connection* switch, use the app, then turn the switch back on. If the shade then won't reconnect, press *forget pairing* and press PAIR on the shade. The switch turns back on after the ESP32 restarts.

- **Pairing keeps failing:** check `auth_req_mode: bond`, then press PAIR again while the ESP32 retries.
- **Shade stuck after re-pairing it with a phone:** press the *forget pairing* button, then pair again.
- **Drops offline:** check the RSSI sensor. Readings below about -80 dBm mean the ESP32 should be closer.

## Credits

The BLE protocol details (service UUIDs and command format) were learned from
[ibielopolskyi/ryse_mqtt](https://github.com/ibielopolskyi/ryse_mqtt). Thank you!
This component is a separate implementation written for ESPHome.

This project was built with help from AI (Bearly). I directed the work, tested it on
real hardware and reviewed the code, but please review it yourself before relying on it.

RYSE and SmartShade are trademarks of their owner. This project is not affiliated with or
endorsed by RYSE.

## License

[MIT](LICENSE)
