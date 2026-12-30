# Home Assistant Integration

LibreMotion includes a direct, brokerless **ESPHome Native API server** on TCP port `6053` plus an optional mDNS responder (`_esphomelib._tcp.local.`). No MQTT broker is required.

## 1. Zero-Config Auto-Discovery via ESPHome Native API

1. Start `libremotiond` (defaults: `--esphome-bind 0.0.0.0:6053 --node-name libremotion`).
2. On the same LAN, the built-in mDNS responder advertises `libremotion._esphomelib._tcp.local.` on port `6053` without encryption (`api_encryption_supported=false`).
3. In Home Assistant under **Settings -> Devices & Services**, LibreMotion appears automatically as an ESPHome device. You can also add the **ESPHome** integration manually with the mower's IP address and port `6053`.
4. No passwords or MQTT credentials are required.

If UDP port `5353` is already bound on the host (for example by Avahi or mDNSResponder), `libremotiond` logs a warning and continues running. Pass `--disable-mdns` to disable the built-in responder explicitly.

## 2. Exposed Entities

### Sensors

| Entity | Object ID | Unit / Details |
| :--- | :--- | :--- |
| Battery | `battery_percent` | `%`, `device_class: battery` |
| Battery Voltage | `battery_voltage` | `V`, `device_class: voltage` |
| Blade RPM | `blade_rpm` | `rpm` |
| Ground Speed | `ground_speed` | `m/s`, `device_class: speed` |
| Mowing Progress | `mowing_progress` | `%` |
| Total Mapped Lawn Area | `total_lawn_area` | `m^2`, `device_class: area` |
| Active Zone Count | `active_zone_count` | zone count from `zones.json` |
| LiDAR Map Points | `lidar_map_points` | point count from `global_map.pcd` |
| Pose X | `pose_x` | `m` |
| Pose Y | `pose_y` | `m` |
| Heading Yaw | `heading_yaw` | `deg` |
| Last Error Code | `last_error_code` | error code (`0` = OK) |
| Localization Confidence | `localization_confidence` | `%` (EKF confidence) |
| Cross-Track Error | `cross_track_error` | `m`, `device_class: distance` |
| Nearest Obstacle | `nearest_obstacle` | `m`, `device_class: distance` |

### Text Sensors

| Entity | Object ID | Values |
| :--- | :--- | :--- |
| Mower State | `mower_state` | `docked`, `mowing`, `paused`, `returning`, `error` |
| Active Zone Name | `active_zone_name` | for example `Zone 1` or `None` |

### Binary Sensors

| Entity | Object ID | `device_class` |
| :--- | :--- | :--- |
| Docked | `docked` | none |
| Charging | `charging` | `battery_charging` |
| Mowing Active | `mowing_active` | `running` |
| Rain Protection Active | `rain_protection_active` | `moisture` |
| Error Present | `error_present` | `problem` |

### Buttons

| Entity | Object ID | Action |
| :--- | :--- | :--- |
| Start Mowing | `start_mowing` | Starts mowing for the selected target zone |
| Pause | `pause_mowing` | Pauses the active task |
| Stop | `stop_mowing` | Stops motion and cutting blades |
| Return to Dock | `return_to_dock` | Returns to the charging dock |
| Resume Interrupted Task | `resume_interrupted_task` | Resumes a paused task |

### Numbers

| Entity | Object ID | Range / Step |
| :--- | :--- | :--- |
| Cutting Height | `cutting_height` | `20` to `70 mm` (step `1`) |
| Mowing Speed | `mowing_speed` | `0.2` to `0.6 m/s` (step `0.05`) |
| Path Spacing | `path_spacing` | `8` to `25 cm` (step `1`) |
| Mowing Angle | `mowing_angle` | `-180` to `180 deg` (step `5`) |

### Selects

| Entity | Object ID | Options |
| :--- | :--- | :--- |
| Target Zone | `target_zone` | `All Zones` plus all zones from `zones.json` |
| Rain Tactics | `rain_tactics` | `Continue`, `Return & Pause`, `Delay` |

### Switches

| Entity | Object ID | Description |
| :--- | :--- | :--- |
| Animal-Friendly Mode | `animal_friendly_mode` | Synced with `user_system_param.json` |
| Rain Protection | `rain_protection` | Synced with `user_system_param.json` |
| Headlights | `headlights` | LED lighting |

### Camera

| Entity | Object ID | Description |
| :--- | :--- | :--- |
| Live Garden Map | `live_garden_map` | Rendered PNG showing LiDAR cloud, zones, obstacles, paths, and live pose |

## 3. Native `lawn_mower.*` Entity via Template YAML

Add this snippet to `configuration.yaml` to expose a native `lawn_mower.libremotion` entity for standard dashboard cards:

```yaml
template:
  - lawn_mower:
      - name: "LibreMotion"
        unique_id: libremotion_lawn_mower
        activity: "{{ states('sensor.libremotion_mower_state') }}"
        start_mowing:
          action: button.press
          target: { entity_id: button.libremotion_start_mowing }
        pause:
          action: button.press
          target: { entity_id: button.libremotion_pause }
        dock:
          action: button.press
          target: { entity_id: button.libremotion_return_to_dock }
```

## 4. Optional MQTT Discovery (`--mqtt-url`)

If you prefer a directly discovered `lawn_mower.*` entity without template YAML, point `libremotiond` at an existing MQTT broker:

```sh
libremotiond --data-dir /userdata --mqtt-url mqtt://user:password@192.168.1.10:1883
```

`libremotiond` automatically publishes Home Assistant Discovery config to `homeassistant/lawn_mower/<node-name>/config`, emits live JSON state on `libremotion/<node-name>/state`, and handles `start_mowing`, `pause`, `stop`, and `dock` on `libremotion/<node-name>/command`.

## 5. Opt-In Mammotion App Compatibility Bridge (`--mammotion-compat`)

When `libremotion.mammotionCompat.enable = true` (or `--mammotion-compat` is passed to `libremotiond`), LibreMotion exposes two extra switches and one status text sensor over the ESPHome Native API (plus matching toggles and counters in the Web Studio sidebar and `/api/mammotion`):

- Switch `mammotion_cloud_bridge` (**Mammotion Cloud Bridge**): connects outbound to `mqtt-<region>.mammotion.com:3083` over strict verified TLS 1.2/1.3 (OpenSSL 3 via `dlopen`).
- Switch `mammotion_ble_bridge` (**Mammotion BLE Bridge**): runs a pure-Rust `AF_BLUETOOTH` BluFi GATT peripheral (`0xFFFF` / `0xFF01` / `0xFF02`) without BlueZ.
- Text sensor `mammotion_bridge_status` (**Mammotion Bridge Status**): shows live Cloud/BLE state and the count of blocked vendor backdoor or OTA attempts.

Remote root/SSH activation (`device_config_resp_service` / `code: 7`), OTA writes, raw `msgbus_pkt` injection, off-chip flash writes, file transfers, camera/FPV streaming, and cloud-initiated Wi-Fi mutations are hard-blocked inside `libremotion-mammotion/src/security_filter.rs` with zero shell execution APIs.
