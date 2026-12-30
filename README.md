# LibreMotion (Mammotion YUKA mini 2)

Workspace for **LibreMotion**, a pure-source, cloud-free NixOS firmware and autonomous robotics stack for the Mammotion **YUKA mini 2 800 LiDAR** (Horizon X5, `boardid-0x0202`).

All findings originate from network and firmware analysis on the owner's device without opening the housing. **Nothing on `boot`, `system`, or `app` has been flashed on the live mower yet.**

## Project Structure

- **`crates/`**: Rust workspace (`libremotion-map`, `libremotion-nav`, `libremotion-hw`, `libremotion-esphome`, `libremotion-mammotion`, `libremotiond`).
  - `libremotion-map`: LiDAR PCD parser (`global_map.pcd`), `zones.json`, obstacles, schedules, coverage planner, and PNG renderer.
  - `libremotion-nav`: Multi-resolution 3D NDT (including stock `global_ndt_map_{1.0,2.0,4.0}` decoder), ScanContext global relocalization, 7-state EKF, 3D `ObstacleShield`, and Pure-Pursuit/Stanley controller.
  - `libremotion-hw`: Pure-Rust drivers, A/B slot manager (`ab_slot.rs` including `is_slot_confirmed`/`rollback_to_other_slot`), `health_probe.rs` (gateway/ARP/SSH/HTTP/TCP probe), `mcu_uart.rs`, `chassis.rs`, `lidar_ak1.rs` (including DIFOP/3D), `lidar_calib.rs`, `imu_icm42688.rs`, `camera_v4l2.rs` (`SC132GS` init and Linux V4L2), `native.rs`, and `sim.rs`.
  - `libremotion-esphome`: Brokerless ESPHome Native API server (TCP `6053`) plus mDNS (`_esphomelib._tcp.local.`) for Home Assistant.
  - `libremotion-mammotion`: Opt-in, backdoor-free Mammotion Cloud MQTT (strict verified TLS 1.2/1.3) and zero-BlueZ Linux `AF_BLUETOOTH` BluFi GATT compatibility bridge with hard-coded firewalling of vendor RCE/OTA/file/FPV channels.
  - `libremotiond`: Main daemon with REST API (including `/api/localization`, `POST /api/relocalize`, `/api/mammotion`), embedded Web Studio, `slot` CLI (`status|is-confirmed|mark-good|set-active|rollback`), `health-probe`, and optional MQTT Discovery.
- **`web/`**: Offline garden map viewer and editor (`index.html`, `styles.css`, `app.js`, zero external CDNs, embedded via `include_str!`).
- **`kernel/drivers/agilex-compat/`**: Clean-room GPLv2 kernel modules (`agilex_efd.c`, `agilex_icm42688.c`).
- **`proto/vendor/`**: Recovered Protobuf definitions (`service_enum.proto`, `work_service.proto`, `luba_nanopb.proto`).
- **`nix/`** and **`flake.nix`** / **`flake.lock`**: Reproducible pure-source NixOS image build including `x5-drv-camsys` (30 V4L2/ISP/MIPI/GDC modules) and `rtl8733bu` (`0bda:b733`). Exports `nixosModules.default` and `lib.mkYukaFirmware` (zero hardcoded personal SSH keys).
- **`firmware/`**: Reference device tree (`x5-yuka-mini2-0x0202.dts`), stock kernel config (`stock-6.1.83.config`), and GPT partition map (`gpt.conf`). Large/private dumps are excluded via `.gitignore`.
- **`scripts/`**: Helpers for OTA descrambling and unpacking (`ato_decode.py`, `unpack-ota.sh`).

## Documentation

- [`docs/nixos-image.md`](docs/nixos-image.md): Pure-source NixOS build, `authorizedKeys` injection, exact size measurements, `8733bu`/`x5-drv-camsys`, A/B safety and headless failsafe, and remaining pre-flash checks.
- [`docs/protocols.md`](docs/protocols.md): `libmsgbus`, STM32H5 UART, `chassis_state`/`chassis_ctrl_cmd`/`maintain_data`, CycloneDDS, `io_map.json`, and RoboSense AiryLite AK1 (including DIFOP).
- [`docs/custom-kernel-drivers.md`](docs/custom-kernel-drivers.md): Reverse-engineered ABI of `/proc/agilex_timer`, `/dev/efd0`, and `/dev/imu_icm42688`.
- [`docs/home-assistant.md`](docs/home-assistant.md): ESPHome Native API (TCP `6053`), entities, `lawn_mower.*` template, and optional `--mqtt-url`.
- [`docs/hardware.md`](docs/hardware.md), [`docs/partitions.md`](docs/partitions.md), [`docs/boot-flow.md`](docs/boot-flow.md), [`docs/firmware-build-notes.md`](docs/firmware-build-notes.md), [`docs/reverse-engineering.md`](docs/reverse-engineering.md).

## Development, Testing, and Preview

```sh
# Rust workspace tests (45 tests)
cargo test --workspace

# Release build
cargo build --release

# Local preview against a copy of a garden backup (replace with your host LAN IP)
./target/release/libremotiond \
  --data-dir /path/to/garden-copy \
  --bind 0.0.0.0:8080 \
  --esphome-bind 0.0.0.0:6053 \
  --node-name libremotion \
  --backend sim

# Build the NixOS firmware bundle (on an x86_64-linux builder)
nix build .#packages.x86_64-linux.firmwareBundle
```

## Platform Summary

D-Robotics / Horizon X5 (`aarch64`), Linux `6.1.83` (`6.1.83-x5-libremotion`), `RTL8733BU` (`0bda:b733`), `SC132GS` stereo cameras (`i2c-4` `0x30`/`0x32`), A/B eMMC with `sec_boot = disable`, main MCU STM32H5, wheel/cutter MCUs STM32G4.

## Current Status

- Pure-source `boot.fit` (`11.87 MiB`) and `system.img` (`428.00 MiB`, `84.00 MiB` free under `512 MiB`) including the headless A/B failsafe (`yuka-flight-recorder`, `yuka-boot-healthcheck`, `netconsole.ko.zst`) build reproducibly.
- Flashing is intentionally not enabled yet (see [`docs/nixos-image.md`](docs/nixos-image.md)).
