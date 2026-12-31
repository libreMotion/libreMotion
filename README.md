<p align="center">
  <img src="assets/banner.svg" alt="libreMotion: Pure-Source NixOS Firmware &amp; Local Autonomy for Mammotion Mowers" width="100%" />
</p>

<p align="center">
  <strong>De-clouded, de-chinesed, pure-source NixOS firmware and local robotics stack for Mammotion robotic lawn mowers (LUBA &amp; YUKA).</strong>
</p>

<p align="center">
  <a href="#supported-hardware--looking-for-contributors">Hardware Matrix</a> •
  <a href="#i-have-a-mammotion-thats-not-listed-as-supported-what-can-i-do">Add Your Mower with AI</a> •
  <a href="#architecture">Architecture</a> •
  <a href="#home-assistant">Home Assistant</a> •
  <a href="#6-layer-ab-failsafe">Safety</a> •
  <a href="#quick-start">Quick Start</a> •
  <a href="CONTRIBUTING.md">Contributing</a>
</p>

---

## What is libreMotion?

**libreMotion** replaces Mammotion's proprietary vendor middleware, telemetry agents, and mandatory cloud stack with a reproducible, open-source **NixOS** firmware and **Rust** autonomy daemon (`libremotiond`) running entirely on your own LAN.

Just as *de-googling* reclaims phones from cloud lock-in, **de-chinesing** and **de-clouding** a connected lawn robot means:

- **Zero mandatory cloud:** no vendor account, no remote MQTT relay, no phone-home telemetry, and no forced OTA updates.
- **Full local ownership:** your lawn maps, LiDAR point clouds, live camera feed, schedules, and logs stay on the mower and inside your home network.
- **Pure-source bootable firmware:** Linux kernel (`x5-kernel`), out-of-tree compatibility drivers (`agilex-compat`, `rtl8733bu`, `rtk-btusb`), `systemd`, and `libremotiond` built reproducibly from source with Nix.
- **Local-first smart home:** built-in brokerless **ESPHome Native API** (`:6053`), companion Home Assistant integration, custom Lovelace card, and HTTP/Web Studio (`:8080`).
- **Dual-slot reversible installation:** runs on Slot `_a` while keeping the stock firmware on Slot `_b` write-protected at the kernel level so you can roll back anytime.

> **Project scope & legal notice:** libreMotion distributes **no** vendor firmware images, proprietary binaries, keys, or cloud credentials. All runtime components built into the default NixOS image (`--backend native`, `mountVendorHbre = false`) are compiled from source.

---

## How libreMotion Compares

| Capability | Stock Mammotion Firmware | Cloud / BLE HA Integrations | **libreMotion** |
| :--- | :--- | :--- | :--- |
| Cloud / Vendor Account | Mandatory | Usually required (cloud API) or range-limited (BLE) | **None (100% local LAN)** |
| De-chinesed / No Phone-Home | No | No (mower firmware unchanged) | **Yes (vendor stack replaced)** |
| Reproducible OS & Drivers | Closed embedded Linux | Unchanged closed firmware | **Pure-source NixOS + Rust** |
| Forced OTA Updates | Cloud-pushed | Unchanged | **Blocked (`403`); passive manifest diffing** |
| On-Mower Web Studio & REST API | No | No | **Yes (`http://<mower-ip>:8080`)** |
| Live Camera + LiDAR Overlay | Cloud stream | Cloud / limited | **Yes (local `GET /api/snapshot.png`)** |
| Home Assistant Integration | None natively | Community cloud/BLE bridge | **Brokerless ESPHome `:6053` + custom card** |
| Safe Stock Rollback | N/A | N/A | **6-layer A/B failsafe, `slot_b` kept RO** |
| Optional Legacy App Bridge | Built-in | N/A | **Opt-in firewall (`--mammotion-compat`)** |

---

## Supported Hardware & Looking for Contributors

libreMotion uses a modular multi-mower registry ([`crates/libremotion-hw/src/models.rs`](crates/libremotion-hw/src/models.rs)) paired with per-board Nix definitions ([`nix/models/`](nix/models/)). Chassis dimensions, wheelbases, blade widths, cutting-height ranges, and docking parameters are already modeled from upstream navigation configs across **7 Mammotion model families** spanning both **Horizon X5** and **Rockchip RK3576** platforms.

### Verified (Tier 1)

| Model | Internal Codes | SoC | Nav Sensors | Status |
| :--- | :--- | :--- | :--- | :--- |
| **Mammotion YUKA mini 2 (800 / 1000 LiDAR)** | `MN260`, `MN26002`, `MN26003`, `YMNX5R` | Horizon X5 (`boardid-0x0202`) | 3D LiDAR + Stereo Vision (`SC132GS`) | **Tier 1 Verified** (live NixOS image, VPF camera, NDT/EKF, ESPHome, 6-layer A/B failover) |

### Looking for Contributors & Testers (Tier 2: Kinematics Ready)

We actively want owners of these Mammotion mowers to help verify board IDs, device trees, MCU protocols, and live bring-up:

| Model | Internal Codes | SoC | Nav Sensors | What We Need |
| :--- | :--- | :--- | :--- | :--- |
| **LUBA 3 AWD (1500 / 3000 / 5000 Tri-Fusion)** | `HM435`, `HM620` (`HM43AX5AMidWare`) | Horizon X5 | 3D LiDAR + Stereo Vision + RTK | `boardid`, DTS dump, AWD motor scaling, LiDAR/cam extrinsics |
| **LUBA mini / mini 2 AWD (800 / 1000 / 1500 LiDAR)** | `HM432`, `HM434`, `LMNX5A` (`LMNX5AMidWare`) | Horizon X5 | 3D LiDAR + Stereo Vision | `boardid`, DTS dump, AWD verification, MCU firmware versions |
| **LUBA 2 AWD / AWD X (1500 / 3000 / 5000 / 10000)** | `LB2PLX5`, `LUBA2` (`LB2PLX5MidWare`) | Horizon X5 | 3D LiDAR + Stereo Vision | `boardid`, DTS dump, wide dual-disk cutting deck checks |
| **LUBA 4 AWD (3000F / 6000F / 12000F)** | `HM610`, `LB4RK3576` (`LB4RK3576MidWare`) | **Rockchip RK3576** | 3D LiDAR + Stereo Vision | New SoC bring-up (kernel, FIT/boot layout, partitions, Wi-Fi/BT) |
| **YUKA (600 / 1000 / 1500 / 2000 LiDAR)** | `MN232`, `MN101`, `MN100` (`MN101X5MidWare`) | Horizon X5 | 3D LiDAR + Stereo Vision | `boardid`, DTS dump, sweeper-kit compatibility check |
| **YUKA mini / mini 2 Vision (500 / 700 / 800)** | `MN231`, `MN26001` (`YMNX5RMidware`) | Horizon X5 | Stereo Vision + NetRTK | Vision-only / RTK localization path without 3D LiDAR |

*Have an older RTK-only LUBA 1, a `CM900RK3576` unit, or another variant? It likely shares the same MCU framing and OTA container format. Open an issue or follow the AI-assisted guide below.*

---

## I have a Mammotion that's not listed as supported, what can I do?

You do not need to be a kernel hacker to help add your mower. If you have local access to your mower on your home network and use an AI coding agent (Claude Code, Codex, Cursor, etc.), clone this repository and paste this prompt:

```text
I own a Mammotion <MODEL NAME> at <MOWER_IP> on my home network.
I want to add support for it to libreMotion and prepare a clean pull request.

Please read AGENTS.md, CONTRIBUTING.md, docs/reverse-engineering.md, and docs/boot-flow.md first.
Follow the exact workflow step by step:
1. Run read-only discovery on the mower (SoC, board ID, /proc/cmdline, partition table,
   kernel version, USB/I2C peripherals, DTS, and factory sensor extrinsics). Do NOT modify
   any partition, bootloader, or stock firmware, and do NOT print or save credentials.
2. Check if the model matches an existing entry in crates/libremotion-hw/src/models.rs
   (or run `cargo run -p libremotiond -- models`).
3. Use scripts/unpack-release.py and scripts/diff-firmware.py locally (kept gitignored)
   to verify dimensions, middleware ID, MCU protocol revisions, and DTB differences against
   the closest supported model.
4. Add or update the model profile in crates/libremotion-hw/src/models.rs and create
   nix/models/<slug>.nix (plus register it in nix/models/default.nix).
5. Verify offline first with `cargo test --workspace` and a simulator run
   (`--backend sim --model <slug>`), plus a NixOS firmware build if the SoC is supported.
6. Walk me through the guarded A/B trial boot and 7-stage bring-up with blades disarmed
   only after I explicitly confirm.
7. Run the secret/private-data audit from CONTRIBUTING.md, show me the full diff, and help
   me open a clean PR with the hardware verification checklist filled out.
```

See [`CONTRIBUTING.md`](CONTRIBUTING.md) for the complete human + agent engineering guide, including OTA descrambling, `diff-firmware.py` usage, safety gates, and the PR checklist.

---

## Architecture

```mermaid
flowchart LR
  subgraph Mower["Mammotion Mower (Horizon X5, Slot _a: NixOS)"]
    direction TB
    MCU["STM32H5 + G4 MCUs<br/>(wheels, blades, lift, power)"]
    SENS["3D LiDAR + SC132GS Stereo Cam<br/>+ ICM-42688 IMU + GNSS"]
    DRV["Pure-Source Kernel &amp; Drivers<br/>(x5-kernel, agilex-compat, 8733bu, rtk_btusb)"]
    DAEMON["libremotiond (Rust)<br/>map • nav • hw • esphome • mammotion-compat"]
    MCU <--> DRV
    SENS <--> DRV
    DRV <--> DAEMON
  end

  subgraph LAN["Your Local Network (Zero Cloud)"]
    WEB["Web Studio &amp; REST API<br/>:8080"]
    HA["Home Assistant<br/>ESPHome :6053 + custom card"]
    OTA["Passive OTA Manifest Archive<br/>/userdata/ota-manifests/"]
  end

  DAEMON <--> WEB
  DAEMON <--> HA
  DAEMON -. "403 blocked, logged for diffing" .- OTA
```

### Workspace Crates

| Crate | Purpose |
| :--- | :--- |
| [`crates/libremotion-map`](crates/libremotion-map) | Lawn zones, boundaries, no-go zones, docking pose, path planning |
| [`crates/libremotion-nav`](crates/libremotion-nav) | `ObstacleShield`, dock/undock state machine, autonomous navigator, safety rules |
| [`crates/libremotion-hw`](crates/libremotion-hw) | `models.rs` multi-mower registry, pure-source X5 VPF/ION `SC132GS` camera, LiDAR, IMU, EKF/NDT localization, MCU protocol, A/B slot control, simulator |
| [`crates/libremotion-esphome`](crates/libremotion-esphome) | Brokerless ESPHome Native API (`:6053`), mDNS discovery, optional MQTT bridge |
| [`crates/libremotion-mammotion`](crates/libremotion-mammotion) | Optional firewall (`--mammotion-compat`) for local BLE/cloud compat while blocking forced OTAs (`403`) |
| [`crates/libremotiond`](crates/libremotiond) | Main daemon: HTTP API & Web Studio (`:8080`), CLI subcommands (`models`, `slot`, `wifi`, `healthcheck`), AI triage hook |

---

## Home Assistant

libreMotion works out of the box with **Home Assistant** over your LAN with no MQTT broker required:

- **ESPHome Native API (`:6053`)** with `_esphomelib._tcp.local.` mDNS auto-discovery (lawn controls, cutting height, battery, Wi-Fi RSSI, localization confidence, obstacle distance, power-off reason).
- **Custom integration** ([`ha-integration/libremotion_mower/`](ha-integration/libremotion_mower/)) wrapping the ESPHome entities into native `lawn_mower.mahroboter` (HomeKit-ready) and `device_tracker.mahroboter`.
- **Custom Lovelace card** ([`ha-card/libremotion-mower-card.js`](ha-card/libremotion-mower-card.js)) for map, zones, live telemetry, and quick controls.
- **Dual camera endpoints** on `:8080`:
  - `GET /api/camera.png`: top-down live lawn & localization map (`GardenMap` + NDT trail)
  - `GET /api/snapshot.png`: live grayscale `640x544` `SC132GS` camera frame with projected cyan LiDAR scanline (`X-Snapshot-Source: cam0_v4l2_gray`)

Full setup instructions live in [`docs/home-assistant.md`](docs/home-assistant.md).

---

## 6-Layer A/B Failsafe

On the verified YUKA mini 2 layout, libreMotion flashes only **Slot `_a`** (`boot_a` + `system_a`) and keeps stock firmware untouched on **Slot `_b`**:

1. **Kernel-level read-only locks (`preInitScript`):** locks `GPT`, `miniboot`, `uboot_a/b`, `ubootenv`, `vbmeta_a/b`, `factory`, active `boot`/`system`, and every inactive `slot_b` partition via `blockdev --setro` before Stage 2.
2. **U-Boot `ab_select` + hardware watchdog:** trial boots arm `--tries 3`, `dw-wdt` (`15s` runtime / `30s` reboot), and `panic=5`.
3. **Stage-2 dead-man backstop (`135s`):** logs diagnostics and rolls back `misc` BCB if neither Phase 1 nor local readiness signals appear.
4. **Auto-confirm soak (`90s`):** confirms `successful_boot=true` only after sustained network and control-plane health checks; rolls back on the final try.
5. **Always-on `yuka-runtime-guardian`:** RescueParty boot-streak rollback (`> 3`), local daemon watchdog (`50s` restart / `180s` rollback), and two-tier Wi-Fi self-healing (`30s` restart / `90s` USB `gpio499` power cycle).
6. **STM32H5 power-off handshake (`0x4C`):** cleanly latches battery state, logs power events, and calls `sync()` before the MCU cuts DC power.

See [`docs/boot-flow.md`](docs/boot-flow.md) for full details and [`scripts/flash-mower.sh`](scripts/flash-mower.sh) for the guarded A/B bounce updater.

---

## Quick Start

### 1. Run tests & inspect supported models (no mower required)

```sh
cargo test --workspace
cargo run -p libremotiond -- models
```

### 2. Run the Web Studio against the built-in simulator

```sh
cargo run -p libremotiond -- \
  --backend sim \
  --model yuka-mini2-800-lidar \
  --bind 0.0.0.0:8080 \
  --data-dir /tmp/libremotion-sim
```

Open `http://<your-host-ip>:8080` to inspect the Studio UI, map API (`/api/camera.png`), model registry (`/api/models`), and telemetry (`/api/status`, `/api/localization`).

### 3. Build the NixOS firmware bundle (on `x86_64-linux`)

```sh
nix build .#packages.x86_64-linux.firmwareBundle
```

This produces `boot.fit`, `system.img` (checked `< 512 MiB` with `e2fsck -nf`), kernel config diff, merged modules, and `SHA256SUMS`.

### 4. Flash a supported mower (guarded A/B trial boot)

```sh
./scripts/flash-mower.sh ./result <mower-ip>
```

The script validates SHA-256 checksums locally, verifies `slot_b` is a healthy fallback, writes `boot_a`/`system_a` unmounted via `slot_b:2222` with readback verification, arms `--tries 3`, and waits for the 90s auto-confirm soak.

---

## Documentation

- [`CONTRIBUTING.md`](CONTRIBUTING.md): complete human + AI-agent guide for porting new Mammotion models
- [`AGENTS.md`](AGENTS.md): concise agent entry point and safety boundaries
- [`docs/nixos-image.md`](docs/nixos-image.md): pure-source NixOS image architecture & sizing
- [`docs/boot-flow.md`](docs/boot-flow.md): Horizon X5 boot chain & 6-layer A/B failover
- [`docs/home-assistant.md`](docs/home-assistant.md): ESPHome API, custom integration, and Lovelace card
- [`docs/reverse-engineering.md`](docs/reverse-engineering.md): `.ota` descrambling, container layout & `diff-firmware.py` loop
- [`docs/protocols.md`](docs/protocols.md): MCU framing, sensors, LiDAR/camera extrinsics & coordinate frames
- [`docs/hardware.md`](docs/hardware.md) & [`docs/partitions.md`](docs/partitions.md): hardware notes & partition map
- [`docs/custom-kernel-drivers.md`](docs/custom-kernel-drivers.md): `agilex-compat`, `rtl8733bu`, `rtk-btusb`, and X5 camera stack

---

## FAQ

**Does libreMotion brick my mower or erase the factory firmware?**
No, provided you follow the guarded Slot `_a` workflow and never write to `miniboot`, `uboot`, `vbmeta`, `factory`, or `slot_b`. Those partitions are locked read-only by the kernel during boot.

**Why does `system_a` / `libremotiond` use lowercase while docs say `libreMotion`?**
**libreMotion** is the project and org name; Rust crates (`libremotion-*`), binary (`libremotiond`), and Nix option namespaces (`libremotion.*`) stay lowercase to follow Rust and Nix conventions.

**Are upstream Mammotion firmware bug fixes tracked?**
Yes. `scripts/unpack-release.py` and `scripts/diff-firmware.py` unpack `.ota` releases rootlessly and diff configs, nanopb/DDS/protobuf definitions, and ELF strings across versions so fixes can be ported cleanly into libreMotion. See [`docs/reverse-engineering.md`](docs/reverse-engineering.md).

**Is this affiliated with Mammotion?**
No. libreMotion is an independent community project. Mammotion, LUBA, and YUKA are trademarks of their respective owners.

---

## License

[MIT](Cargo.toml) for libreMotion source code. External kernel/driver inputs (`x5-kernel`, `x5-drv-camsys`, `rtl8733bu`) retain their upstream licenses.
