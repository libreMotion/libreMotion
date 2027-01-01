<p align="center">
  <img src="assets/banner.svg" alt="libreMotion: Pure-Source NixOS Firmware &amp; Local Autonomy for Mammotion Mowers" width="100%" />
</p>

<p align="center">
  <strong>De-clouded, de-chinesed, pure-source NixOS firmware and local robotics stack for Mammotion robotic lawn mowers (LUBA &amp; YUKA).</strong>
</p>

<p align="center">
  <a href="#supported-hardware--looking-for-contributors">Hardware Matrix</a> •
  <a href="#beyond-mammotion-related-platforms--future-port-targets">Related Mowers &amp; Port Targets</a> •
  <a href="#libremotionctl-cli-human--ai-agent">libremotionctl CLI</a> •
  <a href="#i-have-a-mammotion-thats-not-listed-as-supported-what-can-i-do">Add Your Mower with AI</a> •
  <a href="#architecture">Architecture</a> •
  <a href="#bring-your-own-ai-openai-compatible-vision--automap">OpenAI-Compatible AI</a> •
  <a href="#home-assistant">Home Assistant</a> •
  <a href="#6-layer-dual-slot-ab-failsafe--stock-rollback">Safety &amp; Stock Rollback</a> •
  <a href="#quick-start">Quick Start</a> •
  <a href="CONTRIBUTING.md">Contributing</a>
</p>

---

## What is libreMotion?

**libreMotion** replaces Mammotion's proprietary vendor middleware, telemetry agents, and mandatory cloud stack with a reproducible, open-source **NixOS** firmware and **Rust** autonomy daemon (`libremotiond`) running entirely on your own LAN.

Just as *de-googling* reclaims phones from cloud lock-in, **de-chinesing** and **de-clouding** a connected lawn robot means:

- **Zero mandatory cloud (opt-in Mammotion App works without backdoors):** run 100% offline on your LAN with no vendor account, OR toggle the official Mammotion app/cloud bridge on at runtime (`--mammotion-compat`) with remote SSH backdoors, forced OTAs, file transfers, and telemetry permanently blocked.
- **Full local ownership:** your lawn maps, LiDAR point clouds, live camera feed, schedules, and logs stay on the mower and inside your home network.
- **Pure-source bootable firmware:** Linux kernel (`x5-kernel`), out-of-tree compatibility drivers (`agilex-compat`, `rtl8733bu`, `rtk-btusb`), `systemd`, and `libremotiond` built reproducibly from source with Nix.
- **Local-first smart home:** built-in brokerless **ESPHome Native API** (`:6053`), companion Home Assistant integration, custom Lovelace card, and HTTP/Web Studio (`:8080`) with automatic headlights in darkness.
- **Bring Your Own Vision AI (OpenAI-compatible):** opt-in multimodal obstacle triage and Bird's-Eye-View (BEV) semantic auto-mapping through any OpenAI-compatible `/v1/chat/completions` endpoint, from 100% local LAN servers (**Ollama**, **vLLM**, **LM Studio**, **llama.cpp**, **LiteLLM**) to cloud gateways (**OpenRouter**, **OpenAI**).
- **Dual-slot A/B with minimal bricking risk:** your first flash installs `libreMotion` only on the inactive partition (`_a` or `_b`), leaving stock Mammotion untouched for automatic failover autoboot and 1-command rollback. Once satisfied, a second flash puts `libreMotion` symmetrically on both slots (`slot_a <-> slot_b`) for single-reboot upgrades and instant downgrades with zero dormant vendor OTAs.

> [!IMPORTANT]
> **Minimal bricking risk & instant rollback to stock Mammotion on initial flash:**
> - **Inactive slot only:** your first flash (`scripts/flash-mower.sh`) writes `libreMotion` only to the unmounted inactive partition (`_a` or `_b`). It never touches `miniboot`, `uboot`, `vbmeta`, `factory`, or your running stock Mammotion slot.
> - **Automatic failover autoboot back to stock:** the first boot runs as a 3-try U-Boot + hardware-watchdog (`dw-wdt`) trial (`--tries 3`). If the kernel, drivers, Wi-Fi, SSH, or `libremotiond` fail to start and pass the 90s health soak, the bootloader automatically falls back and boots your untouched stock Mammotion firmware.
> - **1-command voluntary rollback to stock:** even after `libreMotion` confirms healthy (`successful_boot=true`) on the first slot, your original stock Mammotion slot stays untouched and kernel-locked read-only (`blockdev --setro`) on the peer partition until you intentionally flash a second time. Reboot straight back into stock anytime during evaluation with:
>   `ssh root@<mower-ip> 'libremotiond slot rollback && reboot'`

*Project scope & legal notice:* libreMotion distributes **no** vendor firmware images, proprietary binaries, keys, or cloud credentials. All runtime components built into the default NixOS image (`--backend native`, `mountVendorHbre = false`) are compiled from source.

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
| Real Vision AI (BYO Endpoint) | Fixed closed heuristics | None | **Opt-in OpenAI-compatible `/v1/chat/completions` (Ollama, vLLM, LiteLLM, OpenRouter, OpenAI) for live obstacle triage & BEV auto-mapping** |
| Home Assistant Integration | None natively | Community cloud/BLE bridge | **Brokerless ESPHome `:6053` + custom card** |
| Initial Flash Risk & Stock Rollback | Closed vendor updater | N/A | **Minimal bricking risk: untouched stock slot kept for automatic failover autoboot + 1-command rollback to stock** |
| Dual-Slot A/B Upgrades & Downgrades | Closed vendor updater | N/A | **Native `libreMotion` on both `_a` & `_b` once promoted (1-reboot upgrade/downgrade)** |
| Official Mammotion App & Cloud | Built-in with vendor backdoors | N/A | **Opt-in & toggleable, SSH/OTA/telemetry stripped** |

---

## Supported Hardware & Looking for Contributors

libreMotion uses a modular multi-mower registry ([`crates/libremotion-hw/src/models.rs`](crates/libremotion-hw/src/models.rs)) paired with per-board Nix definitions ([`nix/models/`](nix/models/)). Chassis dimensions, wheelbases, blade widths, cutting-height ranges, docking parameters, and Aliyun/MaIoT `productKey`s are modeled across **8 Mammotion mower profiles** (spanning **Horizon X3**, **Horizon X5**, and **Rockchip RK3576**) plus **3 RTK base station profiles**. See [`docs/models-hardware-matrix.md`](docs/models-hardware-matrix.md) for verified partition tables, DTBs, UARTs, and `io_map.json` deltas.

### Verified (Tier 1)

| Model | Internal Codes | SoC | Nav Sensors | Status |
| :--- | :--- | :--- | :--- | :--- |
| **Mammotion YUKA mini 2 (800 / 1000 LiDAR)** | `MN260`, `MN26002`, `MN26003`, `YMNX5R` | Horizon X5 (`boardid-0x0202`) | 3D LiDAR + Stereo Vision (`SC132GS`) | **Tier 1 Verified** (live NixOS image, VPF camera, NDT/EKF, ESPHome, 6-layer A/B failover) |

### Looking for Contributors & Testers (Tier 2: Kinematics Ready)

We actively want owners of these Mammotion mowers and RTK stations to help verify board IDs, device trees, MCU protocols, and live bring-up:

| Model | Internal Codes | SoC | Nav Sensors | What We Need |
| :--- | :--- | :--- | :--- | :--- |
| **LUBA 3 AWD (1500 / 3000 / 5000 Tri-Fusion)** | `HM442`, `VA`, `LB2PLX5` (`LB2PLX5MidWare`) | Horizon X5 (`LB2PLX5Bsp`) | Mid-360 360 LiDAR + Stereo Vision + RTK | `boardid`, Mid-360 `ptp4l` bring-up, `eth0` link, GPIO `402`/`424` check |
| **LUBA 2 AWD / AWD X (1500 / 3000 / 5000 / 10000)** | `LB2PLX5`, `LUBA2` (`LB2PLX5MidWare`) | Horizon X5 | 3D LiDAR + Stereo Vision | `boardid`, DTS dump, wide dual-disk cutting deck checks |
| **LUBA 2 AWD X / Pro (Horizon X3)** | `HM441`, `VP`, `LB2PX3` (`LB2PX3Midware`) | **Horizon Sunrise X3** (`4.14.87`) | Stereo Vision + RTK (`SC132GS`/`GC2093`) | X3 kernel/boot port, 15-part layout, `ttyS1`/`ttyS2` MCU check |
| **LUBA mini / mini 2 AWD (800 / 1000 / 1500 LiDAR)** | `HM432`, `HM434`, `LMNX5A` (`LMNX5AMidWare`) | Horizon X5 | 3D LiDAR + Stereo Vision | `boardid`, DTS dump, AWD verification, MCU firmware versions |
| **LUBA 4 AWD (3000F / 6000F / 12000F)** | `HM610`, `LB4RK3576` (`LB4RK3576MidWare`) | **Rockchip RK3576** | 3D LiDAR + Stereo Vision | New SoC bring-up (kernel, FIT/boot layout, partitions, Wi-Fi/BT) |
| **YUKA (600 / 1000 / 1500 / 2000 LiDAR)** | `MN232`, `MN101`, `MN100` (`MN101X5MidWare`) | Horizon X5 | 3D LiDAR + Stereo Vision | `boardid`, DTS dump, sweeper-kit compatibility check |
| **YUKA mini / mini 2 Vision (500 / 700 / 800)** | `MN231`, `MN26001` (`YMNX5RMidware`) | Horizon X5 | Stereo Vision + NetRTK | Vision-only / RTK localization path without 3D LiDAR |
| **TARU AWD (3000F)** | `HM436`, `HM436_TARU_*` | Horizon X5 (unconfirmed) | 3D LiDAR + Stereo Vision | OTA/BSP capture, `boardid`, DTS dump, `models.rs` profile |
| **Maston Commercial (CM900 Flail / CM901 Rotary)** | `CM900`, `CM901`, `CM900A01`, `CM900RK3576` (`CM900RK3576MW`) | **Rockchip RK3576** | 360 LiDAR + Stereo Vision + NetRTK | Commercial RK3576 BSP capture, DTB, multi-deck MCU checks |
| **RTK Reference Stations** | `RTK0001`, `RTK310`/`MN320`, `RBS03` | STM32G0 / ESP32-S3 | `UM980` / `UM960E` + LoRa | Recovery validation (`libremotionctl rtk`) and EU/US LoRa captures |

*Have an older RTK-only LUBA 1, an `HM435` / `HM620` chassis, or another Mammotion variant? It likely shares the same MCU framing and OTA container format. Open an issue or follow the AI-assisted guide below.*

### Beyond Mammotion: Related Platforms & Future Port Targets

While `libremotion-hw` currently targets Mammotion's AgileX-derived `STM32H5` UART framing (`libagl_capi`), the core `libreMotion` stack (`x5-kernel`, pure-source Rust `libremotion-map` / `libremotion-nav` / `libremotion-esphome` local autonomy, Web Studio, `Livox Mid-360` / `RoboSense` / `Hesai` LiDAR pipelines, and `Unicorecomm` RTK tools) is modular. Several wire-free robotic mowers sold in Europe run on the **exact same `D-Robotics / Horizon Sunrise 5 (X5)` SoC** or share the same **Embedded Linux SoC + Real-Time MCU + 3D LiDAR / RTK** architecture.

If you own or research any of the platforms below and want to help explore local-only, de-clouded NixOS / Rust ports, we want to hear from you:

#### 1. Same Compute SoC (`D-Robotics / Horizon Sunrise 5` & `Sunrise 3`)

| Brand & European Models | Compute SoC | Sensors & Drive | Shared Foundation & Research Needed |
| :--- | :--- | :--- | :--- |
| **ECOVACS GOAT A-Series & O-Series** (`GOAT A3000 LiDAR`, `GOAT A2500 RTK`, `GOAT A1600 RTK`, `GOAT O1200 RTK`, `GOAT O800 RTK`, `GOAT O500 Panorama`) | **D-Robotics Sunrise 5 (Horizon X5)** (10 TOPS BPU) | Dual/360 3D LiDAR or RTK + Stereo/ToF AI Vision | Same Horizon X5 SoC, Hobot/D-Robotics Linux BSP, and VPF camera pipeline; needs UART/boot-chain recon, AVB/Secure-Boot check, and MCU protocol mapping |
| **ECOVACS GOAT G1 Series** (`GOAT G1`, `GOAT G1-800`, `GOAT G1-2000`) | **Horizon Sunrise X3M** (5 TOPS BPU) | Panoramic + Fisheye Vision + UWB beacons | Same Horizon X3 SoC family as `LUBA 2 AWD X` (`HM441`); needs partition/boot dump and MCU framing analysis |
| **Roborock RockMow & RockNeo Series** (`RockMow Z1` AWD, `RockMow S1`, `RockNeo Q1`) | **D-Robotics Sunrise 5 (Horizon X5)** (10 TOPS BPU) | 4-motor AWD (`Z1`), RTK + Multi-Camera VSLAM / 3D LiDAR | Same Horizon X5 SoC (plus 4-wheel AWD kinematics on `RockMow Z1`); needs PCB/UART teardown, bootloader lock check, and chassis MCU protocol capture |
| **Quectel `SH602HA-AP` (`QSM602HA-GL`) & Fibocom Sunrise-5 ODM Mowers** (e.g. `DCK / Dongcheng TERRAINA` and OEM tool brands) | **D-Robotics Sunrise 5 (X5M)** / **Sunrise 3** | Turnkey RTK + Binocular VIO + 3D LiDAR | Turnkey Linux compute modules adopted by power-tool OEMs entering Europe; needs carrier-board DTB dumps and MCU interface docs |
| **AgileX Robotics Mobile Bases** (`LIMO` / `LIMO Pro`, `Scout Mini`, `Bunker`) | **RDK X3 / RDK X5** or Jetson + STM32 | 3D LiDAR + Depth Cam + CAN/UART chassis | Direct parent-company lineage of Mammotion's `agilex_*` kernel drivers and `libagl_capi` stack; ideal non-mower testbeds |

#### 2. OEM Twins & Related Embedded-Linux + 3D-LiDAR / RTK Mowers (Europe)

| Brand & European Models | OEM Twin / Sibling Platform | Shared Sensors & Architecture | Research Needed |
| :--- | :--- | :--- | :--- |
| **Kärcher `RCX 6`** | **Sunseeker `Orion X7` / `Elite X7`** (`Elite X3`, `X5`, `V3`) | AWD chassis, **Unicorecomm `UM980` / `UM960`** RTK + 3D Stereo VSLAM on Embedded Linux SoC + real-time MCU | Internal PCB photos, Linux SoC & boot medium recon, MCU UART/CAN framing |
| **Dreame `Roboticmower A1` / `A1 Pro` / `A2`** | **MOVA `600` / `1000` / `LiDAX`** (Dreame sub-brand) | Embedded Linux SoC + **Hesai `JT16`** 360 3D LiDAR (also present in Mammotion `LB2PLX5` sensor configs); AI camera on `A2` | UART/root recon, bootloader verification, `JT16` transport, and motor-MCU protocol |
| **Anker `eufy E15` / `eufy E18`** | **TerraMow `S800` / `S1200` / `V600` / `V1000`** (Muxin OEM) | Shared hardware base: Embedded Linux SoC + multi-camera Stereo VSLAM + real-time MCU (no RTK mast) | Teardown, SoC/ISP identification, boot chain, and motor-MCU interface |
| **Hookii `Neomow X` / `Neomow X Pro`** | In-house platform | **Livox `Mid-360`** Ethernet 3D LiDAR (same sensor as `LUBA 3 AWD` `HM442`) + Embedded Linux SLAM + MCU | Linux board/partition recon and chassis MCU serial/CAN protocol |
| **Segway `Navimow i105E / i108E`, `H-Series`, `X3-Series`** | Willand / Ninebot | Embedded Linux + custom RTK + Vision; newer LiDAR models use **RoboSense** solid-state LiDARs (`E1R` / `E2`) | Hardware recon, Secure-Boot status, and internal bus architecture |
| **FJDynamics `FJD FR4000`** | **Sveaverken `Blix`** (sister brand) | Shared Embedded Linux + RTK-GNSS + Stereo Vision + industrial motor-MCU platform | Board recon, GNSS/camera wiring, and MCU command framing |
| **Anthbot `Genie 600 / 1000 / 3000`** | **LDROBOT** (in-house mower brand) | Embedded Linux SoC + quad-camera Stereo Vision + RTK + MCU | PCB/UART teardown and sensor/MCU interface documentation |
| **Cramer `AiConic` Series** | **Greenworks** (Globe Tools platform) | Embedded Linux NPU board + RTK + camera/radar + IMU + motor MCU | Linux board identification, debug headers, and CAN/UART motor bus |

> [!NOTE]
> **Exploratory research only (do not flash Mammotion images onto third-party mowers):** Non-Mammotion platforms use different partition layouts, motor-MCU protocols, and potentially locked bootloaders (AVB / Secure Boot). Never run `scripts/flash-mower.sh` against non-Mammotion hardware. To contribute hardware recon for a port, open an issue with **read-only findings** (PCB photos, SoC/eMMC markings, UART boot logs, DTB/partition tables, or bus captures, scrubbed of all serials, MACs, IPs, and credentials per [`CONTRIBUTING.md`](CONTRIBUTING.md)).

---

## `libremotionctl` CLI (Human & AI-Agent)

[`crates/libremotion-cli`](crates/libremotion-cli) builds **`libremotionctl`**, a single zero-bloat Rust binary replacing proprietary factory/dealer PC tools (`MammotionKit`, `MamoSuite`) with deterministic human tables and `--json` envelopes (exit codes `0`, `2`, `3`, `4`, `5`):

```sh
# Machine-readable schema and AI-agent workflow guide
libremotionctl capabilities --json
libremotionctl agent-guide

# Models, RTK stations, and numeric error-code lookup
libremotionctl models list
libremotionctl models show uY54W5rM8YH
libremotionctl models --rtk list
libremotionctl errors lookup 2800

# Offline .ota / .zip firmware inspection, unpacking, and rollback-aware diffing
libremotionctl ota inspect firmware/ota/2.3.35.18
libremotionctl ota unpack release.zip --out ./unpacked
libremotionctl ota diff old-release new-release

# Read-only factory diagnostics (model-scoped, replayable offline via --replay)
libremotionctl diag list --model HM442
libremotionctl diag bms --replay bms.jsonl --json
libremotionctl bench <test-key> --model HM432 --port /dev/ttyUSB0 --allow-actuators --confirm-blades-removed

# RTK base-station recovery, RTCM3 CRC-24Q scan, and RTK3 LoRa decoding
libremotionctl rtk probe --port /dev/ttyUSB0
libremotionctl rtk flash luba_v087_base.bin --dry-run
libremotionctl rtk rtcm-scan stream.bin
libremotionctl rtk lora-decode capture.bin --out-rtcm rtcm.bin

# PII-scrubbed hardware recon report for PRs + gated live mower REST API client
libremotionctl recon --ota release.zip --model HM442 --format md --out recon.md
libremotionctl --host <mower-ip>:8080 api status --json
libremotionctl --host <mower-ip>:8080 api snapshot --out snapshot.png
```

Actuator tests (`bench`), live RTK flashes (`rtk flash` without `--dry-run`), and `api settings --blades-armed true` fail safely with exit code `3` (`SAFETY_GATE_BLOCKED`) unless explicitly confirmed.

---

## I have a Mammotion that's not listed as supported, what can I do?

You do not need to be a kernel hacker to help add your mower. If you have local access to your mower on your home network and use an AI coding agent (Codex, Gemini, Cursor, etc.), clone this repository and paste this prompt:

```text
I own a Mammotion <MODEL NAME> (optional IP: <MOWER_IP>).
I want to add support for it to libreMotion and prepare a clean pull request.

Please read AGENTS.md, CONTRIBUTING.md, docs/models-hardware-matrix.md,
docs/reverse-engineering.md, and docs/boot-flow.md first.
Run `cargo run -p libremotion-cli -- capabilities --json` and `agent-guide`.
Follow the exact workflow step by step:
1. Run read-only discovery with `libremotionctl` (`probe`, `diag bms/motors/sensors`,
   `ota inspect` on any local `.ota`/`.zip`, and `recon --format md --json` to auto-scrub
   serials, MACs, SSIDs, IPs, modem IDs, and secrets). Do NOT modify any partition,
   bootloader, or stock firmware, and do NOT enable actuators.
2. Check if the model matches an existing entry via `libremotionctl models list --json`
   (slugs, internal codes, middleware/BSP IDs, and product keys).
3. Unpack and diff firmware locally (kept gitignored) using `libremotionctl ota unpack` /
   `ota diff` and `scripts/diff-firmware.py` to verify dimensions, middleware ID, MCU
   protocol revisions, `io_map.json`, and DTB differences against the closest model.
4. Add or update the model profile in crates/libremotion-hw/src/models.rs and create
   nix/models/<slug>.nix (plus register it in nix/models/default.nix).
5. Verify offline first with `cargo test --workspace` and a simulator run
   (`--backend sim --model <slug>`), plus a NixOS firmware build if the SoC is supported.
6. Walk me through the guarded A/B trial boot and 7-stage bring-up with blades disarmed
   only after I explicitly confirm.
7. Run the secret/private-data audit from CONTRIBUTING.md, show me the full diff, and help
   me open a clean PR with the scrubbed `recon` report and verification checklist filled out.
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
    AI["Optional OpenAI-Compatible VLM<br/>Ollama • vLLM • LiteLLM • OpenRouter"]
    OTA["Passive OTA Manifest Archive<br/>/userdata/ota-manifests/"]
  end

  DAEMON <--> WEB
  DAEMON <--> HA
  DAEMON -. "opt-in /v1/chat/completions" .- AI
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
| [`crates/libremotion-cli`](crates/libremotion-cli) | `libremotionctl`: cross-platform human & AI-agent CLI for `ota`, `diag`, `bench`, `rtk`, `errors`, `recon`, and `api` |

---

## Bring Your Own AI (OpenAI-Compatible Vision & Auto-Map)

**libreMotion** supports real multimodal Vision AI through any **OpenAI-compatible `/v1/chat/completions` endpoint**. Keep inference 100% on your home LAN with **Ollama**, **vLLM**, **LM Studio**, **llama.cpp**, or **LiteLLM**, or point it at a cloud gateway such as **OpenRouter** or **OpenAI** with an API key file.

AI stays strictly **opt-in**, and the deterministic LiDAR `ObstacleShield` always enforces zero-latency hardware safety stops first.

### What Your Vision Model Can Do

- **Live Multimodal Obstacle Triage (`POST /api/ai/triage-now` & automatic triage worker):** sends the fused `SC132GS` grayscale camera frame and projected 3D LiDAR cluster overlay (`GET /api/snapshot.png`) to your VLM and classifies detections into `tall_weed_or_grass` (mow through), `bypassable_clutter` (local bypass), `animal_or_person` (safe pause), or `entanglement_or_trap` (hard stop). Every event is saved with its annotated PNG under `/userdata/ai-events` and exposed via `GET /api/ai` and `GET /api/ai/event.png?id=<event-id>`.
- **Metric Bird's-Eye-View (BEV) Semantic Auto-Mapper (`POST /api/ai/automap/propose`, `GET /api/ai/automap/bev.png`, `POST /api/ai/automap/apply`):** renders an annotated top-down map labeling outer edges (`E0..En`), interior obstacle candidates (`O0..Om`), and the dock (`D`). Your VLM proposes surface-specific edge margins (`flush_pavers`, `lawn_edge`, `mulch_bed`, `wall_or_fence`, `gravel`, `dropoff_or_water`) and `no_go_zones` as a previewable diff in Web Studio before anything is applied.
- **Independent Fast vs. Reasoning Model Slots:** assign a fast model to live obstacle triage (`--ai-triage-model`) and a stronger reasoning VLM to BEV auto-mapping (`--ai-automap-model`).

### Local LAN Example (Ollama / vLLM / LM Studio)

No API key is required when running a local OpenAI-compatible server on your LAN:

```sh
libremotiond \
  --ai-enable \
  --ai-base-url http://192.168.1.50:11434/v1 \
  --ai-triage-model qwen2.5-vl:7b \
  --ai-automap-model qwen2.5-vl:32b
```

### Cloud Gateway Example (OpenRouter / OpenAI)

```sh
libremotiond \
  --ai-enable \
  --ai-base-url https://openrouter.ai/api/v1 \
  --ai-key-file /run/secrets/ai_api_key \
  --ai-triage-model google/gemini-2.5-flash \
  --ai-automap-model anthropic/claude-sonnet-4
```

### Declarative NixOS Configuration

```nix
libremotion.ai = {
  enable = true;
  baseUrl = "http://192.168.1.50:11434/v1"; # or https://api.openai.com/v1
  apiKeyFile = null; # or config.sops.secrets.ai_api_key.path
  triageModel = "qwen2.5-vl:7b";
  autoMapModel = "qwen2.5-vl:32b";
};
```

Toggle triage on or off anytime from Web Studio, Home Assistant, or `POST /api/ai {"triage_enabled": false}`.

---

## Optional Mammotion App & Cloud Compatibility (Without the Backdoors)

Want to keep using the official Mammotion mobile app over **BLE or Cloud** just like stock firmware? You can, **strictly opt-in** and toggleable at runtime (`--mammotion-compat`, Home Assistant switches, or Web Studio sidebar). It is never mandatory for local operation.

When enabled, `libremotion-mammotion` speaks the native protocol behind the hard-coded firewall in [`crates/libremotion-mammotion/src/security_filter.rs`](crates/libremotion-mammotion/src/security_filter.rs) (zero shell or subprocess APIs):

| Allowed (Normal App Controls) | Permanently Blocked (Backdoors & Telemetry) |
| :--- | :--- |
| Mowing start/pause/stop/dock & zone selection | **Remote root/SSH activation** (`device_config_resp_service` / `device_config_req` `code=7`) |
| Map/pose reporting, schedules, cutting height | **Forced cloud OTA flashes** (`ota_upgrade_service`, `MctlOta` `3/4/5`); manifests archived passively to `/userdata/ota-manifests/` |
| Headlights / auto-headlights, rain protection | **Arbitrary file transfers & off-chip flash writes** (`device_file_config_service`, `DrvUploadFile*`, `FileTransferRequest`, `SysOffChipFlash`, `cfg_restore`) |
| Reverse safety mode, child protection, audio volume | **Raw `msgbus_pkt` & DDS debug injection** (`MctlSys 53..55, 57..58`, `DrvDebugDdsZmq`, `PdtMessage`, `MctlCfg`) |
| Local BLE setup & status updates | **Blackbox uploads** (`code=16`, `data_trace_service`), **cloud Wi-Fi mutations**, and **uninvited FPV camera streaming** (`SocMul 3..6, 11`) |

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

## 6-Layer Dual-Slot A/B Failsafe & Stock Rollback

### Stage 1: Initial Flash from Stock (Minimal Bricking Risk & Instant Stock Rollback)

When installing `libreMotion` onto a stock Mammotion mower for the first time, `scripts/flash-mower.sh` writes **only** to the unmounted inactive partition (`_a` or `_b`). It leaves `miniboot`, `uboot`, `vbmeta`, `factory`, and your running stock Mammotion slot completely untouched, so bricking risk is minimal:

- **Automatic failover autoboot to stock:** the first boot is armed with `--tries 3` and the `dw-wdt` hardware watchdog. If the kernel, drivers, Wi-Fi, SSH, or `libremotiond` fail to boot or fail the 90s health soak, U-Boot automatically falls back and boots your untouched stock Mammotion slot.
- **Voluntary 1-command rollback to stock:** even after `libreMotion` marks itself confirmed (`successful_boot=true`) on the first slot, stock Mammotion stays intact and kernel-locked read-only (`blockdev --setro`) on the peer slot until you run a second flash. Return to stock anytime during testing with:
  ```sh
  ssh root@<mower-ip> 'libremotiond slot rollback && reboot'
  ```
- **Optional raw backup before Stage 2:** if you want to be able to restore stock Mammotion even after promoting both slots to `libreMotion`, dump the stock `boot` and `system` partitions over SSH before running your second flash.

### Stage 2: Symmetric Dual-Slot `libreMotion` (`slot_a` <-> `slot_b`)

Once you are happy with `libreMotion`, flashing a second time (or applying your first upgrade) writes `libreMotion` to the second slot as well, resolving `/` dynamically via `/dev/root`. No stock firmware stays behind to accidentally run vendor `fota`, and upgrades or downgrades alternate cleanly between confirmed `libreMotion` generations in a single reboot.

Six independent failsafe layers guard every boot and update:

1. **Kernel-level read-only locks (`preInitScript`):** locks `GPT`, `miniboot`, `uboot_a/b`, `ubootenv`, `vbmeta_a/b`, `factory`, both `boot`/`system`/`hbre`/`app` A/B pairs (`p10..p17`), and the peer `liferec` slot via `blockdev --setro` before Stage 2.
2. **U-Boot `ab_select` + hardware watchdog:** trial boots arm `--tries 3`, `dw-wdt` (`15s` runtime / `30s` reboot), and `panic=5`.
3. **Stage-2 dead-man backstop (`135s`):** logs diagnostics and rolls back `misc` BCB to the confirmed peer slot if neither Phase 1 nor local readiness signals appear.
4. **Auto-confirm soak (`90s`):** confirms `successful_boot=true` only after sustained network and control-plane health checks; rolls back on the final try.
5. **Always-on `yuka-runtime-guardian`:** RescueParty boot-streak rollback (`> 3`), local daemon watchdog (`50s` restart / `180s` rollback), and two-tier Wi-Fi self-healing (`30s` restart / `90s` USB `gpio499` power cycle).
6. **STM32H5 power-off handshake (`0x4C`):** cleanly latches battery state, logs power events, and calls `sync()` before the MCU cuts DC power.

See [`docs/boot-flow.md`](docs/boot-flow.md) for full details and [`scripts/flash-mower.sh`](scripts/flash-mower.sh) for the dual-slot ping-pong updater.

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

### 3. Flash a prebuilt GitHub Release image (no NixOS required)

Download the latest `libremotion-yuka-mini2-800-lidar-<version>.tar.zst` (or `.tar.gz`) archive from GitHub Releases, verify checksums, and flash safely with your SSH public key:

```sh
tar -xf libremotion-yuka-mini2-800-lidar-<version>.tar.gz
cd libremotion-yuka-mini2-800-lidar-<version>
sha256sum -c SHA256SUMS
./scripts/flash-mower.sh . <mower-ip> --ssh-key ~/.ssh/id_ed25519.pub
```

Wi-Fi is inherited automatically from `/userdata/wpa_supplicant.conf` or stock `/usr/config/wifi_list.json`. See [`docs/github-releases.md`](docs/github-releases.md) for details and standalone `libremotionctl` downloads.

**First flash from stock?** `scripts/flash-mower.sh` writes only the inactive `_a` or `_b` partition, leaves your running stock Mammotion slot untouched with automatic failover autoboot on failure, and keeps 1-command rollback (`libremotiond slot rollback && reboot`) available until you run a second flash.

### 4. Build the NixOS firmware bundle from source (on `x86_64-linux`)

```sh
nix build .#packages.x86_64-linux.firmwareBundle
```

This produces `boot.fit`, `system.img` (checked `< 512 MiB` with `e2fsck -nf`), kernel config diff, merged modules, and `SHA256SUMS`.

### 5. Flash a self-built bundle (guarded A/B trial boot)

```sh
./scripts/flash-mower.sh ./result <mower-ip>
```

The script validates SHA-256 checksums locally, checks SSH key presence (blocking lockout on generic images unless `--ssh-key` or `/userdata/.ssh/authorized_keys` is present), detects the active slot (`a` or `b`), verifies it is confirmed healthy, writes `boot`/`system` directly to the unmounted inactive peer slot with `blockdev --setrw`/`--setro` bracketing and full readback SHA-256 verification, arms `--tries 3`, reboots once, and waits for the 90s auto-confirm soak.

**First flash from stock?** Only the inactive `_a` or `_b` partition is written. Your active stock Mammotion slot stays intact for automatic failover autoboot if anything fails, and you can roll back voluntarily via `libremotiond slot rollback && reboot` until a second flash overwrites the peer slot.

---

## Documentation

- [`CONTRIBUTING.md`](CONTRIBUTING.md): complete human + AI-agent guide for porting new Mammotion models
- [`AGENTS.md`](AGENTS.md): concise agent entry point and safety boundaries
- [`docs/models-hardware-matrix.md`](docs/models-hardware-matrix.md): verified hardware matrix across Horizon X3, Horizon X5, RK3576, and RTK stations
- [`docs/github-releases.md`](docs/github-releases.md): downloading and flashing prebuilt images without NixOS + CI/Release guide
- [`docs/nixos-image.md`](docs/nixos-image.md): pure-source NixOS image architecture & sizing
- [`docs/boot-flow.md`](docs/boot-flow.md): Horizon X5 boot chain & 6-layer A/B failover
- [`docs/home-assistant.md`](docs/home-assistant.md): ESPHome API, custom integration, and Lovelace card
- [`docs/reverse-engineering.md`](docs/reverse-engineering.md): `.ota` descrambling, container layout & `diff-firmware.py` loop
- [`docs/protocols.md`](docs/protocols.md): MCU framing, sensors, LiDAR/camera extrinsics & coordinate frames
- [`docs/hardware.md`](docs/hardware.md) & [`docs/partitions.md`](docs/partitions.md): hardware notes & partition map
- [`docs/custom-kernel-drivers.md`](docs/custom-kernel-drivers.md): `agilex-compat`, `rtl8733bu`, `rtk-btusb`, and X5 camera stack

---

## FAQ

**Can flashing libreMotion brick my mower, and can I roll back to stock Mammotion?**
Bricking risk during initial flashing is minimal, provided you use `scripts/flash-mower.sh` and never write to `miniboot`, `uboot`, `vbmeta`, `factory`, or the currently booted active slot. The first flash writes only the unmounted inactive partition (`_a` or `_b`), verifies full readback SHA-256 checksums, and arms a 3-try U-Boot + hardware-watchdog trial boot (`--tries 3`) so any failure triggers automatic failover autoboot back to your untouched stock Mammotion firmware. Even after `libreMotion` confirms healthy, stock Mammotion stays locked read-only on the peer slot so you can roll back anytime with `libremotiond slot rollback && reboot` until you deliberately flash a second time (optionally back up the raw stock `boot` and `system` partitions beforehand if you want to restore stock later).

**Why does `system_a` / `libremotiond` use lowercase while docs say `libreMotion`?**
**libreMotion** is the project and org name; Rust crates (`libremotion-*`), binary (`libremotiond`), and Nix option namespaces (`libremotion.*`) stay lowercase to follow Rust and Nix conventions.

**Are upstream Mammotion firmware bug fixes tracked?**
Yes. `scripts/unpack-release.py` and `scripts/diff-firmware.py` unpack `.ota` releases rootlessly and diff configs, nanopb/DDS/protobuf definitions, and ELF strings across versions so fixes can be ported cleanly into libreMotion. See [`docs/reverse-engineering.md`](docs/reverse-engineering.md).

**Is this affiliated with Mammotion?**
No. libreMotion is an independent community project. Mammotion, LUBA, and YUKA are trademarks of their respective owners.

---

## License

[MIT + No Claude (MITNC-1.0)](LICENSE) (`SPDX-License-Identifier: LicenseRef-MITNC-1.0`) for libreMotion source code, documentation, and assets. External kernel/driver inputs (`x5-kernel`, `x5-drv-camsys`, `rtl8733bu`) retain their upstream licenses.
