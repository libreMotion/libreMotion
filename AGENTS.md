# AGENTS.md

Instructions for AI coding agents working in **libreMotion** (pure-source NixOS firmware and local Rust robotics stack for Mammotion robotic lawn mowers).

## Naming Convention

- Use **`libreMotion`** (lowercase `l`, uppercase `M`) in documentation, UI labels, comments, and descriptions.
- Keep Rust crate names (`libremotion-*`), binaries (`libremotiond`, `libremotionctl`), and Nix option namespaces (`libremotion.*`) lowercase.

## Repository Layout

- `crates/libremotion-map/`: lawn zones, boundaries, no-go zones, path planning
- `crates/libremotion-nav/`: `ObstacleShield`, dock/undock state machine, autonomous navigator
- `crates/libremotion-hw/`: `models.rs` multi-mower & RTK registry, X5 VPF/ION `SC132GS` camera, LiDAR, IMU, EKF/NDT localization, MCU framing, A/B slot control, simulator
- `crates/libremotion-esphome/`: brokerless ESPHome Native API (`:6053`), mDNS, optional MQTT bridge
- `crates/libremotion-mammotion/`: optional `--mammotion-compat` firewall (`403` blocks OTA updates, archives manifests to `/userdata/ota-manifests/`)
- `crates/libremotion-cli/`: `libremotionctl` human and AI-agent CLI (model-scoped factory diagnostics, error catalog, OTA/RTK/LoRa/RTCM3 tools, PII-scrubbing `recon`, gated HTTP `api` client)
- `crates/libremotiond/`: HTTP API & Web Studio (`:8080`), CLI (`models`, `slot`, `wifi`, `healthcheck`), AI triage hook
- `nix/`: `module-mammotion.nix` (primary), `module-yuka.nix` (legacy alias), `models/<slug>.nix`, `libremotionctl.nix`, `boot-fit.nix`, `kernel-x5.nix`, `system-image.nix`
- `.github/workflows/`: `ci.yml` (hygiene, Rust tests, Nix builds) and `release.yml` (multi-platform `libremotionctl` + prebuilt firmware bundles)
- `ha-integration/libremotion_mower/` & `ha-card/libremotion-mower-card.js`: Home Assistant wrapper & Lovelace card
- `scripts/`: `ato_decode.py`, `unpack-release.py`, `diff-firmware.py`, `flash-mower.sh`
- `docs/`: `models-hardware-matrix.md`, `github-releases.md`, `boot-flow.md`, `reverse-engineering.md`, `protocols.md`, `nixos-image.md`, `home-assistant.md`, `hardware.md`, `partitions.md`, `custom-kernel-drivers.md`

## Standard Commands

```sh
cargo test --workspace
cargo run -p libremotiond -- models
cargo run -p libremotion-cli -- capabilities --json
cargo run -p libremotiond -- --backend sim --model yuka-mini2-800-lidar --bind 127.0.0.1:8080 --data-dir /tmp/lm-sim
nix fmt
nix flake check
nix build .#packages.x86_64-linux.libremotionctl
nix build .#packages.x86_64-linux.firmwareBundle
```

## Adding a Mower or Porting Upstream Fixes

Follow [`CONTRIBUTING.md`](CONTRIBUTING.md) step by step:
1. Read-only LAN discovery (SoC, `boardid`, `/proc/cmdline`, partitions, USB/I2C, DTS, `factory/` extrinsics).
2. Rootless OTA unpack and diff via `scripts/unpack-release.py` and `scripts/diff-firmware.py`.
3. Update `crates/libremotion-hw/src/models.rs` and `nix/models/<slug>.nix` (+ `nix/models/default.nix`).
4. Verify offline (`cargo test --workspace`, sim run, `firmwareBundle` build, `system.img < 512 MiB`, `e2fsck -nf`).
5. Run the guarded A/B flash (`scripts/flash-mower.sh`) and 7-stage bring-up only with explicit user confirmation.

## Hard Safety Boundaries

- **Never** commit vendor firmware dumps, `.ota` files, private keys, Wi-Fi PSKs, serials, tokens, or personal maps (`firmware/`, `campaign-private/`, `handoff/`, `security/` stay local and gitignored).
- **Never** write to `miniboot`, `uboot`, `ubootenv`, `vbmeta`, `factory`, or the currently booted active slot (`scripts/flash-mower.sh` writes only the unmounted inactive peer slot).
- **Never** arm blades (`blades_armed: true`) during bring-up Stages 0 through 5 or without explicit owner confirmation.
- **Never** bypass `scripts/flash-mower.sh` SHA-256 / fallback / readback checks.
- Stage specific files only (never `git add .` or `git add -A`) and keep commits focused and reversible.
- Run the pre-PR secret scan in `CONTRIBUTING.md` before committing or opening a PR.
