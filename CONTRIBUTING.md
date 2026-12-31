# Contributing to libreMotion (Human & AI-Agent Guide)

Thank you for helping expand **libreMotion** to more Mammotion robotic lawn mowers!

This guide documents the **exact engineering loop** used to bring up the first Tier 1 model (`yuka-mini2-800-lidar`) and port upstream bug fixes, written so both humans and AI coding agents can follow it safely from home-network discovery all the way to a clean pull request.

---

## 1. Non-Negotiable Safety & Clean-Room Rules

Before touching any mower or submitting code, enforce these invariants:

1. **Never commit vendor firmware, private dumps, or secrets.**
   Keep `.ota` files, unpacked rootfs trees, DTS extracts containing device serials, Wi-Fi PSKs, SSH private keys, MQTT/cloud credentials, RSA keys, and personal lawn maps out of Git (`firmware/`, `campaign-private/`, `handoff/`, and `security/` are local-only).
2. **Never write to `miniboot`, `uboot`, `ubootenv`, `vbmeta`, `factory`, or the currently booted active slot.**
   Install and upgrade `libreMotion` exclusively via `scripts/flash-mower.sh`, which flashes only the unmounted inactive peer slot (`slot_a` <-> `slot_b`) after verifying the active slot is confirmed healthy (`successful_boot=true`, `tries_remaining >= 1`).
3. **Keep blades disarmed (`blades_armed: false`) through bring-up Stage 6.**
   Never test drive or blade commands near people, pets, or fragile objects.
4. **Never substitute unguarded flashing commands** or bypass `SHA256SUMS` / readback verification.
5. **Preserve unrelated files and use explicit Git staging.** Do not run `git add .` or `git add -A`.

---

## 2. Step 1: Read-Only Hardware Discovery on Your LAN

Start with the cross-platform `libremotionctl` CLI to inspect profiles, probe transports, and generate a PII-scrubbed recon report:

```sh
# Inspect CLI contract and AI-agent workflow
libremotionctl capabilities --json
libremotionctl agent-guide

# List known mower and RTK base-station profiles
libremotionctl models list
libremotionctl models --rtk list

# Read-only transport probe and diagnostics (serial, UDP bridge, or --replay capture.jsonl)
libremotionctl probe --port /dev/ttyUSB0 --baud 1152000 --json
libremotionctl diag list --model HM432 --json
libremotionctl diag bms --replay capture.jsonl --json

# Build a scrubbed PR-ready recon report (redacts serial suffixes, MACs, IPs, UIDs, secrets)
libremotionctl recon --model <model-code> --probe probe.json --format md
```

If you already have root/read-only shell access to your mower on your home LAN (`<mower-ip>`), collect **non-sensitive** hardware metadata only. Do not print `/usr/liferec/shadow`, Wi-Fi configs, tokens, certificates, or cloud credentials.

```sh
ssh root@<mower-ip> '
  echo "=== UNAME ==="; uname -a
  echo "=== CMDLINE ==="; cat /proc/cmdline
  echo "=== PARTITIONS ==="; cat /proc/partitions
  echo "=== DT MODEL ==="; tr "\0" "\n" < /proc/device-tree/model 2>/dev/null || true
  echo "=== DT COMPAT ==="; tr "\0" " " < /proc/device-tree/compatible 2>/dev/null; echo
  echo "=== USB ==="; lsusb 2>/dev/null || cat /sys/kernel/debug/usb/devices 2>/dev/null | head -n 60 || true
  echo "=== MODULES ==="; lsmod 2>/dev/null || true
  echo "=== NAV CFGS ==="; ls /app/pkgs/nav/versions/ 2>/dev/null || true
'
```

Also inspect (locally, without pasting secrets):

- Exact chassis & sensor calibration files under `/usr/factory/` (e.g., `lidar_parameters.yaml`, camera intrinsics/extrinsics, IMU bias)
- Exact board ID (`boardid-0xXXXX`) from `/proc/cmdline` or U-Boot FIT metadata
- SoC family: **Horizon X3** (`HM441`/`LB2PX3`, Linux `4.14.87`), **Horizon X5** (`hobot`, `MN260`/`HM432`/`HM442`, Linux `6.1.83`, including `Mid-360` gPTP Ethernet on `HM442`), or **Rockchip RK3576** (`LUBA 4 AWD`, `LB4RK3576`/`CM900RK3576`)
- Current firmware version & module versions (for release diffing in Step 2)

See [`docs/models-hardware-matrix.md`](docs/models-hardware-matrix.md) for the verified multi-model and RTK base-station hardware matrix.

Check whether your model's internal code or middleware ID is already registered:

```sh
cargo run -p libremotiond -- models
libremotionctl models list
```

---

## 3. Step 2: Rootless OTA Unpacking & Upstream Diff Loop

libreMotion tracks upstream Mammotion bug fixes cleanly without executing vendor binaries or needing root on your workstation.

### Passive manifest capture

When running `libremotiond` with `--mammotion-compat`, `security_filter.rs` keeps `ota_upgrade_service` blocked (`403`) while archiving incoming JSON manifests (sanitized filename, `<= 64 KiB`, `0600`) to `/userdata/ota-manifests/<version>.json`.

### Pure-Rust OTA inspect, unpack, and diff (`libremotionctl`)

For fast cross-platform inspection (including the fixed strict `b + 32 < len` 32-byte descramble boundary check), use `libremotionctl`:

```sh
libremotionctl ota inspect firmware/ota/<version> --json
libremotionctl ota unpack firmware/ota/<version> --out /tmp/fw-<version>-unpacked
libremotionctl ota diff firmware/ota/<old-version> firmware/ota/<new-version> --json
```

### Rootless Python unpack (full ext4, nanopb, and ELF diffs)

`scripts/ato_decode.py` implements the sparse 32-byte XOR descramble used by `.ota` containers (`ATO?`, `CVQH`, `BUPG`). `scripts/unpack-release.py` unpacks an entire release directory without root privileges:

```sh
python3 scripts/unpack-release.py \
  --input firmware/ota/<version> \
  --output /tmp/fw-<version>-unpacked
```

Useful flags:
- `--download`: fetch missing HTTPS `.ota` payloads listed in `manifest.json` (MD5-verified against the manifest)
- `--skip-ext4`: inspect container headers, MCU binaries, and FIT/FDT DTB hashes only

### Multi-layer diff against a previous release

```sh
python3 scripts/diff-firmware.py \
  /tmp/fw-<old-version>-unpacked \
  /tmp/fw-<new-version>-unpacked \
  --proto-dir proto/vendor \
  --format markdown
```

This produces:
1. 9-module version & rollback matrix
2. Config and startup-script unified diffs (including `fs-app/pkgs/nav/versions/*.cfg`)
3. Pure-Python nanopb / DDS / embedded `FileDescriptorProto` diffs with `proto/vendor` coverage status
4. Core ELF `.text` / `.rodata` string diffs
5. Automated libreMotion crate impact summary

**Tip for new model ports:** Compare `fs-app/pkgs/nav/versions/<YOUR_MODEL>.cfg` against `MN26002_LIDAR.cfg` (the verified YUKA mini 2 baseline) to confirm exact chassis geometry, wheelbase, wheel radius, rotation center offset, blade width, cutting height limits, stereo baseline, and dock parameters. Also check whether all FIT DTBs match byte-for-byte or need a new board DTS.

See [`docs/reverse-engineering.md`](docs/reverse-engineering.md) for container format details.

---

## 4. Step 3: Add or Update a Model Profile

Every supported or candidate mower is declared in two places:

### A. Rust registry: `crates/libremotion-hw/src/models.rs`

Add a `pub static <MODEL_CONST>: MowerModelProfile` entry (or refine an existing Tier 2 entry) and include it in `ALL_MODELS`:

- `slug`: kebab-case identifier (e.g., `luba-mini2-awd-lidar`)
- `display_name`: human-readable name (e.g., `Mammotion LUBA mini / mini 2 AWD (...)`)
- `internal_codes`: exact vendor prefixes (`HM432`, `MN260`, etc.)
- `middleware_id`: upstream middleware package name (e.g., `LMNX5AMidWare`)
- `soc`: `SocFamily::HorizonX3`, `SocFamily::HorizonX5`, or `SocFamily::RockchipRk3576`
- `sensors`: `NavSensorStack::Lidar3dStereoVision`, `NavSensorStack::StereoVisionNetRtk`, or `NavSensorStack::TriFusionMid360StereoRtk`
- `tier`: keep `SupportTier::Tier2KinematicsReady` until live hardware verification passes; only promote to `SupportTier::Tier1Verified` with verified logs/evidence
- Geometry & docking values sourced directly from upstream `fs-app/pkgs/nav/versions/*.cfg`
- Add or update unit test assertions in `crates/libremotion-hw/src/models.rs`

RTK base-station profiles (`RTK0001_LUBA1`, `RTK310_MN320`, `RTK3_RBS03`) also live in `crates/libremotion-hw/src/models.rs` via `all_rtk_models()`. Cross-check hardware details against [`docs/models-hardware-matrix.md`](docs/models-hardware-matrix.md) before modifying a profile.

`NativeHardwareBackend` automatically reads `model.to_obstacle_shield_config()` and `model.to_navigator_config()`, and `libremotiond` exposes the active profile via `GET /api/models`, `GET /api/status`, and `GET /api/localization`.

### B. Nix board definition: `nix/models/<slug>.nix`

For **Horizon X5** models (once `boardid`, FIT node, DTS, and partitions are confirmed), copy `nix/models/yuka-mini2-800-lidar.nix` to `nix/models/<slug>.nix` and register it in `nix/models/default.nix`:

```nix
{
  slug = "<slug>";
  displayName = "Mammotion <MODEL>";
  soc = "horizon-x5";
  boardId = "boardid-0xXXXX";
  fdtNode = "fdtN";
  fdtDescription = "...";
  configDescription = "...";
  dtsFile = ../../firmware/extracted/kernel/<model>.dts;
  stockKernelConfig = ../../firmware/extracted/kernel/stock-6.1.83.config;
  rootDevice = "/dev/root";
  maxBootBytes = 134217728;
  maxSystemBytes = 536870912;
}
```

*For **Horizon X3** (`luba2-awd-x3`, Linux `4.14.87`) and **Rockchip RK3576** (`luba4-awd`, `CM900RK3576`) models, start by documenting the partition map, boot chain, and DTS in a dedicated PR before wiring a new kernel derivation alongside `nix/kernel-x5.nix`.*

### C. Naming conventions

- **Prose, UI, docs, and metadata:** `libreMotion` (lowercase `l`, uppercase `M`).
- **Rust crates, binaries, and Nix options:** lowercase (`libremotion-*`, `libremotiond`, `libremotionctl`, `libremotion.*`).

---

## 5. Step 4: Offline Verification (Always Before Hardware)

Run all offline checks before asking anyone to flash a mower:

```sh
# 1. Rust workspace tests (must pass 100%, zero warnings)
RUSTFLAGS="-D warnings" cargo test --workspace --locked

# 2. Verify CLI model discovery and libremotionctl contract
cargo run -p libremotiond -- models
cargo run -p libremotion-cli -- capabilities --json > /dev/null
cargo run -p libremotion-cli -- models list --json > /dev/null

# 3. Smoke-test the simulator with your model slug
cargo run -p libremotiond -- \
  --backend sim \
  --model <slug> \
  --bind 127.0.0.1:8080 \
  --data-dir /tmp/lm-sim-test

# 4. In another shell, check endpoints
curl -sf http://127.0.0.1:8080/api/models | head -c 400; echo
curl -sf http://127.0.0.1:8080/api/status | head -c 400; echo

# 5. Nix formatting & flake check (if Nix files changed)
nix fmt
nix flake check

# 6. Build libremotionctl and cross-compile firmware bundle (x86_64-linux builder)
nix build .#packages.x86_64-linux.libremotionctl
nix build .#packages.x86_64-linux.firmwareBundle
ls -lh result/boot.fit result/system.img
# Verify system.img < 536870912 bytes (512 MiB) and passes e2fsck -nf
e2fsck -nf result/system.img
```

---

## 6. Step 5: Guarded A/B Flash & 7-Stage Physical Bring-Up

Only proceed when **both** the board/DTS match and offline checks pass, and the owner explicitly confirms physical access to the mower:

```sh
# From a local Nix build (when your SSH key is baked into system.img or already in /userdata/.ssh/authorized_keys)
./scripts/flash-mower.sh ./result <mower-ip>

# From a prebuilt GitHub Release bundle (no NixOS required on your workstation)
./scripts/flash-mower.sh . <mower-ip> --ssh-key ~/.ssh/id_ed25519.pub
```

See [`docs/github-releases.md`](docs/github-releases.md) for downloading, verifying, and flashing prebuilt release archives without NixOS.

`scripts/flash-mower.sh` enforces:
- Local `SHA256SUMS` verification and partition-size bounds (`boot_a <= 128 MiB`, `system_a <= 512 MiB`)
- SSH lockout guard: installs `--ssh-key` idempotently into `/userdata/.ssh/authorized_keys` when supplied, and aborts before writing any partition if neither `/userdata/.ssh/authorized_keys` nor `system.img` contains a valid OpenSSH public key
- Active fallback verification (`successful_boot=true`, `tries_remaining >= 1` on the currently booted slot)
- Direct inactive-slot write (`slot_a` -> `slot_b` or `slot_b` -> `slot_a`) with `blockdev --setrw`/`--setro` bracket and full readback SHA-256 verification
- Trial boot armed with `--tries 3`, single reboot, and 90s auto-confirm soak (automatic failover autoboot to the previous confirmed slot on failure)
- **Initial flash from stock (minimal bricking risk & stock rollback):** on the first flash, the peer slot stays untouched with stock Mammotion kernel-locked read-only (`blockdev --setro`). If anything fails during boot or the 90s soak, U-Boot automatically falls back to stock Mammotion; even after confirmation, you can roll back anytime before a second flash via `ssh root@<mower-ip> 'libremotiond slot rollback && reboot'` (optionally back up the stock `boot`/`system` partitions before promoting both slots to `libreMotion`).

### 7-Stage Bring-Up Checklist

Run stages strictly in order. Stop immediately if any stage fails:

1. **Stage 0 (Dock & environment check):** Clear overhanging leaves, toys, or objects within ~0.5 m of the front bumper/camera. Confirm Wi-Fi RSSI, battery, and unobstructed exit lane.
2. **Stage 1 (Read-only boot & telemetry):** Verify `libremotiond slot status`, `/api/status`, `/api/localization` (`ekf.confidence`, `ndt_loaded`, `wifi_rssi_dbm`, `camera.age_ms`, `lidar_packets_ok`), and ESPHome `:6053` connectivity.
3. **Stage 2 (Camera & obstacle check, stationary):** Inspect `GET /api/snapshot.png` (sharp grayscale `SC132GS` image + aligned cyan LiDAR scanline) and `GET /api/camera.png` (top-down map). Confirm `nearest_obstacle_m` changes accurately when holding a flat target in front of the bumper.
4. **Stage 3 (Manual drive, `blades_armed: false`, low speed):** Confirm clear corridor, test gentle forward/reverse/turn pulses (`ManualDrive` auto-stops after 0.6 s TTL), and verify bumper/E-stop response.
5. **Stage 4 (Safety & Home Assistant toggles):** Test `reverse_safety_mode`, `child_protection`, Home Assistant `lawn_mower` / `device_tracker` entities, and Lovelace card updates.
6. **Stage 5 (Undock & return-to-dock, `blades_armed: false`):** Test `leaveDockDis` clearance, localization stability along the lawn edge, and clean docking alignment (`docking_speed_mps`).
7. **Stage 6 (Blade / full mow verification):** Only after Stages 0 to 5 pass reliably, verify blade lift/height control, stuck detection, and a supervised short mow in a cleared zone.

---

## 7. Step 6: Mandatory Pre-PR Secret Audit

Before committing or opening a pull request, scan every changed/added file to guarantee zero private data leaks:

```sh
git status
git diff --cached --stat
rg -n -i "(ssh-ed25519|ssh-rsa|BEGIN .* PRIVATE KEY|password\s*[:=]|psk\s*[:=]|api[_-]?key|token\s*[:=]|secret\s*[:=]|172\.16\.|192\.168\.[0-9]+\.[0-9]+)" \
  --glob '!firmware/**' --glob '!campaign-private/**' --glob '!handoff/**' --glob '!security/**' --glob '!target/**' \
  crates crates/libremotion-cli .github nix scripts docs ha-integration ha-card README.md CONTRIBUTING.md AGENTS.md || true
```

Review any matches carefully (example documentation placeholders like `<mower-ip>` are fine; real keys, IPs, serials, MACs, SSIDs, or tokens must be removed).

---

## 8. Pull Request Checklist

Include this summary in your PR description:

```markdown
## Model / Change
- Model name & internal code(s):
- SoC / board ID:
- Change type: [ ] New model profile  [ ] Nix board file  [ ] Upstream firmware fix  [ ] Driver / daemon  [ ] Docs

## Verification Performed
- [ ] `cargo test --workspace` passed (0 warnings)
- [ ] `libremotiond --backend sim --model <slug>` smoke-tested
- [ ] `nix fmt` & `nix flake check` passed (if Nix changed)
- [ ] `firmwareBundle` built, `system.img < 512 MiB`, `e2fsck -nf` clean (if image changed)
- [ ] Physical bring-up stages verified (blades disarmed through Stage 5): Stage ___
- [ ] Pre-PR secret scan clean (no vendor binaries, keys, serials, Wi-Fi creds, or personal maps)

## Notes / Open Questions
-
```

Thank you for helping make robotic lawn mowers genuinely local, inspectable, and owner-controlled.
