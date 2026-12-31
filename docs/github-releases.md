# GitHub Releases and CI

libreMotion publishes standalone `libremotionctl` binaries and prebuilt NixOS firmware bundles through GitHub Actions. You can flash and manage a mower without installing NixOS on your workstation.

## Published Release Assets

Each release publishes these files and matching `.sha256` checksum sidecars:

- `libremotionctl-<version>-x86_64-linux.tar.gz`
- `libremotionctl-<version>-aarch64-linux.tar.gz`
- `libremotionctl-<version>-aarch64-darwin.tar.gz`
- `libremotion-yuka-mini2-800-lidar-<version>.tar.gz`
- `libremotion-yuka-mini2-800-lidar-<version>.tar.zst`

Each firmware bundle archive contains `boot.fit`, `system.img`, `SHA256SUMS`, `scripts/flash-mower.sh`, `INSTALL.txt`, and `LICENSE`.

## User Guide: Flash Without NixOS

### Prerequisites

- Existing root SSH access to the mower on your LAN.
- `bash`, `ssh`, `curl`, and `python3` on your workstation.
- `sha256sum` (Linux) or `shasum` (macOS).
- `zstd` if you download the smaller `.tar.zst` archive instead of `.tar.gz`.

### Download, Verify, and Flash

1. Download the firmware archive and its `.sha256` file from the GitHub Releases page.
2. Verify the archive checksum:
   ```sh
   sha256sum -c libremotion-yuka-mini2-800-lidar-<version>.tar.gz.sha256
   ```
   On macOS, run:
   ```sh
   shasum -a 256 -c libremotion-yuka-mini2-800-lidar-<version>.tar.gz.sha256
   ```
3. Extract the archive:
   ```sh
   tar -xzf libremotion-yuka-mini2-800-lidar-<version>.tar.gz
   ```
   For `.tar.zst`, run:
   ```sh
   tar --zstd -xf libremotion-yuka-mini2-800-lidar-<version>.tar.zst
   ```
4. Enter the extracted directory and verify the inner image checksums:
   ```sh
   cd libremotion-yuka-mini2-800-lidar-<version>
   sha256sum -c SHA256SUMS
   ```
5. Flash the mower and supply your SSH public key:
   ```sh
   ./scripts/flash-mower.sh . <mower-ip> --ssh-key ~/.ssh/id_ed25519.pub
   ```

### Wi-Fi, SSH Keys, and Rollback

- **Wi-Fi inheritance:** At boot, libreMotion reads `/userdata/wpa_supplicant.conf`. If that file does not exist, it falls back to stock `/usr/config/wifi_list.json`.
- **SSH lockout guard:** Login keys are read from `/userdata/.ssh/authorized_keys`. `flash-mower.sh` aborts if no SSH public key is present on the mower or supplied via `--ssh-key`.
- **Minimal bricking risk & stock rollback on initial flash:** `flash-mower.sh` writes only the unmounted inactive slot (`_a` or `_b`) and never touches `miniboot`, `uboot`, `vbmeta`, `factory`, or your active stock slot. It verifies readback SHA-256 checksums and schedules a 3-try trial boot (`--tries 3`) with the hardware watchdog. If boot or health checks fail, the bootloader automatically falls back and boots your untouched stock Mammotion firmware. Even after `libreMotion` confirms healthy, stock Mammotion stays locked read-only on the peer slot until you flash a second time, so you can roll back anytime via `ssh root@<mower-ip> 'libremotiond slot rollback && reboot'`. Check `/userdata/libremotion-last-failure.log` after an automatic recovery.
- **Dual-slot upgrades after promotion:** flashing a second time puts `libreMotion` on both `slot_a` and `slot_b` so future upgrades and downgrades alternate cleanly between confirmed `libreMotion` generations in a single reboot (back up the raw stock `boot` and `system` partitions beforehand if you want to keep a stock restore option).

## User Guide: Standalone `libremotionctl`

1. Download the archive for your platform and its `.sha256` file.
2. Verify the checksum with `sha256sum -c` (or `shasum -a 256 -c` on macOS).
3. Extract the archive:
   ```sh
   tar -xzf libremotionctl-<version>-<target>.tar.gz
   cd libremotionctl-<version>-<target>
   ```
4. Verify execution:
   ```sh
   ./libremotionctl capabilities --json
   ```

The `x86_64-linux` and `aarch64-darwin` archives are built directly with Cargo. The `aarch64-linux` archive is built with Nix and expects the matching Nix store runtime loader and libraries (for example, on a NixOS mower or Nix-enabled ARM64 host).

## Maintainer Guide

### Workflows

- **Fast CI (`.github/workflows/ci.yml`):** Runs on pushes to `main`, pull requests, and manual dispatch.
  - `rust`: checks tracked files to reject `.ota`, `.bin`, `.img`, `.zip`, `.apk`, `.exe`, `.pyc`, and `.DS_Store`; runs `cargo test --workspace --locked` with `RUSTFLAGS="-D warnings"`; builds `libremotionctl` in release mode; runs `libremotionctl capabilities --json`.
  - `nix`: checks formatting with `nix fmt -- --check flake.nix nix` and builds `.#packages.x86_64-linux.libremotiond` and `.#packages.x86_64-linux.libremotionctl`.
- **Release pipeline (`.github/workflows/release.yml`):** Runs on `v*` tag pushes and manual `workflow_dispatch`.
  - `cli-binaries`: builds `libremotionctl` for `x86_64-linux`, `aarch64-darwin`, and `aarch64-linux` (via Nix and QEMU binfmt).
  - `firmware-bundle`: builds `.#packages.x86_64-linux.firmwareBundle`, checks partition size limits (`boot.fit` < 128 MiB, `system.img` < 512 MiB), validates `system.img` with `e2fsck -nf`, verifies `SHA256SUMS`, regenerates portable relative `SHA256SUMS` inside the staged bundle, adds `scripts/flash-mower.sh` and `INSTALL.txt`, and archives `.tar.gz` and `.tar.zst`.
  - `publish`: runs on `v*` tags or when `workflow_dispatch` sets `publish_release=true`. Verifies downloaded `.sha256` files and creates or updates the GitHub Release idempotently with `gh release`. Non-tag builds and tags containing `-` are marked as prereleases.

### Cutting a Release

1. Ensure `ci.yml` is green on `main`.
2. Create and push a version tag:
   ```sh
   git tag v0.1.0
   git push origin v0.1.0
   ```
3. Wait for the `Release` workflow to finish, then verify the attached assets and checksums on the GitHub Releases page.

To dry-run the release build without publishing, trigger `Release` manually from the Actions tab with `publish_release` set to `false`.

### Required Flake Outputs

The workflows expect these flake package attributes:

- `packages.x86_64-linux.libremotiond`
- `packages.x86_64-linux.libremotionctl`
- `packages.aarch64-linux.libremotionctl`
- `packages.x86_64-linux.firmwareBundle`

### Actions Minutes and Caching

- On **public** repositories, GitHub-hosted standard runners are free with unlimited minutes.
- On **private** repositories, full firmware builds and `macos-14` runners consume included monthly Actions minutes quickly. Keep `release.yml` limited to `v*` tags and manual dispatch.
- Both workflows enable `DeterminateSystems/magic-nix-cache-action@main` to cache Nix store paths across workflow runs. If maintainers later want a persistent cache shared across workstations and CI, they can add an optional Cachix action backed by repository secrets.
