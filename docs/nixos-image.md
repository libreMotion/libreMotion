# libreMotion NixOS Firmware Image (Pure-Source)

Documentation for the fully open-source NixOS firmware build targeting the Mammotion **YUKA mini 2 800 LiDAR** (Horizon X5, `boardid-0x0202`).

> **Safety notice:** Do **not** flash yet. This image serves as a reproducible build verification for the kernel, rootfs, boot FIT, open-source Wi-Fi/camera drivers, `libremotion-nav`, and the no-UART A/B failsafe mechanism. Initial flashing happens only after the remaining passive hardware checks below as a guarded trial boot on Slot `_a`.

## 1. Pure-Source Architecture

In default operation (`mountVendorHbre = false`, `--backend native`), libreMotion requires no vendor binaries and mounts neither `/usr/hobot` (`hbre_a/b`) nor `/app` (`app_a/b`):

- No `/usr/hobot/bin/ota_tool` and no `libupdate.so.1`: A/B slot control and network health probing run through `libremotiond slot status|is-confirmed|mark-good|set-active|rollback` on `/dev/mmcblk0p4` and `libremotiond health-probe`.
- No `mcuproxy`, `lidar`, `imu`, `system_io`, `agilex_navigation`, or `mower_lidar_mapping` binaries:
  - `crates/libremotion-hw/src/`: `ab_slot.rs`, `health_probe.rs`, `mcu_uart.rs`, `chassis.rs` (`0xA9`/`0xAA`/`0xAE`/`0xB9` + `with_safety_interlock`), `lidar_ak1.rs` (MSOP + DIFOP + 3D scan assembler), `lidar_calib.rs` (`body_T_lidar`), `imu_icm42688.rs`, `camera_v4l2.rs` (`KannalaBrandt`, `SC132GS` 119-pair I2C init, Linux V4L2 `mmap` wrapper for `/dev/vin0_cap` and `/dev/vin1_cap`), `native.rs`, and `sim.rs`.
  - `crates/libremotion-nav/src/`: Multi-resolution 3D NDT (`4.0/2.0/1.0/0.5 m` plus bit-exact stock `global_ndt_map_{1.0,2.0,4.0}` decoder), ScanContext global relocalization, 7-state EKF (`200 Hz` IMU + `50 Hz` odometry + `10 Hz` NDT), 3D `ObstacleShield`, and Pure-Pursuit/Stanley controller with `BackwardCloseBlade` interlock.
- No proprietary kernel modules:
  - `kernel/drivers/agilex-compat/`: Clean-room GPLv2 modules `agilex_efd.ko` and `agilex_icm42688.ko`.
  - `wirenboard/rtl8733bu` (`37fef34a97547ecc6367e566a7ce13f742271310`): GPLv2 driver `8733bu.ko.zst` with USB match `usb:v0BDApB733*` (replaces the in-tree `8723du`, which only matches `0bda:d723`).
  - `D-Robotics/x5-drv-camsys` (`22c7c2e870622fe779d832ef1753b27191772cdd`): 30 pure-C modules for MIPI CSI-2, VSI ISP/VSE/SIF, GDC, and VIN V4L2. (`bpu_hw_io_x5.o_shipped` is intentionally omitted.)
- No cloud dependency and no mandatory MQTT broker: Home Assistant uses the built-in ESPHome Native API server on TCP `6053` plus mDNS (`_esphomelib._tcp.local.`).
- No external CDN in the web interface: `web/{index.html,styles.css,app.js}` is embedded directly via `include_str!`.

## 2. Measured Build Artifacts and Sizes

Built on an `x86_64-linux` cross-builder (plus native `mkfs.ext4`/`e2fsck`) from `flake.nix` and `flake.lock` (inputs: `nixpkgs` `23bf3288d87fd6d46b0f2ef6e7050b770839f5d6`, `x5-kernel` `b2edb450c6eaef1c7277885d49f74efb6088b634`, `x5-drv-camsys` `22c7c2e870622fe779d832ef1753b27191772cdd`, `rtl8733bu-src` `37fef34a97547ecc6367e566a7ce13f742271310`):

| Artifact | Bytes | Size (MiB) | Partition Limit | Status |
| :--- | ---: | ---: | ---: | :--- |
| `boot.fit` (`boot_a`, `mmcblk0p10`) | `12,447,927` | `11.87 MiB` | `128 MiB` (`134,217,728` B) | `lz4`, `0x84000000`, `boardid-0x0202`, `netconsole.ko.zst` |
| `system.img` (`system_a`, `mmcblk0p12`) | `448,790,528` | `428.00 MiB` | `512 MiB` (`536,870,912` B) | `e2fsck -nf` OK, **`84.00 MiB` headroom** |
| Rootfs payload (`du -sb rootfs`) | `393,731,747` | `375.49 MiB` | n/a | `15,378` files, `19,474` inodes |
| Used ext4 blocks (`88,634 x 4 KiB`) | `363,044,864` | `346.23 MiB` | n/a | `0.1%` non-contiguous, no journal |
| Nix closure sum (`store-paths.txt`) | `393,731,552` | `375.49 MiB` | n/a | 0 Perl, 0 Python, 0 cross-`glibc`, 0 `hwdb.bin` |
| `libremotiond` (`aarch64-linux`) | `2,032,776` | `1.94 MiB` | n/a | dynamically relinked via `patchelf` to native `glibc` |
| Kernel `Image` (`6.1.83-x5-libremotion`) | `26,771,968` | `25.53 MiB` | n/a | `lz4 -9 -B7` inside `boot.fit` |
| In-tree kernel modules incl. `camsys` (`.ko.zst`) | `2,898,562` | `2.76 MiB` | n/a | zstd-compressed (plus `netconsole.ko.zst`) |
| `8733bu.ko.zst` (stripped, `0bda:b733`) | `975,270` | `0.93 MiB` | n/a | `alias usb:v0BDApB733* 8733bu` in `modules.alias` |
| `agilex_efd.ko` / `agilex_icm42688.ko` | `25,632` / `15,944` | `0.02 MiB` / `0.02 MiB` | n/a | indexed in `modules.dep` |

SHA-256 checksums of the verified bundle:

```text
44220e8465256925dc181a83ae3fa2c930347b64af8440697f159154f11504b4  boot.fit
a3c9bf8aaf0d6278c598d4d039665b0f6c7a0260f08076e699a6367e3f18a3dc  system.img
```

## 3. Verified `libremotion-nav` Benchmarks

From `cargo test --workspace` (**45/45 tests passing, 0 warnings**):

- **3D NDT registration** from `(+0.45 m, -0.35 m, +18 deg)` initial error: `0.72..2.52 cm` XY error, `0.013..0.053 deg` yaw error in `4.08..5.78 ms` (release).
- **ScanContext global relocalization (zero prior):** `1.57 cm` XY error, `0.065 deg` yaw error (cold live REST `POST /api/relocalize` including building all 4 NDT grids + 86 entries: `64.7 ms`, `2.52 cm`, `0.014 deg`, `confidence: 0.971`).
- **7-state EKF (`200 Hz` IMU + `50 Hz` odometry + `10 Hz` NDT):** `2.36 cm` XY error, `0.013 deg` yaw error, gyro bias `0.0348` (true `0.0350`).
- **Pure-Pursuit + Stanley on real `zones.json`:** `1.55 cm` RMS cross-track error; synthetic 3D obstacle at `0.25 m` immediately triggers `ObstacleHold` (`v = 0`, `omega = 0`, `blade_rpm = 0`).

## 4. SSH Keys and Parent NixOS Flake Integration

This flake intentionally contains **no hardcoded personal SSH keys**. It exports `nixosModules.default` (`nixosModules.yuka-mini2`), `lib.mkYukaFirmware`, and `lib.mkYukaSystem`.

Pass keys from a parent NixOS repository (for example `vars.authorizedKeys`) through either interface (both merge automatically into `users.users.root.openssh.authorizedKeys.keys`):

```nix
# Option A: directly via lib.mkYukaFirmware
yuka = inputs.libremotion.lib.mkYukaFirmware {
  authorizedKeys = vars.authorizedKeys;
  # optional additional NixOS modules (for example Wi-Fi, monitoring, keys)
  extraModules = [
    { users.users.root.openssh.authorizedKeys.keys = [ ]; }
  ];
};
# Outputs: yuka.bootFit, yuka.systemImage, yuka.firmwareBundle, yuka.nixos

# Option B: as a NixOS module inside configuration.nix
{
  imports = [ inputs.libremotion.nixosModules.default ];
  libremotion.enable = true;
  libremotion.authorizedKeys = vars.authorizedKeys;
}
```

When calling `lib.mkYukaFirmware` or `nixosModules.default` directly, NixOS's lockout assertion (`users.mutableUsers = false`) remains active so nobody accidentally builds an image without a root key. Only the unconfigured default smoke-test bundle `nix build .#packages.x86_64-linux.firmwareBundle` sets `users.allowNoPasswordLogin = true` (at runtime `/userdata/.ssh/authorized_keys` is also read).

## 5. Kernel `6.1.83-x5-libremotion` (Delta vs. Stock)

- `x5-drv-camsys` embedded directly as `drivers/media/platform/horizon/camsys` (`HOBOT_VIO=m`, `HOBOT_VIO_JPLUS=y`, `HOBOT_VIO_COMMON=m`, `HOBOT_VIN_NODE=m`, `HOBOT_VCON=m`, `HOBOT_CAMSYS=m`, `HOBOT_GDC_JPLUS=m`, `HOBOT_SENSOR=m`, `HOBOT_LPWM=m`, `HOBOT_MIPI_CSI=y`, `HOBOT_MIPI_CSI_DRV=m`, `HOBOT_MIPI_PHY=m`, `VIDEO_VS_{ISP,VSE,SIF,CSI2_SNPS}_NAT=m`, `HOBOT_IDU=n`).
- Disabled missing or display-only modules (`HOBOT_VIO_N2D`, `VERISILICON_GC_PROC_SUPPORT`, `DRM_VERISILICON`, `DRM_LONTIUM_LT8618`, `DRM_PANEL_JC_050HD134`, `VS_GC8000L`, `RTL8723BS`, `RTL8723DU`, `RTL8852BS`).
- Fix in `drivers/phy/verisilicon/Kconfig`: added missing `select GENERIC_PHY_MIPI_DPHY`.
- Fix in `nix/rtl8733bu.nix`: `ARCH ?= arm64` and removed `REGULATORY_IGNORE_STALE_KICKOFF` (deleted in Linux `6.1.78+`) from `os_dep/linux/wifi_regd.c`.
- Enabled options for NixOS/systemd: `OVERLAY_FS`, `EROFS_FS` (+ `ZIP`, `LZMA`), `SQUASHFS`, `AUTOFS_FS`, `BPF_SYSCALL`, `CGROUP_BPF`, `EXT4_FS_SECURITY`, `TMPFS_XATTR`, `TMPFS_POSIX_ACL`, `FHANDLE`, `INOTIFY_USER`, `SECCOMP`, `DEVTMPFS`, `CGROUPS`, `CGROUP_FREEZER`, `NAMESPACES`, `PSI`, `NLS_UTF8`, `IPV6`, `SPI_SPIDEV`, `BT_HCIBTUSB_RTLBTUSB=m`, `MODULE_COMPRESS_ZSTD=y`, `MODULE_SIG=n`, `WERROR=n`.
- Explicitly enforced headless/crash options: `PANIC_ON_OOPS=y`, `PANIC_TIMEOUT=5`, `WATCHDOG=y`, `WATCHDOG_CORE=y`, `WATCHDOG_HANDLE_BOOT_ENABLED=y`, `DW_WATCHDOG=y`, `PSTORE=y`, `PSTORE_CONSOLE=y`, `PSTORE_PMSG=y`, `PSTORE_RAM=y`, `NETCONSOLE=m`, `NETCONSOLE_DYNAMIC=y` (`netconsole.ko.zst` asserted in `modules.dep`).

## 6. Reproducible Build

```sh
nix build .#packages.x86_64-linux.firmwareBundle
```

Exported attributes (`nix flake show --all-systems`):
- `nixosModules.{default,yuka-mini2}`
- `lib.{mkYukaSystem,mkYukaFirmware}`
- `packages.x86_64-linux.{x5Kernel,agilexCompat,rtl8733bu,kernelModules,bootFit,libremotiond,libremotiondCross,systemImage,firmwareBundle}`
- `packages.aarch64-linux.{x5Kernel,agilexCompat,rtl8733bu,kernelModules,bootFit,libremotiond,systemImage}`
- `packages.aarch64-darwin.libremotiond`
- `checks.x86_64-linux.{bootFit,systemImage}`
- `checks.aarch64-darwin.libremotiond`
- `nixosConfigurations.yuka-mini2`

## 7. A/B Safety Concept and Headless Failsafe (No UART)

- `/sys/class/socinfo/sec_boot` is `disable` (`board_id = 0x0202`). U-Boot's `hb_avb_helper` (BL33 `0x28d40..0x29590`) boots `bootm ${kernel_addr}#boardid-0x0202` directly.
- `miniboot` selects the slot before U-Boot from the Android BCB at `0x800` in `misc` (`/dev/mmcblk0p4`), decrements `tries_remaining` immediately, and writes the chosen slot into Always-On register `0x31021004`. `ab_select_slot` skips any slot with `tries_remaining == 0` even when `successful_boot = true`; `libremotiond slot rollback` therefore keeps `tries_remaining >= 1` for a previously confirmed fallback slot (exact stock byte `[0x9f, 0x00]` on Slot `_b`).
- Never touch: `miniboot`, `uboot_a/b`, `ubootenv`, `mbr/gpt`, `factory`.
- Initial test flashing targets only `boot_a` (`mmcblk0p10`) and `system_a` (`mmcblk0p12`); Slot `_b` remains untouched as the stock fallback.
- **`yuka-flight-recorder.service`** (starts after `userdata.mount`, before `yuka-bsp-init`, `sshd`, and `libremotiond`):
  - Writes `/proc/uptime`, `/proc/cmdline`, `uname -a`, `slot status`, and the streaming `journalctl -f` log to `/userdata/libremotion-logs/boot-<boot_id>.log` (symlink `/userdata/libremotion-boot-latest.log`, retains the 10 newest `boot-*.log` and 10 newest `fail-*.log` files).
  - Copies any `pstore`/`ramoops` crash logs from `/sys/fs/pstore` into `/userdata/libremotion-logs/pstore-<boot_id>/`.
  - Optionally loads `netconsole.ko.zst` when `/userdata/netconsole.conf` is non-empty (single line containing the kernel `netconsole=` parameter).
- **`yuka-boot-healthcheck.service`** (runs in parallel with no `After=` on `network-online.target`/`yuka-bsp-init`/`sshd`/`libremotiond`, `FailureAction=reboot-force`, all deadlines from monotonic `/proc/uptime`):
  - Configurable via `libremotion.failsafe.{enable,interface,networkTimeoutSec,requireManualConfirm,confirmTimeoutSec,autoConfirmSteadySec,maxBootFailStreak,runtimeLocalFailRollbackSec}`.
  - Already confirmed slots (`libremotiond slot is-confirmed` exits `0`) exit immediately so normal garden operation out of Wi-Fi range never triggers a reboot; `yuka-runtime-guardian.service` continues running after confirmation.
  - On unconfirmed trial boots (exit `10`), **Phase 1** (`networkTimeoutSec`, default `120s`) runs `libremotiond health-probe` (with one Wi-Fi restart kick at `45s` and explicit rollback if `tries_remaining <= 1`): verifies `wlan0` carrier/operstate, default IPv4 gateway on `wlan0` (rejecting `eth0` `169.1.1.0/24` and `169.254.0.0/16`), bidirectional gateway reachability (`TCP 80/53` `SYN-ACK`/`RST` or 1-byte UDP probe plus completed `ATF_COM` `/proc/net/arp` entry), local `SSH-2.0-` banner on port `22`, HTTP `200` on `/api/status`, and ESPHome TCP port `6053`.
  - **Phase 2** (`requireManualConfirm = false` by default): requires `autoConfirmSteadySec` (`90s`) of consecutive passing probes (within `steady + 60s`) before calling `libremotiond slot mark-good --device /dev/mmcblk0p4`. When `requireManualConfirm = true`, it creates `/userdata/libremotion-TRIAL-BOOT-PENDING.txt` and waits `confirmTimeoutSec` (default `900s`) for manual confirmation over SSH.
- **`yuka-runtime-guardian.service`** (always-on, even after `successful_boot=true`):
  - Tracks `/userdata/libremotion-logs/boot-streak.count` (guarded per boot by `/run/libremotion-boot-streak-counted`), automatically rolling back after `maxBootFailStreak` (`3`) failed boots before `120s` local health stability.
  - Probes `--local-only` every `10s`, creating `/run/libremotion-local-ok` (disarming the Stage-2 dead-man even without Wi-Fi), restarting `sshd`/`libremotiond` at `50s`, and rolling back after `runtimeLocalFailRollbackSec` (`180s`).
  - Performs Tier-1 Wi-Fi recovery (`30s`: restart `wpa-supplicant-wlan0` + `networkctl reconfigure`) and Tier-2 USB Wi-Fi recovery (`90s`, `180s` cooldown: `modprobe -r 8733bu`, `gpio499` power cycle, reload `8733bu`).
- **`preInitScript` block protection**: Runs `blockdev --setro` on bootloader partitions (`p1..p3`, `p5..p9`), `factory` (`p18`), both `boot`/`system`/`hbre`/`app` A/B pairs (`p10..p17`), and the peer `liferec` slot (`p21` on `_a`, `p20` on `_b`).
- **Safe dual-slot flashing**: Use `scripts/flash-mower.sh <bundle-dir> [mower-ip]` (validates SHA-256, checks active slot health, flashes the unmounted inactive peer slot directly in a single reboot with readback verification, patches `misc` with `--tries 3`, and verifies the 90s auto-confirm soak).
  - Wi-Fi bootstrap (`libremotiond wifi-config`) prefers `/userdata/wpa_supplicant.conf` if it contains `ssid=`, otherwise converts stock `/usr/config/wifi_list.json` into `/run/wpa_supplicant-wlan0.conf` (`0600`) with `country=<wifiCountry>` (default `DE`) and `pkgs.wireless-regdb` for 5 GHz DFS channels.
  - Read-only `/` mounts `libremotion.rootDevice` (default `/dev/root`, dynamically resolving to `system_a` `/dev/mmcblk0p12` or `system_b` `/dev/mmcblk0p13` from `hobotboot.slot_suffix`, `noCheck = true`) with immutable `/etc` overlay (`system.etc.overlay.mutable = false`), `tmpfs` `/tmp` (`64M`), and `tmpfs` `/var` (`64M`).
  - On timeout, the failsafe writes a redacted failure report (only existence, byte size, permissions, and `network=` block count for `/userdata/wpa_supplicant.conf`, never file contents or `psk=`) to `/userdata/libremotion-logs/fail-<boot_id>.log` (symlink `/userdata/libremotion-last-failure.log`), runs `libremotiond slot rollback --device /dev/mmcblk0p4` in Phase 2, executes `sync`, and forces a reboot (`systemctl --force --force reboot` + `FailureAction=reboot-force`).

## 8. Remaining Pre-Flash Validations

1. **Passive live UART check of remaining opaque chassis bytes:** Verify the remaining offset-confirmed fields in `chassis_ctrl_cmd` (`0x0A`, `0x0C`, `0x0E`, `0x21..0x22` blade RPM candidate, `0x26`, `0x2D`) and the `chassis_state` tail `0x46..0x7F` passively against live frames before enabling active motor or blade control.
2. **`SC132GS` sensor output resolution `640x544`:** Upstream `D-Robotics/x5-libcam-sensor` ships register tables for `1088x1280` (60/30 fps) and `896x896` (10 fps). Confirm downstream ISP/VSE scaling or ROI produces the calibrated `640x544` stream.
3. **Guarded headless trial boot on Slot `_a`** (with `--tries 1`, `requireManualConfirm = true`, followed by manual `libremotiond slot mark-good` over SSH; currently not flashed).
