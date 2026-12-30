# Hardware / platform

Derived from the firmware dumps and live device inspection (not a datasheet).

## SoC and OS

- SoC: D-Robotics / Horizon **X5** family (aarch64, 8 cores). Vendor naming "hobot"/"D-Robotics".
- Kernel: Linux **6.1.83-DR-PL5.1_V1.0.20** (vendor BSP). `sys_version` in `bsp/data.json`:
  `LNX6.1.83_PL5.1_V1.0.20_20261023-1835`.
- Userland: **Buildroot 2022.08** (`2022.08-30-gb9e2cc9842`), glibc, BusyBox 1.35.0, OpenSSL 1.1.1q,
  OpenSSH 9.0p1, libzmq 5.2.5.
- Kernel cmdline (live): `console=ttyS0,115200n8 root=/dev/mmcblk0p13 ro rootwait isolcpus=0-1
  hobotboot.slot_suffix=_b hobotboot.reason=COLD_BOOT hobotboot.medium=MMC hobotboot.mode=normal ...`
- Serial console on `ttyS0` @ 115200.

## Storage

- eMMC `mmcblk0`, ~30 GB (user area), plus `mmcblk0boot0/1`.
- GPT with A/B slots for the updatable partitions. Full map in `docs/partitions.md` and `bsp/gpt.conf`.

## MCUs / subsystems (from module names and firmware images)

- Main board MCU: **STM32H5** (`MNGMcuH5`, `MNGMcuH5BT` BT coprocessor).
- Wheel controllers: **STM32G4** (`MNWheelfG4`, `MNWheelfG4BT`).
- Cutter controllers: **STM32G4** (`MNCutterfG4`, `MNCutterfG4BT`).
- LiDAR: `LdAK1` / "AK1" (contains sub-images: `AiryLite_bot_ps`, `AiryLite_mot_app`, `AiryLite_top_PL`).
- Camera, IMU, GNSS/RTK, 4G modem (Fibocom/Quectel - `fibocom-dial`, `quectel-CM`), Wi-Fi (FN-LINK),
  BLE. DDS (CycloneDDS) is the internal bus between the many processes (UDP 7400/7401).

## Software stack (the vendor "agl" application)

- `/app` partition holds the Mammotion application, built from `luba-v/luba-v-midware`
  (paths in binaries: `/builds/.../mammotion-embedded/luba-v/luba-v-midware/...`).
- Brought up by `/app/init.sh` -> `start_agl_*` scripts (see `firmware/extracted/app-startup/`).
- `system_io` is the central process: IoT/MQTT, BLE server, config, OTA, RTK, SSH/password management.
- Build id of the installed middleware: `CODE_SOFTWARE_VERSION=5.0.0.5331 (122878a93)`,
  `CODE_BUILD_TIME=2026-07-31`, `CODE_FIRMWARE_IDENTIFY=YMNX5RMidware` (`firmware/extracted/build_info`).

## Boot / secure boot

- Chain: miniboot -> uboot -> vbmeta -> boot (FIT: kernel + dtb) -> rootfs. OP-TEE present
  (`tee-supplicant`), vbmeta per slot. See `docs/boot-flow.md`.
- Whether vbmeta is enforced (locked) vs permissive is not yet confirmed - test before relying on
  being able to boot a self-built, unsigned image. The dumps include both vbmeta slots for analysis.
