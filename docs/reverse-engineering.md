# Reverse engineering notes - OTA format and update path

Everything needed to read/produce the vendor's `.ota` files and to understand how an update is
applied. Tool: `scripts/ato_decode.py`.

## OTA download

- Manifest and files come from `https://mdu.mammotion.com/fw/<module>/<id>.ota`, **unauthenticated**.
- The upgrade is announced to the robot over MQTT (service `ota_upgrade_service`); the robot then
  pulls the `.ota` files itself. The middleware is served either as a **delta** against the installed
  image (the robot reports the sha256 of its current middleware) or as a **full** image.
- `firmware/ota/2.3.35.18/` has all module `.ota` files plus `manifest.json` (delta) and
  `manifest-full-midware.json`, and the full middleware (`*.full.ota`).

## The scramble (every `.ota` is wrapped)

A sparse XOR scramble over the whole file. `scripts/ato_decode.py`:

```python
def descramble(f, start=0x1c, blk=32):
    out = bytearray(f)
    for b in range(start, len(f) - blk + 1, blk):   # full 32-byte blocks only; trailing partial left as-is
        t = b + 6 + 4 * (f[b + 5] % 6)
        for j in range(4):
            out[t + j] ^= f[b - 1 + j]
    return bytes(out)
```

Verified three independent ways: the LiDAR `.ota` passes its ZIP CRCs after descramble, the BSP zstd
checksum passes, and the sha256 of each unpacked Linux image equals the hash in its container header.

## Containers (after descramble)

- `ATO?` - 0x1c header then a 4-byte prefix then payload. Controller images are raw Cortex-M code,
  the LiDAR one is a ZIP, the full middleware is a zstd stream at 0x20.
- `CVQH` - the BSP: 128-byte header, zstd, decompresses to a stored ZIP containing `gpt.conf`,
  `data.json`, and `miniboot/uboot/vbmeta/boot/system/hbre` images plus the updater `ota_process`
  (an unstripped aarch64 ELF - read it for the exact apply/verify logic).
- `BUPG` - the middleware delta: a zstd patch applied against the currently installed image
  (old size/sha256 and new size/sha256 in the header).

## Update verification (what an own image must satisfy, or bypass)

- `bsp/data.json` carries `md5sum` + `md5_scope` (byte length hashed) per image and `part_type`
  (`AB` vs `BAK`) and `upgrade_method` (`image`). The updater checks these md5s.
- The deeper question (AVB/vbmeta enforcement at boot) is in `docs/boot-flow.md`. `ota_process`
  in the BSP ZIP is the authoritative source for how images are written and checked - start there.

## Useful binaries to read

- `firmware/stock/2.3.30.39/` unpacked locally (not stored in git):
  `fs-app_b/pkgs/system_io/system_io` is the central aarch64 binary (IoT, BLE, SSH/password, config).

## Repeatable Release Diff Pipeline

1. **Passive OTA Manifest Capture**: While `security_filter.rs` keeps `ota_upgrade_service` blocked (`403`), `libremotion-mammotion` archives incoming JSON manifests (sanitized filename, `<= 64 KiB`, `0600`) to `/userdata/ota-manifests/<version>.json`.
2. **Rootless Unpack**:
   ```sh
   python3 scripts/unpack-release.py --input firmware/ota/<version> --output /tmp/fw-<version>-unpacked
   ```
   Pass `--download` to fetch missing HTTPS `.ota` payloads declared in `manifest.json` (MD5 verified), or `--skip-ext4` to inspect only container headers, MCU binaries, and FIT/FDT DTB hashes.
3. **Multi-Layer Diff against Stock or Previous Release**:
   ```sh
   python3 scripts/diff-firmware.py <old-tree> <new-tree> --proto-dir proto/vendor --format markdown
   ```
   Outputs the 9-module version/rollback matrix, config/script unified diffs, pure-Python nanopb/DDS/embedded-`FileDescriptorProto` diffs with `proto/vendor` coverage status, core ELF `.text`/`.rodata` string diffs, and a libreMotion crate impact summary.

## Key `2.3.30.39 -> 2.3.35.18` Findings Ported to libreMotion

- `201-MNWheelfG4` rolled back `1.2.0.486 -> 1.2.0.479`; `203-MNCutterfG4` `1.2.0.483 -> 1.2.0.485`; `1-MNGMcuH5` `5.1.2.2889 -> 5.1.2.3056`; `11-YMNX5RBsp` `1.0.0.438 -> 1.0.0.442` (all 9 FIT DTBs byte-identical); `12-YMNX5RMidware` `6.0.0.1429 -> 6.0.0.2687`.
- `libagl_capi.so`: added `MctlDriver` `18..21` (`DrvSessionCtrlReq`, `DrvSessionCtrlAck`, `DrvSessionExitAppNfty`, `DrvSessionExitNfty`) and `batchcfg` `12..13` (`ChildProtection`, `ReverseMode`).
- `libmower_lidar_mapping_interface.so`: recovered `map.proto` (added `ProtoFrame.type_change = 12`) and `pointcloud.proto` into `proto/vendor/`.
- `io_map.json`: `perception_person_result` updated `92 -> 94`.
- `MN26002_LIDAR.cfg`, `relocalization.yaml`, `lidar_motion_proto.yaml`: `leaveDockDis = 1.3`, `leaveDockSpeed = -0.2`, `angularVelocityNorm = 1.0`, `lookForwardDis = 0.60`, `bumperReleaseBackVel = 0.16`, `overlapCirclePathNumber = 4`, `reverse_safety_mode = 1`, `child_safety = 0`, `dock_relocalization_strategy: on_dock`, `visibility_filter` (`occlusion_depth = 4.0`), and AK1 bracket blind sectors.
- `agilex_navigation` & `sensor/lidar`: cutter lift-motor stuck detection (`CMotionLiftMotorStuck`), rear-collision debounce, polygon merge area-collapse guard, and `no_point_cloud` liveness check.
