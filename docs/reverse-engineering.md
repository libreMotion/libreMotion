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
