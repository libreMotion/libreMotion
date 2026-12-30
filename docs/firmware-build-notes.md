# Notes for building our own image (material inventory)

You are writing the flake; this is just what is on hand and where, so you can start directly.

## What we have

- Full verified dumps of the live firmware (`firmware/stock/2.3.30.39/parts/`): bootloaders, vbmeta,
  boot FIT, system rootfs, hbre, factory, app. Base to diff against or to reuse partitions wholesale.
- Unpacked vendor rootfs/app trees are kept locally outside git for reference only.
- Boot FIT: `firmware/extracted/boot-fit/boot.fit` (kernel + dtb). Partition map:
  `firmware/extracted/bsp/gpt.conf`.
- The vendor BSP (kernel 6.1.83, Buildroot 2022.08) identifiers are in `docs/hardware.md` - the
  D-Robotics/Horizon X5 SDK is the upstream to match for a from-source build.

## Minimal vs full own firmware

- **Minimal / safest**: keep vendor bootloaders + `app`, replace only `system` (rootfs) and/or layer
  custom services via `/userdata`. Lowest brick risk.
- **Full**: own rootfs + own app, replacing `boot`+`system`(+`app`). Needs the AVB/vbmeta question
  answered first (`docs/boot-flow.md`) and the exact write/verify path from `ota_process`.

## Flashing options (via root shell)

- `dd` to the **inactive** slot from a root shell on the robot (keep the booted slot as fallback),
  flip `misc`/env to boot it. Reversible by flipping back.
- Or drive the vendor updater with a crafted `.ota` (format in `docs/reverse-engineering.md`).
- Test on the inactive slot first; never overwrite miniboot (BAK, single copy) until confident.

## De-cloud approach

LibreMotion replaces the vendor middleware and cloud stack with the pure-source `libremotiond`
daemon, offline Web Studio, and ESPHome Native API server (see `docs/nixos-image.md`).
