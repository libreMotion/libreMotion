# Partition layout

Source: live `/dev/block/platform/by-name/` + `/proc/partitions` (`firmware/stock/2.3.30.39/ps-parts.txt`)
and `firmware/extracted/bsp/gpt.conf` (start:end in 512-byte sectors). The device booted from the
**`_b`** slot (`hobotboot.slot_suffix=_b`), so `_b` is our live firmware.

## A/B slots and mounts

| name        | dev (slot a / b)        | size   | mount         | mode | notes |
|-------------|-------------------------|--------|---------------|------|-------|
| mbr/gpt     | mmcblk0p1               | 4 KiB  | -             | -    | partition table |
| miniboot    | mmcblk0p2 (+bak1 p3)    | 2.25 M | -             | -    | first-stage loader (BAK, not A/B) |
| misc        | mmcblk0p4               | 4 KiB  | -             | -    | boot control |
| uboot       | p5 / p6                 | 2 M    | -             | -    | A/B |
| ubootenv    | mmcblk0p7               | 256 K  | -             | -    | u-boot env |
| vbmeta      | p8 / p9                 | 16 K   | -             | -    | A/B, AVB metadata |
| boot        | p10 / p11               | 128 M  | -             | -    | A/B, FIT (kernel + dtb) |
| system      | p12 / p13               | 512 M  | `/`           | ro   | A/B, ext4 Buildroot rootfs. **live = p13 (_b)** |
| hbre        | p14 / p15               | 256 M  | `/usr/hobot`  | ro   | A/B, Horizon BPU runtime |
| app         | p16 / p17               | 2 G    | `/app`        | ro   | A/B, Mammotion application. **live = p17 (_b)** |
| factory     | mmcblk0p18              | 128 M  | `/usr/factory`| ro   | not A/B, calibration + serials |
| config      | mmcblk0p19              | 512 M  | `/usr/config` | rw   | not A/B, persistent config |
| liferec     | p20 / p21               | 64 M   | `/usr/liferec`| rw   | A/B, shadow + password state |
| colmap_data | mmcblk0p22              | 6 G    | `/usr/colmap_data` | rw | maps |
| fota        | mmcblk0p23              | 6 G    | `/usr/fota`   | rw   | OTA staging |
| userdata    | mmcblk0p24              | ~11 G  | `/userdata`   | rw   | persistent user data, logs, and SSH host/authorized keys |

Non-persistent tmpfs: `/tmp`, `/run`, `/data`, `/dev/shm`, `/media`.

## What to rebuild for an own image

`bsp/data.json` -> `update_partition`: the vendor's own updater only rewrites
**miniboot, uboot, vbmeta, boot, system, hbre**. `app`, `factory`, `config`, `liferec`, `userdata`
are left in place. So a minimal own-firmware approach replaces **boot (kernel) + system (rootfs)**
and keeps the vendor `app`/bootloaders, or goes further and replaces the bootloaders too.

`bsp/data.json` also carries the md5 and size of each image the updater expects - useful to understand
the update verification (see `docs/reverse-engineering.md`).

## Dumps on hand

All of the above for the live `_b` slot are in `firmware/stock/2.3.30.39/parts/` as gzipped images,
each checksum-verified against the device. Slot `_a`, `userdata`, `fota`, `colmap_data` were not
dumped (reproducible / not needed as a base; can be pulled later with `scripts/fetch-dumps.sh`).
