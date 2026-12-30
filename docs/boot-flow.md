# Boot flow

Chain (Horizon X5 / "hobot" BSP):

```
BootROM
  -> miniboot (mmcblk0p2, bak1 on p3)
    -> u-boot (uboot_a/_b)            # reads ubootenv (p7), misc (p4) for A/B + boot reason
      -> AVB / vbmeta (vbmeta_a/_b)   # OP-TEE present (tee-supplicant); AVB metadata per slot
        -> boot (boot_a/_b)           # FIT image: kernel + dtb(s)
          -> rootfs = system_a/_b     # ext4, mounted ro at /, root=/dev/mmcblk0p13 for slot _b
            -> /etc/init.d (BusyBox init, inittab)
              -> /app/init.sh         # Mammotion application bring-up
```

A/B selection comes from `hobotboot.slot_suffix` on the kernel cmdline, set by u-boot from the
`misc`/env partitions. Live device booted `_b`.

## Application bring-up (what starts after rootfs)

From `firmware/extracted/app-startup/` (vendor scripts, installed 2.3.30.39):

- `init.sh` sets `LD_LIBRARY_PATH`, `CYCLONEDDS_URI`, then runs, in order:
  `start_agl_early_bsp.sh`, `start_agl_log.sh &`, `start_agl_driver.sh`, `start_agl_led.sh &`,
  **`start_agl_pre.sh`**, `start_agl_bsp.sh`, `start_agl_midware.sh`, **`start_agl_application.sh`**.
- `start_agl_pre.sh`: restores `/usr/liferec/shadow` from defaults if missing, **starts sshd**
  (`/etc/init.d/S50sshd start`), sets a minimal firewall (rejects only UDP 7400-7401 and UDP 9001),
  kills `telnetd`/`adbd`.
- `start_agl_application.sh`: starts navigation/perception/fota/etc. Line ~296 runs
  `/userdata/device_messaging_bridge` if present - this is the hook OUR persistent SSH uses.

## Boot FIT

`firmware/extracted/boot-fit/boot.fit` is the extracted boot partition (FIT container with the kernel
image and device tree). Inspect with `dumpimage`/`fdtget` to pull the kernel and DTB for an own build.

## Open questions before flashing an own image

- Is AVB/vbmeta **enforced** by u-boot (will it refuse an unsigned boot/system), or permissive?
  Both vbmeta slots are dumped; check u-boot env (`ubootenv.img.gz`) for `avb`/`verify` flags.
- Does miniboot/u-boot check its own signature? miniboot is BAK (not A/B) - a bad write there bricks.
  Prefer to only touch `boot`+`system` first, keep the inactive slot as a known-good fallback.
