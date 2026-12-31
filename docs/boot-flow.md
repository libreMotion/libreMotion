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
- `start_agl_application.sh`: starts the vendor navigation, perception, and OTA daemons.

## Boot FIT

`firmware/extracted/boot-fit/boot.fit` is the extracted boot partition (FIT container with the kernel
image and device tree). Inspect with `dumpimage`/`fdtget` to pull the kernel and DTB for an own build.

## libreMotion 6-Layer Dual-Slot Native A/B Failsafe (`slot_a` <-> `slot_b`)

`libreMotion` supports both safe single-slot initial trials alongside untouched stock firmware and symmetric dual-slot operation (`slot_a` <-> `slot_b`):

- **Initial flash from stock (minimal bricking risk & stock rollback):** the first run of `scripts/flash-mower.sh` writes only the unmounted inactive slot (`_a` or `_b`) and never modifies `miniboot`, `uboot`, `vbmeta`, `factory`, or the active stock slot. If the trial boot or 90s soak fails, U-Boot + `dw-wdt` automatically fall back to your untouched stock Mammotion firmware. Even after confirmation, stock remains kernel-locked read-only on the peer slot until a second flash is run, so voluntary rollback stays one command away (`libremotiond slot rollback && reboot`).
- **Promoted dual-slot `libreMotion` (`slot_a` <-> `slot_b`):** flashing a second time installs `libreMotion` on both Slot `_a` (`boot_a` `p10` / `system_a` `p12`) and Slot `_b` (`boot_b` `p11` / `system_b` `p13`) symmetrically with `/dev/root` resolving dynamically from `hobotboot.slot_suffix`. This enables single-reboot upgrades and instant downgrades between confirmed `libreMotion` generations while eliminating any risk of a vendor fallback boot running stock `fota`.

Six independent layers guard every boot and update:

1. **Kernel-level partition write protection (`preInitScript`)**: Immediately in PID 1 before Stage 2, `blockdev --setro` locks MBR/GPT (`p1`), `miniboot`/`bak1` (`p2..p3`), `uboot_a/b` (`p5..p6`), `ubootenv` (`p7`), `vbmeta_a/b` (`p8..p9`), `factory` (`p18`), both `boot`/`system`/`hbre`/`app` A/B partition pairs (`p10..p17`), and the peer `liferec` slot (`p21` on `_a`, `p20` on `_b`). Only `misc` (`p4`), `config` (`p19`), active `liferec`, `colmap_data` (`p22`), `fota` (`p23`), and `userdata` (`p24`) remain writable.
2. **U-Boot `ab_select` + `dw-wdt` hardware watchdog + `panic=5`**: Trial boots use `--tries 3` (`successful_boot=false`) so U-Boot falls back automatically to the confirmed peer slot even if the kernel never starts; `dw-wdt` (`RuntimeWatchdogSec=15s`, `RebootWatchdogSec=30s`) and `PANIC_TIMEOUT=5` reset frozen kernels or wedged `systemd` in hardware.
3. **Stage-2 dead-man backstop (`135s`)**: Disarms on either `/run/libremotion-phase1-ok` or `/run/libremotion-local-ok`. If neither appears within `135s`, it logs diagnostics to `/userdata/libremotion-logs/deadman-stage2.log`, rolls back `misc` BCB when unconfirmed or on a repeated streak (`>= 2`), and reboots.
4. **Trial-boot auto-confirm soak (`yuka-boot-healthcheck`)**: Defaults to `requireManualConfirm = false`, `networkTimeoutSec = 120`, and `autoConfirmSteadySec = 90`. Phase 1 triggers one Wi-Fi restart at `45s` if needed and explicitly rolls back on the final try (`tries_remaining <= 1`).
5. **Always-on `yuka-runtime-guardian`**: Runs even *after* `successful_boot=true`:
   - RescueParty boot streak (`maxBootFailStreak = 3`): increments `/userdata/libremotion-logs/boot-streak.count` once per boot and rolls back automatically on crash-loop boot #4 before clearing the streak after `120s` of healthy local probes.
   - Local control-plane watchdog (`--local-only`): restarts `sshd` and `libremotiond` at `50s` of failure and rolls back to the peer slot at `runtimeLocalFailRollbackSec` (`180s`).
   - Two-tier Wi-Fi self-healing: Tier 1 (`30s` gateway loss while local daemons are healthy) restarts `wpa-supplicant-wlan0` and reconfigures `wlan0`; Tier 2 (`90s`, max once per `180s`) unloads `8733bu`, power-cycles `gpio499`, reloads `8733bu`, and brings `wlan0` back up.
6. **STM32H5 power-off handshake (`MSG_TYPE_MCU_POWEROFF_INFORM = 0x4C`)**: Acknowledges MCU sleep/power-button notifications (matching `embed_service`), latches the last valid `battery_val`, logs to `/userdata/libremotion-logs/power-events.log`, surfaces the reason in `/api/state` / Home Assistant, and calls `sync()` before the STM32H5 cuts the DC rail (~30 min idle off-charger).

Flash updates and downgrades exclusively via `scripts/flash-mower.sh <bundle-dir> [mower-ip]`, which validates SHA-256 locally, detects the active slot (`a` or `b`), verifies the active slot is confirmed healthy, temporarily unlocks only the unmounted inactive peer partitions (`p11`/`p13` when on `a`, `p10`/`p12` when on `b`), writes `boot.fit` and `system.img`, re-locks read-only, verifies readback SHA-256, arms `--tries 3`, reboots once, and waits for the 90s auto-confirm soak (or prints the rollback log if auto-rollback triggers).

## Open questions before flashing an own image

- Is AVB/vbmeta **enforced** by u-boot (will it refuse an unsigned boot/system), or permissive?
  Both vbmeta slots are dumped; check u-boot env (`ubootenv.img.gz`) for `avb`/`verify` flags.
- Does miniboot/u-boot check its own signature? miniboot is BAK (not A/B) - a bad write there bricks.
  Prefer to only touch `boot`+`system` first, keep the inactive slot as a known-good fallback.
