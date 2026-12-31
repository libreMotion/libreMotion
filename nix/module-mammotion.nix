{
  config,
  lib,
  pkgs,
  ...
}:

let
  cfg = config.libremotion;

  mountHbreScript = pkgs.writeShellScript "yuka-mount-hbre" ''
    set -eu
    slot_suffix="$(tr ' ' '\n' < /proc/cmdline | sed -n 's/^hobotboot\.slot_suffix=//p' | head -n 1)"
    case "$slot_suffix" in
      _a) dev="/dev/mmcblk0p14" ;;
      _b) dev="/dev/mmcblk0p15" ;;
      "")
        echo "yuka-mount-hbre: hobotboot.slot_suffix missing in /proc/cmdline" >&2
        exit 0
        ;;
      *)
        echo "yuka-mount-hbre: unexpected slot_suffix '$slot_suffix'" >&2
        exit 1
        ;;
    esac

    mkdir -p /usr/hobot
    if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /usr/hobot; then
      echo "yuka-mount-hbre: /usr/hobot already mounted"
      exit 0
    fi

    if [ -b "$dev" ]; then
      exec ${pkgs.util-linuxMinimal}/bin/mount -t ext4 -o ro,noatime "$dev" /usr/hobot
    fi
    echo "yuka-mount-hbre: block device $dev not found" >&2
    exit 1
  '';

  bspInitScript = pkgs.writeShellScript "yuka-bsp-init" ''
    set -u

    ensure_gpio() {
      local pin="$1" dir="$2" val="$3"
      local base="/sys/class/gpio/gpio''${pin}"
      if [ ! -e /sys/class/gpio/export ]; then
        echo "yuka-bsp-init: gpio sysfs unavailable, skipping gpio''${pin}" >&2
        return 0
      fi
      [ -d "$base" ] || echo "$pin" > /sys/class/gpio/export 2>/dev/null || true
      if [ -d "$base" ]; then
        if [ "$dir" = "out" ]; then
          local cur_dir cur_val
          cur_dir="$(cat "''${base}/direction" 2>/dev/null || true)"
          cur_val="$(cat "''${base}/value" 2>/dev/null || true)"
          if [ "$cur_dir" = "out" ] && [ "$cur_val" = "$val" ]; then
            return 0
          fi
          if [ "$val" = "1" ]; then
            echo "high" > "''${base}/direction" 2>/dev/null || true
          elif [ "$val" = "0" ]; then
            echo "low" > "''${base}/direction" 2>/dev/null || true
          else
            echo "out" > "''${base}/direction" 2>/dev/null || true
          fi
        else
          echo "$dir" > "''${base}/direction" 2>/dev/null || true
        fi
      fi
    }

    wifi_power_reset() {
      if [ -w /sys/class/gpio/gpio499/value ]; then
        echo 0 > /sys/class/gpio/gpio499/value
        sleep 1
        echo 1 > /sys/class/gpio/gpio499/value
        sleep 1
      fi
    }

    has_wifi_usb() {
      for dev in /sys/bus/usb/devices/*; do
        [ -f "$dev/idVendor" ] && [ -f "$dev/idProduct" ] || continue
        if [ "$(cat "$dev/idVendor" 2>/dev/null)" = "0bda" ] && \
           [ "$(cat "$dev/idProduct" 2>/dev/null)" = "b733" ]; then
          return 0
        fi
      done
      return 1
    }

    load_mod() {
      local mod="$1"
      shift
      ${
        if moduleTree == null then
          ''
            if ! ${pkgs.kmod}/bin/modprobe -q "$mod" "$@"; then
              echo "yuka-bsp-init: optional module $mod failed or absent" >&2
            fi
          ''
        else
          ''
            if ! ${pkgs.kmod}/bin/modprobe -d "${moduleTree}" -q "$mod" "$@"; then
              echo "yuka-bsp-init: optional module $mod failed or absent" >&2
            fi
          ''
      }
    }

    # Stock GPIO mapping (verified from hardware bring-up).
    ensure_gpio 348 out 0 # R_LED
    ensure_gpio 407 out 0 # G_LED
    ensure_gpio 408 out 0 # B_LED
    ensure_gpio 355 out 0 # HEADLAMP
    ensure_gpio 356 out 0 # FAN_CTRL
    ensure_gpio 425 out 0 # SPK_EN
    ensure_gpio 400 out 1 # LIDAR_POWER
    ensure_gpio 399 out 1 # HUB_POWER
    ensure_gpio 499 out 1 # WIFI_POWER

    # Point built-in firmware_class at /userdata/firmware first (for zero-blob Realtek BT firmware),
    # falling back to /lib/firmware (where regulatory.db resides).
    bt_fw_extracted=0
    if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata && \
       [ ! -s /userdata/firmware/rtl8723fu_fw ]; then
      for sys_part in /dev/mmcblk0p13 /dev/mmcblk0p12; do
        if [ -b "$sys_part" ]; then
          ${pkgs.coreutils}/bin/mkdir -p -m 0755 /userdata/firmware
          ${pkgs.e2fsprogs}/bin/debugfs -R "dump /lib/firmware/rtl_bt/rtl8733bu_fw.bin /userdata/firmware/rtl8723fu_fw" "$sys_part" >/dev/null 2>&1 || true
          ${pkgs.e2fsprogs}/bin/debugfs -R "dump /lib/firmware/rtl_bt/rtl8733bu_config.bin /userdata/firmware/rtl8723fu_config" "$sys_part" >/dev/null 2>&1 || true
          ${pkgs.coreutils}/bin/chmod 0644 /userdata/firmware/rtl8723fu_fw /userdata/firmware/rtl8723fu_config 2>/dev/null || true
          if [ -s /userdata/firmware/rtl8723fu_fw ]; then
            bt_fw_extracted=1
            break
          fi
        fi
      done
    fi

    # Extract device BLE RSA private key read-only from stock app partition onto /userdata/firmware (0400).
    if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata && \
       [ ! -s /userdata/firmware/ble_rsa_key.pem ]; then
      ${pkgs.coreutils}/bin/mkdir -p -m 0755 /userdata/firmware
      for app_part in /dev/mmcblk0p17 /dev/mmcblk0p16; do
        if [ -b "$app_part" ]; then
          ${pkgs.e2fsprogs}/bin/debugfs -R "dump /pkgs/system_io/cfg/rsa_private.pem /userdata/firmware/ble_rsa_key.pem" "$app_part" >/dev/null 2>&1 || true
          if [ -s /userdata/firmware/ble_rsa_key.pem ]; then
            ${pkgs.coreutils}/bin/chmod 0400 /userdata/firmware/ble_rsa_key.pem 2>/dev/null || true
            break
          fi
          ${pkgs.coreutils}/bin/rm -f -- /userdata/firmware/ble_rsa_key.pem 2>/dev/null || true
        fi
      done
    fi

    if [ -w /sys/module/firmware_class/parameters/path ]; then
      printf '%s' "/userdata/firmware" > /sys/module/firmware_class/parameters/path 2>/dev/null || true
    fi

    # Open-source audio, wireless (RTL8733BU 0bda:b733), Bluetooth, camera/VIO, and AgileX compat modules.
    load_mod es8156
    load_mod designware_i2s i2s_ms=1
    load_mod snd-soc-hobot-sound-duplex-host
    if [ "$bt_fw_extracted" -eq 1 ]; then
      ${pkgs.kmod}/bin/modprobe -r rtk_btusb 2>/dev/null || true
    fi
    load_mod rtk_btusb
    load_mod 8733bu rtw_power_mgnt=0 rtw_ips_mode=0 rtw_enusbss=0
    load_mod hobot_vio_common
    load_mod hobot_lpwm
    load_mod vs_ops_nat
    load_mod vs_cam_ctrl
    load_mod vs_isc
    load_mod vs_sif_nat
    load_mod vs_isp_nat
    load_mod vs_vse_nat
    load_mod hobot_vin_vnode
    load_mod hobot_vin_vcon
    load_mod hobot_mipiphy
    load_mod hobot_mipicsi
    load_mod hobot_camsys
    load_mod hobot_sensor
    load_mod hobot_isi_sensor
    load_mod hobot_gdc
    load_mod agilex_efd
    load_mod agilex_icm42688

    ${pkgs.iproute2}/bin/ip link set lo multicast on || true

    # Realtek 0bda:b733 Wi-Fi enumeration retry loop with gpio499 power cycle.
    attempt=0
    max_attempt=10
    while [ "$attempt" -lt "$max_attempt" ]; do
      attempt=$((attempt + 1))
      if ! has_wifi_usb; then
        echo "yuka-bsp-init: USB 0bda:b733 not found (attempt $attempt/$max_attempt), resetting gpio499" >&2
        wifi_power_reset
        continue
      fi
      if [ ! -e /sys/class/net/wlan0 ]; then
        echo "yuka-bsp-init: wlan0 missing (attempt $attempt/$max_attempt), resetting gpio499" >&2
        wifi_power_reset
        continue
      fi
      if ${pkgs.iproute2}/bin/ip link set wlan0 up; then
        sleep 1
        if has_wifi_usb && [ -e /sys/class/net/wlan0 ]; then
          break
        fi
      fi
      sleep 1
    done
  '';

  httpPort = lib.last (lib.splitString ":" cfg.httpListen);
  esphomePort = lib.last (lib.splitString ":" cfg.esphomeListen);

  declarativeWifiJson =
    if cfg.wifi.networks == [ ] then
      null
    else
      pkgs.writeText "libremotion-wifi-networks.json" (
        builtins.toJSON (
          map (n: {
            inherit (n) ssid;
            psk_file = n.pskFile;
          }) cfg.wifi.networks
        )
      );

  # Persistent flight recorder writing journald logs, pstore panic dumps, and optional netconsole
  # onto the shared /userdata partition (mmcblk0p24) so logs survive fallback to the standby A/B slot.
  flightRecorderScript = pkgs.writeShellScript "yuka-flight-recorder" ''
    set -u

    # Wait briefly for /userdata mount; skip cleanly if no /userdata partition exists.
    waited=0
    while [ "$waited" -lt 10 ]; do
      if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata; then
        break
      fi
      ${pkgs.coreutils}/bin/sleep 1
      waited=$((waited + 1))
    done

    if ! ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata; then
      echo "yuka-flight-recorder: /userdata is not mounted, skipping persistent logging" >&2
      exit 0
    fi

    log_dir="/userdata/libremotion-logs"
    ${pkgs.coreutils}/bin/mkdir -p "$log_dir"
    ${pkgs.coreutils}/bin/chmod 700 "$log_dir"

    # Keep only the 10 newest boot logs and 10 newest failure reports.
    ${pkgs.coreutils}/bin/ls -1t "$log_dir"/boot-*.log 2>/dev/null \
      | ${pkgs.coreutils}/bin/tail -n +11 \
      | ${pkgs.findutils}/bin/xargs -r ${pkgs.coreutils}/bin/rm -f --
    ${pkgs.coreutils}/bin/ls -1t "$log_dir"/fail-*.log 2>/dev/null \
      | ${pkgs.coreutils}/bin/tail -n +11 \
      | ${pkgs.findutils}/bin/xargs -r ${pkgs.coreutils}/bin/rm -f --

    boot_id="$(${pkgs.coreutils}/bin/cat /proc/sys/kernel/random/boot_id 2>/dev/null || echo unknown)"
    boot_log="$log_dir/boot-''${boot_id}.log"

    if [ -d /sys/fs/pstore ] && [ -n "$(${pkgs.coreutils}/bin/ls -A /sys/fs/pstore 2>/dev/null || true)" ]; then
      pstore_dst="$log_dir/pstore-''${boot_id}"
      ${pkgs.coreutils}/bin/mkdir -p "$pstore_dst"
      ${pkgs.coreutils}/bin/chmod 700 "$pstore_dst"
      ${pkgs.coreutils}/bin/cp -a /sys/fs/pstore/. "$pstore_dst/" || true
    fi

    {
      echo "=== libreMotion flight recorder ==="
      echo "boot_id=$boot_id"
      echo "uptime=$(${pkgs.coreutils}/bin/cat /proc/uptime 2>/dev/null || true)"
      echo "cmdline=$(${pkgs.coreutils}/bin/cat /proc/cmdline 2>/dev/null || true)"
      echo "uname=$(${pkgs.coreutils}/bin/uname -a 2>/dev/null || true)"
      echo "--- slot status ---"
      ${lib.getExe cfg.package} slot status --device /dev/mmcblk0p4 2>&1 || true
      echo "--- journal ---"
    } > "$boot_log"
    ${pkgs.coreutils}/bin/chmod 600 "$boot_log"
    ${pkgs.coreutils}/bin/ln -sfn "libremotion-logs/boot-''${boot_id}.log" /userdata/libremotion-boot-latest.log

    if [ -s /userdata/netconsole.conf ]; then
      nc_args="$(${pkgs.coreutils}/bin/head -n 1 /userdata/netconsole.conf)"
      if [ -n "$nc_args" ]; then
        ${
          if moduleTree == null then
            ''${pkgs.kmod}/bin/modprobe -q netconsole netconsole="$nc_args" || true''
          else
            ''${pkgs.kmod}/bin/modprobe -d "${moduleTree}" -q netconsole netconsole="$nc_args" || true''
        }
      fi
    fi

    exec ${config.systemd.package}/bin/journalctl -f --no-tail -o short-monotonic >> "$boot_log" 2>&1
  '';

  # Two-phase headless A/B boot failsafe using monotonic /proc/uptime deadlines.
  # Zero dependency on /usr/hobot/bin/ota_tool, libupdate.so.1, or UART.
  bootHealthcheckScript = pkgs.writeShellScript "yuka-boot-healthcheck" ''
    set -u

    uptime_sec() {
      ${pkgs.coreutils}/bin/cut -d. -f1 /proc/uptime
    }

    boot_medium="$(${pkgs.coreutils}/bin/tr ' ' '\n' < /proc/cmdline | ${pkgs.gnused}/bin/sed -n 's/^hobotboot\.medium=//p' | ${pkgs.coreutils}/bin/head -n 1)"
    if [ "$boot_medium" = "nor" ] || [ "$boot_medium" = "SD" ]; then
      echo "yuka-boot-healthcheck: skipping failsafe for medium=$boot_medium"
      exit 0
    fi

    pending_marker="/userdata/libremotion-TRIAL-BOOT-PENDING.txt"
    boot_id="$(${pkgs.coreutils}/bin/cat /proc/sys/kernel/random/boot_id 2>/dev/null || echo unknown)"
    log_dir="/userdata/libremotion-logs"

    # Check whether this boot slot is already confirmed good (successful_boot=true).
    confirm_out="$(${lib.getExe cfg.package} slot is-confirmed --device /dev/mmcblk0p4 2>&1)"
    confirm_rc=$?
    if [ "$confirm_rc" -eq 0 ]; then
      echo "yuka-boot-healthcheck: slot already confirmed ($confirm_out); failsafe idle"
      if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata; then
        ${pkgs.coreutils}/bin/rm -f -- "$pending_marker"
      fi
      ${pkgs.coreutils}/bin/touch /run/libremotion-phase1-ok
      exit 0
    fi
    echo "yuka-boot-healthcheck: unconfirmed trial boot ($confirm_out, rc=$confirm_rc); arming failsafe"

    last_probe="not yet executed"

    dump_failure_and_reboot() {
      local reason="$1"
      echo "yuka-boot-healthcheck: FAILSAFE TRIGGERED: $reason" >&2

      if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata; then
        ${pkgs.coreutils}/bin/mkdir -p "$log_dir"
        ${pkgs.coreutils}/bin/chmod 700 "$log_dir"
        local fail_log="$log_dir/fail-''${boot_id}.log"
        {
          echo "=== libreMotion failsafe failure report ==="
          echo "reason=$reason"
          echo "boot_id=$boot_id"
          echo "uptime=$(${pkgs.coreutils}/bin/cat /proc/uptime 2>/dev/null || true)"
          echo "cmdline=$(${pkgs.coreutils}/bin/cat /proc/cmdline 2>/dev/null || true)"
          echo "--- slot status ---"
          ${lib.getExe cfg.package} slot status --device /dev/mmcblk0p4 2>&1 || true
          echo "--- last health-probe ---"
          echo "$last_probe"
          echo "--- ip addr ---"
          ${pkgs.iproute2}/bin/ip addr 2>&1 || true
          echo "--- ip route ---"
          ${pkgs.iproute2}/bin/ip route 2>&1 || true
          echo "--- /proc/net/arp ---"
          ${pkgs.coreutils}/bin/cat /proc/net/arp 2>&1 || true
          echo "--- usb devices ---"
          for udev in /sys/bus/usb/devices/*; do
            [ -f "$udev/idVendor" ] && [ -f "$udev/idProduct" ] || continue
            echo "$(${pkgs.coreutils}/bin/basename "$udev"): $(${pkgs.coreutils}/bin/cat "$udev/idVendor" 2>/dev/null):$(${pkgs.coreutils}/bin/cat "$udev/idProduct" 2>/dev/null)"
          done
          echo "--- lsmod ---"
          ${pkgs.kmod}/bin/lsmod 2>&1 || true
          echo "--- Wi-Fi config files (redacted metadata only) ---"
          for wf in /userdata/wpa_supplicant.conf /usr/config/wifi_list.json /run/wpa_supplicant-wlan0.conf; do
            if [ -e "$wf" ]; then
              echo "file=$wf exists=yes size_bytes=$(${pkgs.coreutils}/bin/stat -c%s "$wf" 2>/dev/null || echo unknown) mode=$(${pkgs.coreutils}/bin/stat -c%a "$wf" 2>/dev/null || echo unknown)"
            else
              echo "file=$wf exists=no"
            fi
          done
          if [ -e /userdata/wpa_supplicant.conf ]; then
            echo "userdata_wpa_network_blocks=$(${pkgs.gnugrep}/bin/grep -Ec '^[[:space:]]*network=' /userdata/wpa_supplicant.conf 2>/dev/null || echo 0)"
          fi
          if [ -e /run/wpa_supplicant-wlan0.conf ]; then
            echo "runtime_wpa_network_blocks=$(${pkgs.gnugrep}/bin/grep -Ec '^[[:space:]]*network=' /run/wpa_supplicant-wlan0.conf 2>/dev/null || echo 0)"
          fi
          echo "--- dmesg ---"
          ${pkgs.util-linuxMinimal}/bin/dmesg 2>&1 || true
          echo "--- journalctl -b ---"
          ${config.systemd.package}/bin/journalctl -b --no-pager 2>&1 || true
        } > "$fail_log"
        ${pkgs.coreutils}/bin/chmod 600 "$fail_log"
        ${pkgs.coreutils}/bin/ln -sfn "libremotion-logs/fail-''${boot_id}.log" /userdata/libremotion-last-failure.log
        ${pkgs.coreutils}/bin/rm -f -- "$pending_marker"
      fi

      ${pkgs.coreutils}/bin/sync
      (${pkgs.coreutils}/bin/sleep 4; ${config.systemd.package}/bin/systemctl --force --force reboot; ${pkgs.coreutils}/bin/sleep 5; echo 1 > /proc/sys/kernel/sysrq; echo b > /proc/sysrq-trigger) &
      exit 1
    }

      # Phase 1: wait for Wi-Fi gateway reachability, SSH banner, HTTP /api/status 200, and ESPHome TCP listener.
      start_sec="$(uptime_sec)"
      net_timeout=${toString cfg.failsafe.networkTimeoutSec}
      wifi_kicked=0
      while true; do
        if ${lib.getExe cfg.package} slot is-confirmed --device /dev/mmcblk0p4 >/dev/null 2>&1; then
          echo "yuka-boot-healthcheck: slot confirmed during Phase 1"
          if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata; then
            ${pkgs.coreutils}/bin/rm -f -- "$pending_marker"
          fi
          ${pkgs.coreutils}/bin/touch /run/libremotion-phase1-ok
          exit 0
        fi

        last_probe="$(${lib.getExe cfg.package} health-probe \
          --iface ${cfg.failsafe.interface} \
          --ssh-port 22 \
          --http-port ${httpPort} \
          --tcp-port ${esphomePort} \
          --timeout-ms 2500 2>&1)"
        if [ $? -eq 0 ]; then
          echo "yuka-boot-healthcheck: Phase 1 passed ($last_probe)"
          ${pkgs.coreutils}/bin/touch /run/libremotion-phase1-ok
          break
        fi

        elapsed=$(( $(uptime_sec) - start_sec ))
        if [ "$elapsed" -ge 45 ] && [ "$wifi_kicked" -eq 0 ]; then
          wifi_kicked=1
          echo "yuka-boot-healthcheck: Phase 1 at ''${elapsed}s, kicking Wi-Fi (${cfg.failsafe.interface})" >&2
          ${config.systemd.package}/bin/systemctl restart wpa-supplicant-wlan0.service || true
          ${config.systemd.package}/bin/networkctl reconfigure ${cfg.failsafe.interface} || true
        fi
        if [ "$elapsed" -ge "$net_timeout" ]; then
          cur_state="$(${lib.getExe cfg.package} slot is-confirmed --device /dev/mmcblk0p4 2>&1 || true)"
          tries_left="$(printf '%s\n' "$cur_state" | ${pkgs.gnused}/bin/sed -n 's/.*tries_remaining=\([0-9][0-9]*\).*/\1/p' | ${pkgs.coreutils}/bin/head -n 1)"
          if [ -z "$tries_left" ] || [ "$tries_left" -le 1 ]; then
            ${lib.getExe cfg.package} slot rollback --device /dev/mmcblk0p4 || true
          fi
          dump_failure_and_reboot "Phase 1 timeout (''${net_timeout}s): Wi-Fi gateway/SSH/daemon health-probe did not pass ($cur_state)"
        fi
        ${pkgs.coreutils}/bin/sleep 2
      done

    # Phase 2: confirmation gate.
    ${
      if cfg.failsafe.requireManualConfirm then
        ''
          confirm_timeout=${toString cfg.failsafe.confirmTimeoutSec}
          confirm_start="$(uptime_sec)"
          if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata; then
            {
              echo "libreMotion trial boot is healthy and waiting for manual SSH confirmation."
              echo "Run: libremotiond slot mark-good --device /dev/mmcblk0p4"
              echo "Deadline: ''${confirm_timeout}s from Phase 1 pass (boot_id=$boot_id)."
              echo "If not confirmed in time, misc BCB will roll back to the fallback slot and reboot."
            } > "$pending_marker"
            ${pkgs.coreutils}/bin/sync
          fi

          while true; do
            if ${lib.getExe cfg.package} slot is-confirmed --device /dev/mmcblk0p4 >/dev/null 2>&1; then
              echo "yuka-boot-healthcheck: manual confirmation observed; trial boot complete"
              if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata; then
                ${pkgs.coreutils}/bin/mkdir -p "$log_dir"
                ${pkgs.coreutils}/bin/chmod 700 "$log_dir"
                echo "confirmed boot_id=$boot_id uptime=$(${pkgs.coreutils}/bin/cat /proc/uptime 2>/dev/null || true)" > "$log_dir/confirmed-''${boot_id}.txt"
                ${pkgs.coreutils}/bin/rm -f -- "$pending_marker"
              fi
              ${pkgs.coreutils}/bin/sync
              exit 0
            fi

            confirm_elapsed=$(( $(uptime_sec) - confirm_start ))
            if [ "$confirm_elapsed" -ge "$confirm_timeout" ]; then
              ${lib.getExe cfg.package} slot rollback --device /dev/mmcblk0p4 || true
              dump_failure_and_reboot "Phase 2 timeout (''${confirm_timeout}s): manual SSH confirmation ('libremotiond slot mark-good') not received; rolled back misc BCB to fallback slot"
            fi
            ${pkgs.coreutils}/bin/sleep 2
          done
        ''
      else
        ''
          steady_required=${toString cfg.failsafe.autoConfirmSteadySec}
          phase2_limit=$(( steady_required + 120 ))
          phase2_start="$(uptime_sec)"
          healthy_sec=0
          fail_streak=0

          while true; do
            if ${lib.getExe cfg.package} slot is-confirmed --device /dev/mmcblk0p4 >/dev/null 2>&1; then
              echo "yuka-boot-healthcheck: slot confirmed during Phase 2"
              if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata; then
                ${pkgs.coreutils}/bin/rm -f -- "$pending_marker"
              fi
              exit 0
            fi

            last_probe="$(${lib.getExe cfg.package} health-probe \
              --iface ${cfg.failsafe.interface} \
              --ssh-port 22 \
              --http-port ${httpPort} \
              --tcp-port ${esphomePort} \
              --timeout-ms 2500 2>&1)"
            if [ $? -eq 0 ]; then
              fail_streak=0
              healthy_sec=$(( healthy_sec + 5 ))
              if [ $(( healthy_sec % 15 )) -eq 0 ]; then
                echo "yuka-boot-healthcheck: Phase 2 progress ''${healthy_sec}s/''${steady_required}s"
              fi
              if [ "$healthy_sec" -ge "$steady_required" ]; then
                echo "yuka-boot-healthcheck: steady health confirmed for ''${steady_required}s; marking slot good"
                ${lib.getExe cfg.package} slot mark-good --device /dev/mmcblk0p4
                if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata; then
                  ${pkgs.coreutils}/bin/mkdir -p "$log_dir"
                  ${pkgs.coreutils}/bin/chmod 700 "$log_dir"
                  echo "auto-confirmed boot_id=$boot_id uptime=$(${pkgs.coreutils}/bin/cat /proc/uptime 2>/dev/null || true)" > "$log_dir/confirmed-''${boot_id}.txt"
                  ${pkgs.coreutils}/bin/rm -f -- "$pending_marker"
                fi
                ${pkgs.coreutils}/bin/sync
                exit 0
              fi
            else
              fail_streak=$(( fail_streak + 1 ))
              echo "yuka-boot-healthcheck: Phase 2 probe failed (streak=$fail_streak): $last_probe" >&2
              if [ "$fail_streak" -ge 3 ]; then
                healthy_sec=0
              fi
            fi

            phase2_elapsed=$(( $(uptime_sec) - phase2_start ))
            if [ "$phase2_elapsed" -ge "$phase2_limit" ]; then
              ${lib.getExe cfg.package} slot rollback --device /dev/mmcblk0p4 || true
              dump_failure_and_reboot "Phase 2 timeout (''${phase2_limit}s): failed to sustain ''${steady_required}s healthy probes; rolled back misc BCB to fallback slot"
            fi
            ${pkgs.coreutils}/bin/sleep 5
          done
        ''
    }
  '';

  # Continuous always-on runtime guardian: protects against post-confirmation boot loops
  # (RescueParty streak), local control-plane hangs, and RTL8733BU USB Wi-Fi drops.
  runtimeGuardianScript = pkgs.writeShellScript "yuka-runtime-guardian" ''
    set -u

    uptime_sec() {
      ${pkgs.coreutils}/bin/cut -d. -f1 /proc/uptime
    }

    boot_medium="$(${pkgs.coreutils}/bin/tr ' ' '\n' < /proc/cmdline | ${pkgs.gnused}/bin/sed -n 's/^hobotboot\.medium=//p' | ${pkgs.coreutils}/bin/head -n 1)"
    if [ "$boot_medium" = "nor" ] || [ "$boot_medium" = "SD" ]; then
      echo "yuka-runtime-guardian: skipping for medium=$boot_medium"
      exit 0
    fi

    boot_id="$(${pkgs.coreutils}/bin/cat /proc/sys/kernel/random/boot_id 2>/dev/null || echo unknown)"
    log_dir="/userdata/libremotion-logs"
    streak_file="$log_dir/boot-streak.count"
    stage2_streak_file="$log_dir/stage2-deadman-streak"
    counted_marker="/run/libremotion-boot-streak-counted"
    max_streak=${toString cfg.failsafe.maxBootFailStreak}
    local_rollback_sec=${toString cfg.failsafe.runtimeLocalFailRollbackSec}

    rollback_and_reboot() {
      local tag="$1"
      local reason="$2"
      echo "yuka-runtime-guardian: ROLLBACK TRIGGERED ($tag): $reason" >&2
      if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata; then
        ${pkgs.coreutils}/bin/mkdir -p -m 0700 "$log_dir"
        local fail_log="$log_dir/fail-''${tag}-''${boot_id}.log"
        {
          echo "=== libreMotion runtime guardian rollback ==="
          echo "tag=$tag"
          echo "reason=$reason"
          echo "boot_id=$boot_id"
          echo "uptime=$(${pkgs.coreutils}/bin/cat /proc/uptime 2>/dev/null || true)"
          echo "cmdline=$(${pkgs.coreutils}/bin/cat /proc/cmdline 2>/dev/null || true)"
          echo "--- slot status ---"
          ${lib.getExe cfg.package} slot status --device /dev/mmcblk0p4 2>&1 || true
          echo "--- ip addr ---"
          ${pkgs.iproute2}/bin/ip addr 2>&1 || true
          echo "--- dmesg (tail 120) ---"
          ${pkgs.util-linuxMinimal}/bin/dmesg 2>&1 | ${pkgs.coreutils}/bin/tail -n 120 || true
          echo "--- journalctl -b (tail 200) ---"
          ${config.systemd.package}/bin/journalctl -b --no-pager 2>&1 | ${pkgs.coreutils}/bin/tail -n 200 || true
        } > "$fail_log"
        ${pkgs.coreutils}/bin/chmod 600 "$fail_log"
        ${pkgs.coreutils}/bin/ln -sfn "libremotion-logs/fail-''${tag}-''${boot_id}.log" /userdata/libremotion-last-failure.log
        echo 0 > "$streak_file"
        ${pkgs.coreutils}/bin/rm -f -- "$stage2_streak_file"
      fi
      ${lib.getExe cfg.package} slot rollback --device /dev/mmcblk0p4 || true
      ${pkgs.coreutils}/bin/sync
      ${config.systemd.package}/bin/systemctl --force --force reboot
      ${pkgs.coreutils}/bin/sleep 5
      echo 1 > /proc/sys/kernel/sysrq 2>/dev/null || true
      echo b > /proc/sysrq-trigger 2>/dev/null || true
      exit 1
    }

    # Wait briefly for /userdata mount before checking/updating the boot streak counter.
    waited=0
    while [ "$waited" -lt 10 ]; do
      if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata; then
        break
      fi
      ${pkgs.coreutils}/bin/sleep 1
      waited=$((waited + 1))
    done

    if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata && [ ! -e "$counted_marker" ]; then
      ${pkgs.coreutils}/bin/mkdir -p -m 0700 "$log_dir"
      streak="$(${pkgs.coreutils}/bin/cat "$streak_file" 2>/dev/null || echo 0)"
      case "$streak" in
        ""|*[!0-9]*) streak=0 ;;
      esac
      streak=$((streak + 1))
      echo "$streak" > "$streak_file"
      ${pkgs.coreutils}/bin/chmod 600 "$streak_file"
      ${pkgs.coreutils}/bin/touch "$counted_marker"
      ${pkgs.coreutils}/bin/sync
      echo "yuka-runtime-guardian: boot_streak=$streak (max=$max_streak)"
      if [ "$streak" -gt "$max_streak" ]; then
        rollback_and_reboot "bootloop" "exceeded maxBootFailStreak=$max_streak (boot_streak=$streak)"
      fi
    fi

    local_ok_streak_sec=0
    local_fail_sec=0
    net_fail_sec=0
    boot_streak_cleared=0
    last_usb_reset_sec=""

    while true; do
      if ${lib.getExe cfg.package} health-probe \
        --local-only \
        --ssh-port 22 \
        --http-port ${httpPort} \
        --tcp-port ${esphomePort} \
        --timeout-ms 1500 >/dev/null 2>&1; then
        ${pkgs.coreutils}/bin/touch /run/libremotion-local-ok
        local_fail_sec=0
        local_ok_streak_sec=$((local_ok_streak_sec + 10))
        if [ "$boot_streak_cleared" -eq 0 ] && [ "$local_ok_streak_sec" -ge 120 ]; then
          if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata; then
            ${pkgs.coreutils}/bin/mkdir -p -m 0700 "$log_dir"
            echo 0 > "$streak_file"
            ${pkgs.coreutils}/bin/rm -f -- "$stage2_streak_file"
            ${pkgs.coreutils}/bin/sync
          fi
          boot_streak_cleared=1
          echo "yuka-runtime-guardian: 120s local stability reached; boot streak cleared"
        fi
      else
        local_ok_streak_sec=0
        local_fail_sec=$((local_fail_sec + 10))
        echo "yuka-runtime-guardian: local probe failed (''${local_fail_sec}s/''${local_rollback_sec}s)" >&2
        if [ "$local_fail_sec" -eq 50 ]; then
          echo "yuka-runtime-guardian: restarting sshd.service and libremotiond.service" >&2
          ${config.systemd.package}/bin/systemctl restart sshd.service libremotiond.service || true
        fi
        if [ "$local_fail_sec" -ge "$local_rollback_sec" ]; then
          rollback_and_reboot "runtime" "local control-plane unhealthy for ''${local_fail_sec}s"
        fi
      fi

      if ${lib.getExe cfg.package} health-probe \
        --iface ${cfg.failsafe.interface} \
        --ssh-port 22 \
        --http-port ${httpPort} \
        --tcp-port ${esphomePort} \
        --timeout-ms 1500 >/dev/null 2>&1; then
        net_fail_sec=0
      elif [ "$local_fail_sec" -eq 0 ]; then
        net_fail_sec=$((net_fail_sec + 10))
        if [ "$net_fail_sec" -eq 30 ]; then
          echo "yuka-runtime-guardian: Tier-1 Wi-Fi heal (${cfg.failsafe.interface} unreachable for 30s)" >&2
          ${config.systemd.package}/bin/systemctl restart wpa-supplicant-wlan0.service || true
          ${config.systemd.package}/bin/networkctl reconfigure ${cfg.failsafe.interface} || true
        elif [ "$net_fail_sec" -ge 90 ]; then
          now_s="$(uptime_sec)"
          if [ -z "$last_usb_reset_sec" ] || [ $(( now_s - last_usb_reset_sec )) -ge 180 ]; then
            last_usb_reset_sec="$now_s"
            echo "yuka-runtime-guardian: Tier-2 USB Wi-Fi gpio499 hardware reset (unreachable for ''${net_fail_sec}s)" >&2
            ${config.systemd.package}/bin/systemctl stop wpa-supplicant-wlan0.service || true
            ${pkgs.kmod}/bin/modprobe -r 8733bu 2>/dev/null || true
            if [ -w /sys/class/gpio/gpio499/value ]; then
              echo 0 > /sys/class/gpio/gpio499/value
              ${pkgs.coreutils}/bin/sleep 1
              echo 1 > /sys/class/gpio/gpio499/value
              ${pkgs.coreutils}/bin/sleep 2
            fi
            ${
              if moduleTree == null then
                "${pkgs.kmod}/bin/modprobe -q 8733bu rtw_power_mgnt=0 rtw_ips_mode=0 rtw_enusbss=0 || true"
              else
                ''${pkgs.kmod}/bin/modprobe -d "${moduleTree}" -q 8733bu rtw_power_mgnt=0 rtw_ips_mode=0 rtw_enusbss=0 || true''
            }
            wait_i=0
            while [ "$wait_i" -lt 5 ] && [ ! -e /sys/class/net/${cfg.failsafe.interface} ]; do
              ${pkgs.coreutils}/bin/sleep 1
              wait_i=$((wait_i + 1))
            done
            ${pkgs.iproute2}/bin/ip link set ${cfg.failsafe.interface} up || true
            ${config.systemd.package}/bin/systemctl start wpa-supplicant-wlan0.service || true
            ${config.systemd.package}/bin/networkctl reconfigure ${cfg.failsafe.interface} || true
          fi
        fi
      fi

      ${pkgs.coreutils}/bin/sleep 10
    done
  '';

  moduleTree =
    if cfg.kernel == null then
      null
    else
      pkgs.buildEnv {
        name = "yuka-mini2-kernel-modules";
        paths = [ cfg.kernel ] ++ cfg.extraModulePackages;
        pathsToLink = [ "/lib/modules" ];
      };

  preInitScript = pkgs.writeShellScript "libremotion-init" ''
    export PATH="${pkgs.coreutils}/bin:${pkgs.util-linuxMinimal}/bin:${pkgs.util-linuxMinimal}/sbin"

    [ -e /proc/1 ] || mount -n -t proc -o nosuid,noexec,nodev proc /proc
    mountpoint -q /sys || mount -n -t sysfs -o nosuid,noexec,nodev sysfs /sys
    mountpoint -q /dev || mount -n -t devtmpfs -o nosuid,strictatime,mode=755,size=5% devtmpfs /dev
    mkdir -p /dev/pts /dev/shm
    mountpoint -q /run || mount -n -t tmpfs -o nosuid,nodev,strictatime,mode=755,size=25% tmpfs /run
    mountpoint -q /etc || mount -n -t tmpfs -o nosuid,nodev,mode=755,size=16M tmpfs /etc
    mountpoint -q /tmp || mount -n -t tmpfs -o nosuid,nodev,mode=1777,size=64M tmpfs /tmp
    mountpoint -q /var || mount -n -t tmpfs -o nosuid,nodev,mode=0755,size=64M tmpfs /var

    # Keep bootloaders, factory, rootfs, and both system/boot/hbre/app A/B partitions write-protected
    # at the kernel block layer so nothing in userspace can accidentally corrupt either slot.
    slot_suffix=""
    for tok in $(cat /proc/cmdline 2>/dev/null || true); do
      case "$tok" in
        hobotboot.slot_suffix=*) slot_suffix="''${tok#*=}" ;;
      esac
    done
    case "$slot_suffix" in
      _a) [ -e /dev/root ] || ln -s /dev/mmcblk0p12 /dev/root 2>/dev/null || true ;;
      _b) [ -e /dev/root ] || ln -s /dev/mmcblk0p13 /dev/root 2>/dev/null || true ;;
    esac
    ro_parts="/dev/mmcblk0p1 /dev/mmcblk0p2 /dev/mmcblk0p3 /dev/mmcblk0p5 /dev/mmcblk0p6 /dev/mmcblk0p7 /dev/mmcblk0p8 /dev/mmcblk0p9 /dev/mmcblk0p10 /dev/mmcblk0p11 /dev/mmcblk0p12 /dev/mmcblk0p13 /dev/mmcblk0p14 /dev/mmcblk0p15 /dev/mmcblk0p16 /dev/mmcblk0p17 /dev/mmcblk0p18"
    case "$slot_suffix" in
      _a) ro_parts="$ro_parts /dev/mmcblk0p21" ;;
      _b) ro_parts="$ro_parts /dev/mmcblk0p20" ;;
    esac
    for p in $ro_parts; do
      [ -b "$p" ] && blockdev --setro "$p" 2>/dev/null || true
    done

    # Prefer /userdata/firmware early so firmware_class falls back cleanly to /lib/firmware.
    if [ -w /sys/module/firmware_class/parameters/path ]; then
      printf '%s' "/userdata/firmware" > /sys/module/firmware_class/parameters/path 2>/dev/null || true
    fi

    # Pre-systemd 135s monotonic uptime dead-man backstop: if Stage 2 or systemd
    # ever fails before yuka-boot-healthcheck marks /run/libremotion-phase1-ok or
    # yuka-runtime-guardian marks /run/libremotion-local-ok, archive diagnostics to
    # /userdata, roll back misc BCB when unconfirmed or repeated, and warm-reboot.
    (
      start_s="$(cut -d. -f1 /proc/uptime 2>/dev/null || echo 0)"
      while true; do
        if [ -e /run/libremotion-phase1-ok ] || [ -e /run/libremotion-local-ok ]; then
          exit 0
        fi
        now_s="$(cut -d. -f1 /proc/uptime 2>/dev/null || echo 0)"
        if [ $(( now_s - start_s )) -ge 135 ]; then
          mkdir -p /userdata
          if ! mountpoint -q /userdata && [ -b /dev/mmcblk0p24 ]; then
            mount -t ext4 -o rw,noatime /dev/mmcblk0p24 /userdata 2>/dev/null || true
          fi
          streak=0
          if mountpoint -q /userdata; then
            mkdir -p -m 0700 /userdata/libremotion-logs
            streak_file="/userdata/libremotion-logs/stage2-deadman-streak"
            streak="$(cat "$streak_file" 2>/dev/null || echo 0)"
            case "$streak" in
              ""|*[!0-9]*) streak=0 ;;
            esac
            streak=$((streak + 1))
            echo "$streak" > "$streak_file"
            chmod 600 "$streak_file"
            {
              echo "=== libreMotion Stage-2 dead-man backstop triggered at uptime=''${now_s}s streak=''${streak} ==="
              echo "cmdline=$(cat /proc/cmdline 2>/dev/null || true)"
              echo "--- /proc/mounts ---"
              cat /proc/mounts 2>&1 || true
              echo "--- ls -la /etc ---"
              ls -la /etc 2>&1 || true
              echo "--- dmesg ---"
              dmesg 2>&1 || true
            } > /userdata/libremotion-logs/deadman-stage2.log
            chmod 600 /userdata/libremotion-logs/deadman-stage2.log
            ln -sfn libremotion-logs/deadman-stage2.log /userdata/libremotion-last-failure.log
          fi
          if ! ${lib.getExe cfg.package} slot is-confirmed --device /dev/mmcblk0p4 >/dev/null 2>&1 || [ "$streak" -ge 2 ]; then
            ${lib.getExe cfg.package} slot rollback --device /dev/mmcblk0p4 || true
            if mountpoint -q /userdata; then
              echo 0 > /userdata/libremotion-logs/stage2-deadman-streak
            fi
          fi
          sync
          echo 1 > /proc/sys/kernel/sysrq 2>/dev/null || true
          echo b > /proc/sysrq-trigger 2>/dev/null || true
          exit 1
        fi
        sleep 5
      done
    ) </dev/null >/dev/null 2>&1 &

    exec /sbin/stage2-init "$@"
  '';
in
{
  options.libremotion = {
    enable = lib.mkEnableOption "libreMotion Mammotion robotic mower appliance configuration";

    model = lib.mkOption {
      type = lib.types.str;
      default = "yuka-mini2-800-lidar";
      description = "Hardware model profile slug or internal code passed to libremotiond --model.";
    };

    kernel = lib.mkOption {
      type = lib.types.nullOr lib.types.package;
      default = null;
      description = "Custom Horizon X5 kernel package exposing /lib/modules.";
    };

    extraModulePackages = lib.mkOption {
      type = lib.types.listOf lib.types.package;
      default = [ ];
      description = "Extra out-of-tree kernel module packages (for example agilex-compat).";
    };

    package = lib.mkOption {
      type = lib.types.package;
      description = "The libremotiond package to run as the main robot daemon.";
    };

    systemdPackage = lib.mkOption {
      type = lib.types.nullOr lib.types.package;
      default = null;
      description = "Optional slimmed systemd package override for appliance rootfs.";
    };

    backend = lib.mkOption {
      type = lib.types.enum [
        "native"
        "sim"
        "msgbus"
      ];
      default = "native";
      description = "Hardware backend mode passed to libremotiond.";
    };

    mountVendorHbre = lib.mkOption {
      type = lib.types.bool;
      default = false;
      description = "Optionally mount vendor hbre_a/b read-only at /usr/hobot (disabled for pure-source libreMotion).";
    };

    dataDir = lib.mkOption {
      type = lib.types.str;
      default = "/userdata/libremotion";
      description = "Persistent writable state directory for libreMotion map backups and GPS anchor metadata.";
    };

    mapDir = lib.mkOption {
      type = lib.types.str;
      default = "/usr/colmap_data/host/map";
      description = "Persistent map directory passed to libremotiond.";
    };

    navConfigDir = lib.mkOption {
      type = lib.types.str;
      default = "/usr/config/nav";
      description = "Persistent navigation config directory passed to libremotiond.";
    };

    httpListen = lib.mkOption {
      type = lib.types.str;
      default = "0.0.0.0:8080";
      description = "HTTP/WebUI listen address for libremotiond.";
    };

    esphomeListen = lib.mkOption {
      type = lib.types.str;
      default = "0.0.0.0:6053";
      description = "ESPHome native API listen address for libremotiond.";
    };

    enableBluetooth = lib.mkOption {
      type = lib.types.bool;
      default = false;
      description = "Include BlueZ stack (disabled by default to keep rootfs compact until needed).";
    };

    authorizedKeys = lib.mkOption {
      type = lib.types.listOf lib.types.str;
      default = [ ];
      description = "SSH public keys authorized for root login (merges with users.users.root.openssh.authorizedKeys.keys).";
    };

    rootDevice = lib.mkOption {
      type = lib.types.str;
      default = "/dev/root";
      description = "Block device for read-only rootfs (/dev/root resolves dynamically to system_a p12 or system_b p13).";
    };

    wifiCountry = lib.mkOption {
      type = lib.types.str;
      default = "DE";
      description = "ISO 3166-1 alpha-2 regulatory country code written to runtime wpa_supplicant config for 5 GHz channels.";
    };

    wifi = {
      networks = lib.mkOption {
        default = [ ];
        description = "Declarative Wi-Fi networks provisioned via runtime secret files (for example sops-nix).";
        type = lib.types.listOf (
          lib.types.submodule {
            options = {
              ssid = lib.mkOption {
                type = lib.types.str;
                description = "Wi-Fi SSID.";
              };
              pskFile = lib.mkOption {
                type = lib.types.nullOr lib.types.str;
                default = null;
                description = "Runtime path to file containing WPA passphrase or 64-hex PSK (null for open network).";
              };
            };
          }
        );
      };
    };

    failsafe = {
      enable = lib.mkOption {
        type = lib.types.bool;
        default = true;
        description = "Enable headless no-UART A/B boot failsafe and persistent /userdata flight recorder.";
      };

      interface = lib.mkOption {
        type = lib.types.str;
        default = "wlan0";
        description = "Network interface verified for default gateway reachability during trial boots.";
      };

      networkTimeoutSec = lib.mkOption {
        type = lib.types.ints.positive;
        default = 120;
        description = "Monotonic uptime seconds allowed for Wi-Fi gateway reachability, SSH banner, and daemon readiness.";
      };

      requireManualConfirm = lib.mkOption {
        type = lib.types.bool;
        default = false;
        description = "On an unconfirmed A/B trial boot (successful_boot=false), require manual 'libremotiond slot mark-good' over SSH within confirmTimeoutSec or roll back to the fallback slot and reboot.";
      };

      confirmTimeoutSec = lib.mkOption {
        type = lib.types.ints.positive;
        default = 900;
        description = "Monotonic seconds after Phase 1 passes to run 'libremotiond slot mark-good' when requireManualConfirm is true.";
      };

      autoConfirmSteadySec = lib.mkOption {
        type = lib.types.ints.positive;
        default = 60;
        description = "Consecutive seconds of passing health-probe runs required before auto-confirming when requireManualConfirm is false.";
      };

      maxBootFailStreak = lib.mkOption {
        type = lib.types.ints.positive;
        default = 3;
        description = "Consecutive boots without reaching 120s healthy local control-plane before automatic BCB rollback to the fallback slot.";
      };

      runtimeLocalFailRollbackSec = lib.mkOption {
        type = lib.types.ints.positive;
        default = 180;
        description = "Seconds of continuous local control-plane failure despite service restart before automatic BCB rollback to the fallback slot.";
      };
    };

    mammotionCompat = {
      enable = lib.mkEnableOption "Backdoor-free Mammotion Cloud MQTT and local BLE BluFi compatibility bridge";

      cloudEnable = lib.mkOption {
        type = lib.types.bool;
        default = true;
        description = "Initial Cloud MQTT bridge state when stateFile does not exist yet.";
      };

      bleEnable = lib.mkOption {
        type = lib.types.bool;
        default = true;
        description = "Initial local BLE GATT/BluFi bridge state when stateFile does not exist yet.";
      };

      stateFile = lib.mkOption {
        type = lib.types.str;
        default = "/userdata/libremotion-compat.json";
        description = "Persistent JSON file storing runtime Cloud/BLE enable toggles.";
      };

      credsPath = lib.mkOption {
        type = lib.types.str;
        default = "/usr/config/systemio/devname";
        description = "Path to factory device identity file containing product_key, dev_name, and dev_secret.";
      };

      mqttConfigPath = lib.mkOption {
        type = lib.types.str;
        default = "/usr/config/miot_mqtt_config.json";
        description = "Path to MIOT MQTT broker configuration JSON.";
      };

      socUidPath = lib.mkOption {
        type = lib.types.str;
        default = "/userdata/libremotion-mcu-uid";
        description = "Path to cached 24-hex STM32H5 DEV_INFO_CHIP_UID file used as MIOT cpuId.";
      };

      bleRsaKeyPath = lib.mkOption {
        type = lib.types.str;
        default = "/userdata/firmware/ble_rsa_key.pem";
        description = "Path to device RSA private key PEM extracted read-only for BleSignatureReq.";
      };
    };

    ai = {
      enable = lib.mkEnableOption "OpenAI-compatible Vision Obstacle Triage and BEV Semantic Auto-Mapper";

      baseUrl = lib.mkOption {
        type = lib.types.str;
        default = "https://pwnry.ai/api/ai/v1";
        description = "Base URL of the OpenAI-compatible vision API endpoint.";
      };

      apiKeyFile = lib.mkOption {
        type = lib.types.nullOr lib.types.str;
        default = null;
        description = "Path to a file containing the API bearer token (for example config.sops.secrets.<name>.path).";
      };

      triageModel = lib.mkOption {
        type = lib.types.str;
        default = "gemini-3.8-flash";
        description = "Fast vision model identifier used for live obstacle triage.";
      };

      autoMapModel = lib.mkOption {
        type = lib.types.str;
        default = "claude-sonnet-5.5";
        description = "Reasoning vision model identifier used for BEV semantic auto-mapping.";
      };

      triageEnable = lib.mkOption {
        type = lib.types.bool;
        default = true;
        description = "Initial live obstacle triage toggle when stateFile does not exist yet.";
      };

      stateFile = lib.mkOption {
        type = lib.types.str;
        default = "/userdata/libremotion-ai.json";
        description = "Persistent JSON file storing AI triage toggle and recent triage event metadata.";
      };

      eventsDir = lib.mkOption {
        type = lib.types.str;
        default = "/userdata/ai-events";
        description = "Directory storing annotated obstacle triage snapshot PNGs.";
      };
    };
  };

  config = lib.mkIf cfg.enable {
    system.stateVersion = "26.11";
    networking.hostName = "yuka-mini2";

    # Appliance trimming for the 512 MiB system_a/system_b partition budget.
    nix.enable = false;
    system.switch.enable = false;
    system.disableInstallerTools = true;
    system.tools.nixos-option.enable = false;
    system.tools.nixos-rebuild.enable = false;
    system.tools.nixos-install.enable = false;
    system.tools.nixos-generate-config.enable = false;
    system.tools.nixos-enter.enable = false;
    system.tools.nixos-version.enable = false;
    system.etc.overlay.enable = false;
    system.build.etcActivationCommands = lib.mkForce ''
      echo "setting up /etc..."
      etc_src="${config.system.build.etc}/etc"
      ${pkgs.coreutils}/bin/ln -sfn "$etc_src" /etc/static.tmp
      ${pkgs.coreutils}/bin/mv -fT /etc/static.tmp /etc/static

      ${pkgs.findutils}/bin/find "$etc_src" \( -type l -o -type f \) -print0 | while IFS= read -r -d "" entry; do
        rel="''${entry#"$etc_src"/}"
        case "$rel" in
          *.mode|*.uid|*.gid) continue ;;
        esac

        target="/etc/$rel"
        parent="$(${pkgs.coreutils}/bin/dirname "$target")"
        ${pkgs.coreutils}/bin/mkdir -p "$parent"

        if [ -e "$entry.mode" ]; then
          mode="$(${pkgs.coreutils}/bin/cat "$entry.mode")"
          if [ "$mode" = "direct-symlink" ]; then
            link_target="$(${pkgs.coreutils}/bin/readlink "/etc/static/$rel")"
            ${pkgs.coreutils}/bin/ln -sfn "$link_target" "$target.tmp"
            ${pkgs.coreutils}/bin/mv -fT "$target.tmp" "$target"
          else
            uid="$(${pkgs.coreutils}/bin/cat "$entry.uid")"
            gid="$(${pkgs.coreutils}/bin/cat "$entry.gid")"
            uid="''${uid#+}"
            gid="''${gid#+}"
            ${pkgs.coreutils}/bin/cp -Lf "/etc/static/$rel" "$target.tmp"
            ${pkgs.coreutils}/bin/chown "$uid:$gid" "$target.tmp"
            ${pkgs.coreutils}/bin/chmod "$mode" "$target.tmp"
            ${pkgs.coreutils}/bin/mv -fT "$target.tmp" "$target"
          fi
        elif [ -L "$entry" ]; then
          ${pkgs.coreutils}/bin/ln -sfn "/etc/static/$rel" "$target.tmp"
          ${pkgs.coreutils}/bin/mv -fT "$target.tmp" "$target"
        fi
      done

      ${pkgs.coreutils}/bin/touch /etc/NIXOS
    '';
    system.activationScripts.binsh = lib.mkForce "";
    system.activationScripts.usrbinenv = lib.mkForce "";

    documentation.enable = false;
    documentation.man.enable = false;
    documentation.info.enable = false;
    documentation.doc.enable = false;
    documentation.nixos.enable = false;

    programs.command-not-found.enable = false;
    programs.bash.completion.enable = false;
    programs.nano.enable = false;
    programs.less.enable = false;

    security.polkit.enable = false;
    security.sudo.enable = false;
    security.pam.services.su.forwardXAuth = lib.mkForce false;
    security.pam.services.login.lastlog.enable = lib.mkForce false;
    systemd.package = lib.mkIf (cfg.systemdPackage != null) cfg.systemdPackage;
    systemd.oomd.enable = false;
    systemd.services.systemd-importd.enable = false;
    security.apparmor.enable = false;
    security.auditd.enable = false;
    security.wrappers = lib.mkForce { };

    services.udisks2.enable = false;
    services.dbus.implementation = "broker";
    services.dbus.dbusPackage = pkgs.dbus;
    services.lvm.enable = false;
    services.nscd.enable = false;
    system.nssModules = lib.mkForce [ ];
    systemd.sysusers.enable = true;
    services.logrotate.enable = false;
    systemd.coredump.enable = false;
    boot.enableContainers = false;
    boot.bcache.enable = false;
    boot.supportedFilesystems = lib.mkForce [ "ext4" ];
    console.enable = false;

    # Use built-in C.UTF-8 without building custom glibc-locales under QEMU.
    i18n.defaultLocale = "C.UTF-8";
    i18n.supportedLocales = [ "C.UTF-8/UTF-8" ];
    i18n.glibcLocales = pkgs.emptyDirectory;

    # Skip the ~14 MiB PCI/USB/OUI hardware database on a fixed appliance.
    environment.etc."udev/hwdb.bin".source = lib.mkForce (pkgs.writeText "empty-hwdb.bin" "");

    xdg.sounds.enable = false;
    xdg.icons.enable = false;
    xdg.mime.enable = false;
    fonts.fontconfig.enable = false;

    hardware.enableAllFirmware = false;
    hardware.enableRedistributableFirmware = false;
    hardware.firmware = [ pkgs.wireless-regdb ];
    hardware.firmwareCompression = "none";
    hardware.bluetooth.enable = cfg.enableBluetooth;

    # Direct ext4 boot via U-Boot FIT (kernel + DTB in boot_a/boot_b, no initrd).
    boot.loader.grub.enable = false;
    boot.initrd.enable = false;
    boot.kernel.enable = false;
    boot.tmp.useTmpfs = true;
    boot.tmp.tmpfsSize = "64M";

    system.systemBuilderCommands =
      lib.optionalString (moduleTree != null) ''
        ln -s ${moduleTree} $out/kernel-modules
      ''
      + ''
        ln -s ${config.hardware.firmware}/lib/firmware $out/firmware
        ln -s ${preInitScript} $out/libremotion-init
        ln -s ${pkgs.coreutils}/bin/env $out/usrbin-env
      '';

    services.journald.settings.Journal = {
      Storage = "volatile";
      RuntimeMaxUse = "16M";
    };

    systemd.settings.Manager = {
      RuntimeWatchdogSec = "15s";
      RebootWatchdogSec = "30s";
    };

    # Partition layout matching firmware/extracted/bsp/gpt.conf.
    # Vendor /app and /usr/hobot partitions are intentionally NOT mounted by default.
    fileSystems."/" = {
      device = cfg.rootDevice;
      fsType = "ext4";
      options = [ "ro" ];
      noCheck = true;
    };

    fileSystems."/var" = {
      device = "tmpfs";
      fsType = "tmpfs";
      options = [
        "mode=0755"
        "nosuid"
        "nodev"
        "size=64M"
      ];
    };

    fileSystems."/userdata" = {
      device = "/dev/mmcblk0p24";
      fsType = "ext4";
      options = [
        "rw"
        "nofail"
        "noatime"
      ];
    };

    fileSystems."/usr/config" = {
      device = "/dev/mmcblk0p19";
      fsType = "ext4";
      options = [
        "rw"
        "nofail"
        "noatime"
      ];
    };

    fileSystems."/usr/colmap_data" = {
      device = "/dev/mmcblk0p22";
      fsType = "ext4";
      options = [
        "rw"
        "nofail"
        "noatime"
      ];
    };

    fileSystems."/usr/factory" = {
      device = "/dev/mmcblk0p18";
      fsType = "ext4";
      options = [
        "ro"
        "nofail"
        "noatime"
      ];
    };

    networking.useNetworkd = true;
    networking.usePredictableInterfaceNames = false;
    networking.useDHCP = false;
    networking.firewall.enable = false;
    networking.wireless.enable = false;

    services.resolved.settings.Resolve.MulticastDNS = false;
    systemd.network.enable = true;

    # Shadow /lib/systemd/network/99-default.link (U-Boot FIT does not pass net.ifnames=0,
    # and rtl8733bu registers both wlan0 and wlan1 on USB 1-1:1.2, racing on wlu1i2).
    systemd.network.links."99-default" = {
      matchConfig.OriginalName = "*";
      linkConfig = {
        NamePolicy = "keep kernel";
        MACAddressPolicy = "none";
      };
    };

    systemd.network.networks."10-eth0-lidar" = {
      matchConfig.Name = "eth0";
      address = [ "169.1.1.1/24" ];
      networkConfig = {
        ConfigureWithoutCarrier = true;
        LinkLocalAddressing = "no";
        MulticastDNS = false;
      };
      linkConfig.RequiredForOnline = "no";
    };

    systemd.network.networks."20-wlan0" = {
      matchConfig.Name = "wlan0";
      networkConfig = {
        DHCP = "ipv4";
        IPv6AcceptRA = false;
        MulticastDNS = false;
      };
      dhcpV4Config = {
        ClientIdentifier = "mac";
      };
    };

    systemd.services.wpa-supplicant-wlan0 = {
      description = "WPA supplicant for wlan0 using declarative NixOS Wi-Fi config, /userdata/wpa_supplicant.conf, or stock /usr/config/wifi_list.json";
      after = [
        "yuka-bsp-init.service"
        "userdata.mount"
        "usr-config.mount"
        "sops-install-secrets.service"
      ];
      wants = [ "yuka-bsp-init.service" ];
      before = [ "network-online.target" ];
      wantedBy = [ "multi-user.target" ];
      unitConfig = {
        RequiresMountsFor = [
          "/userdata"
          "/usr/config"
        ];
      };
      serviceConfig = {
        Type = "simple";
        ExecStartPre = "${lib.getExe cfg.package} wifi-config ${
          lib.optionalString (declarativeWifiJson != null) "--declarative-json ${declarativeWifiJson} "
        }--wpa-conf /userdata/wpa_supplicant.conf --wifi-list /usr/config/wifi_list.json --country ${cfg.wifiCountry} --out /run/wpa_supplicant-wlan0.conf";
        ExecStart = "${pkgs.wpa_supplicant}/sbin/wpa_supplicant -D nl80211 -i wlan0 -c /run/wpa_supplicant-wlan0.conf";
        Restart = "on-failure";
        RestartSec = "3s";
      };
    };

    systemd.services.sshd-keygen = {
      unitConfig = {
        RequiresMountsFor = [ "/userdata" ];
      };
      preStart = lib.mkBefore ''
        mkdir -p -m 0700 /userdata/etc/ssh
      '';
    };

    services.openssh = {
      enable = true;
      hostKeys = [
        {
          path = "/userdata/etc/ssh/ssh_host_ed25519_key";
          type = "ed25519";
        }
        {
          path = "/userdata/etc/ssh/ssh_host_rsa_key";
          type = "rsa";
          bits = 4096;
        }
      ];
      authorizedKeysFiles = lib.mkAfter [ "/userdata/.ssh/authorized_keys" ];
      settings = {
        UsePAM = false;
        PermitRootLogin = "prohibit-password";
        PasswordAuthentication = false;
        KbdInteractiveAuthentication = false;
        MaxStartups = "32:30:100";
        LoginGraceTime = 20;
        SetEnv = "PATH=/run/current-system/sw/bin:/run/current-system/systemd/bin:/usr/bin:/bin:/sbin";
      };
    };

    systemd.services.sshd = {
      after = [ "userdata.mount" ];
      wants = [ "userdata.mount" ];
      unitConfig = {
        RequiresMountsFor = [ "/userdata" ];
      };
      preStart = lib.mkBefore ''
        if ${pkgs.util-linuxMinimal}/bin/mountpoint -q /userdata; then
          mkdir -p /userdata/etc/ssh /userdata/.ssh
          chmod 700 /userdata/etc/ssh /userdata/.ssh
        fi
      '';
    };

    users.mutableUsers = false;
    users.users.root = {
      initialHashedPassword = "*";
      openssh.authorizedKeys.keys = cfg.authorizedKeys;
    };

    systemd.services.yuka-mount-hbre = lib.mkIf cfg.mountVendorHbre {
      description = "Optional: mount vendor hbre partition read-only at /usr/hobot";
      wantedBy = [ "local-fs.target" ];
      before = [ "yuka-bsp-init.service" ];
      unitConfig = {
        DefaultDependencies = false;
        ConditionPathExists = "/proc/cmdline";
      };
      serviceConfig = {
        Type = "oneshot";
        RemainAfterExit = true;
        ExecStart = mountHbreScript;
      };
    };

    systemd.services.yuka-bsp-init = {
      description = "Horizon X5 BSP GPIO, open-source kernel module, and Wi-Fi bring-up";
      wantedBy = [ "multi-user.target" ];
      after = [
        "systemd-udevd.service"
        "userdata.mount"
      ]
      ++ lib.optional cfg.mountVendorHbre "yuka-mount-hbre.service";
      wants = [ "userdata.mount" ];
      serviceConfig = {
        Type = "oneshot";
        RemainAfterExit = true;
        ExecStart = bspInitScript;
      };
    };

    systemd.services.libremotiond = {
      description = "libreMotion pure-source robot mower daemon";
      wantedBy = [ "multi-user.target" ];
      after = [
        "network.target"
        "yuka-bsp-init.service"
        "usr-config.mount"
        "usr-colmap_data.mount"
      ]
      ++ lib.optional (
        cfg.mammotionCompat.enable || cfg.ai.enable || lib.hasPrefix "/userdata" cfg.dataDir
      ) "userdata.mount"
      ++ lib.optional cfg.ai.enable "sops-install-secrets.service";
      wants = [ "yuka-bsp-init.service" ];
      unitConfig = {
        RequiresMountsFor = [
          "/usr/config"
          "/usr/colmap_data"
          "/usr/factory"
        ]
        ++ lib.optional (
          cfg.mammotionCompat.enable || cfg.ai.enable || lib.hasPrefix "/userdata" cfg.dataDir
        ) "/userdata";
      };
      environment.LIBREMOTION_ALLOW_SYSTEM_REBOOT = "1";
      serviceConfig = {
        Type = "simple";
        ExecStart = lib.concatStringsSep " " (
          [
            (lib.getExe cfg.package)
            "--data-dir"
            cfg.dataDir
            "--map-dir"
            cfg.mapDir
            "--nav-dir"
            cfg.navConfigDir
            "--bind"
            cfg.httpListen
            "--esphome-bind"
            cfg.esphomeListen
            "--backend"
            cfg.backend
            "--model"
            cfg.model
          ]
          ++ lib.optionals cfg.mammotionCompat.enable [
            "--mammotion-compat"
            "--mammotion-state"
            cfg.mammotionCompat.stateFile
            "--mammotion-creds"
            cfg.mammotionCompat.credsPath
            "--mammotion-mqtt-cfg"
            cfg.mammotionCompat.mqttConfigPath
            "--mammotion-soc-uid"
            cfg.mammotionCompat.socUidPath
            "--mammotion-ble-rsa-key"
            cfg.mammotionCompat.bleRsaKeyPath
            "--mammotion-default-cloud"
            (if cfg.mammotionCompat.cloudEnable then "true" else "false")
            "--mammotion-default-ble"
            (if cfg.mammotionCompat.bleEnable then "true" else "false")
          ]
          ++ lib.optionals cfg.ai.enable (
            [
              "--ai-enable"
              "--ai-base-url"
              cfg.ai.baseUrl
              "--ai-triage-model"
              cfg.ai.triageModel
              "--ai-automap-model"
              cfg.ai.autoMapModel
              "--ai-state"
              cfg.ai.stateFile
              "--ai-events-dir"
              cfg.ai.eventsDir
              "--ai-default-triage"
              (if cfg.ai.triageEnable then "true" else "false")
            ]
            ++ lib.optionals (cfg.ai.apiKeyFile != null) [
              "--ai-key-file"
              cfg.ai.apiKeyFile
            ]
          )
        );
        Restart = "on-failure";
        RestartSec = "5s";
      };
    };

    systemd.services.yuka-flight-recorder = lib.mkIf cfg.failsafe.enable {
      description = "Persist boot journald stream, pstore panic dumps, and optional netconsole on /userdata";
      wantedBy = [ "multi-user.target" ];
      after = [
        "local-fs.target"
        "userdata.mount"
      ];
      wants = [ "userdata.mount" ];
      before = [
        "yuka-bsp-init.service"
        "sshd.service"
        "libremotiond.service"
      ];
      serviceConfig = {
        Type = "simple";
        Restart = "on-failure";
        RestartSec = "2s";
        ExecStart = flightRecorderScript;
      };
    };

    systemd.services.yuka-boot-healthcheck = lib.mkIf cfg.failsafe.enable {
      description = "Headless no-UART A/B trial boot health check and automatic rollback failsafe";
      wantedBy = [ "multi-user.target" ];
      after = [
        "local-fs.target"
        "userdata.mount"
        "yuka-flight-recorder.service"
      ];
      wants = [
        "userdata.mount"
        "yuka-flight-recorder.service"
      ];
      unitConfig = {
        FailureAction = "reboot-force";
      };
      serviceConfig = {
        Type = "simple";
        ExecStart = bootHealthcheckScript;
      };
    };

    systemd.services.yuka-runtime-guardian = lib.mkIf cfg.failsafe.enable {
      description = "Always-on RescueParty boot-streak rollback, local control-plane watchdog, and RTL8733BU Wi-Fi self-healer";
      wantedBy = [ "multi-user.target" ];
      after = [
        "local-fs.target"
        "userdata.mount"
        "yuka-flight-recorder.service"
        "yuka-bsp-init.service"
      ];
      wants = [
        "userdata.mount"
        "yuka-flight-recorder.service"
        "yuka-bsp-init.service"
      ];
      serviceConfig = {
        Type = "simple";
        Restart = "always";
        RestartSec = "5s";
        ExecStart = runtimeGuardianScript;
      };
    };

    environment.extraInit = ''
      export PATH="/run/current-system/sw/bin:/run/current-system/systemd/bin:$PATH"
    '';

    environment.defaultPackages = lib.mkForce [ ];
    environment.systemPackages = lib.mkForce [
      pkgs.bash
      pkgs.coreutils
      pkgs.findutils
      pkgs.gnugrep
      pkgs.gnused
      pkgs.iproute2
      pkgs.nettools
      pkgs.procps
      pkgs.gzip
      pkgs.kmod
      pkgs.util-linuxMinimal
      pkgs.e2fsprogs
      pkgs.openssh
      cfg.package
    ];

    # Enable serial console matching stock kernel cmdline (ttyS0,115200n8).
    systemd.services."serial-getty@ttyS0".enable = true;

    # Prevent systemd from trying to load absent NixOS-default modules, and defer rtk_btusb
    # until yuka-bsp-init runs after /userdata mounts (avoiding the 60s sysfs firmware timeout).
    boot.kernelModules = lib.mkForce [ ];
    boot.blacklistedKernelModules = [ "rtk_btusb" ];
    boot.extraModprobeConfig = "options 8733bu rtw_power_mgnt=0 rtw_ips_mode=0 rtw_enusbss=0";
  };
}
