#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -lt 1 ] || [ "$#" -gt 2 ]; then
  echo "usage: $0 <bundle-dir> [mower-ip]" >&2
  exit 2
fi

BUNDLE_DIR="${1%/}"
MOWER_IP="${2:-172.16.1.122}"
BOOT_FIT="$BUNDLE_DIR/boot.fit"
SYSTEM_IMG="$BUNDLE_DIR/system.img"
SHA_FILE="$BUNDLE_DIR/SHA256SUMS"
MAX_BOOT_BYTES=134217728   # 128 MiB (boot_a, mmcblk0p10)
MAX_SYS_BYTES=536870912    # 512 MiB (system_a, mmcblk0p12)

SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=5 -o StrictHostKeyChecking=accept-new)
STAGING="/userdata/libremotion-staging"

sha256_file() {
  if command -v sha256sum >/dev/null 2>&1; then
    sha256sum "$1" | cut -d' ' -f1
  else
    shasum -a 256 "$1" | cut -d' ' -f1
  fi
}

file_size() {
  python3 -c 'import os, sys; print(os.path.getsize(sys.argv[1]))' "$1"
}

patch_misc_trial_a() {
  local in_path="$1"
  local out_path="$2"
  python3 - "$in_path" "$out_path" <<'PY'
import struct, sys, zlib

in_path, out_path = sys.argv[1], sys.argv[2]
raw = bytearray(open(in_path, "rb").read())
if len(raw) < 0x0C30:
    raise SystemExit(f"misc image too short: {len(raw)} < {0x0C30}")

BCB_OFF = 0x0800
BCB_MAGIC = 0x42414342  # "BCAB" LE
HOBOT_OFF = 0x0C00

bcb = bytearray(raw[BCB_OFF:BCB_OFF + 32])
magic = struct.unpack_from("<I", bcb, 4)[0]
if magic != BCB_MAGIC:
    raise SystemExit(f"invalid BCB magic 0x{magic:08x} (expected 0x{BCB_MAGIC:08x})")
stored_crc = struct.unpack_from("<I", bcb, 28)[0]
calc_crc = zlib.crc32(bcb[:28]) & 0xFFFFFFFF
if stored_crc != calc_crc:
    raise SystemExit(f"BCB CRC32 mismatch: stored=0x{stored_crc:08x} calc=0x{calc_crc:08x}")

# Require slot_b to be a usable fallback (successful_boot=true, tries_remaining >= 1).
b_meta0, b_meta1 = bcb[14], bcb[15]
b_tries = (b_meta0 >> 4) & 0x07
b_succ = (b_meta0 & 0x80) != 0
if not b_succ or b_tries < 1:
    raise SystemExit(f"refusing flash: slot_b fallback not healthy (successful_boot={b_succ}, tries_remaining={b_tries})")

# Schedule slot_a trial boot: priority=15, tries_remaining=3, successful_boot=false, verity_corrupted=false.
bcb[0:4] = b"a\x00\x00\x00"
bcb[12] = 15 | (3 << 4)
bcb[13] = 0x00

# Keep slot_b at priority=14 while preserving successful_boot and tries_remaining >= 1.
bcb[14] = 14 | (max(1, b_tries) << 4) | 0x80
bcb[15] = b_meta1 & ~0x01

struct.pack_into("<I", bcb, 28, zlib.crc32(bcb[:28]) & 0xFFFFFFFF)
raw[BCB_OFF:BCB_OFF + 32] = bcb

# Update Hobot expected_slot block (0x0C00..0x0C30) with expected_slot=0 (slot_a).
hb = bytearray(raw[HOBOT_OFF:HOBOT_OFF + 48])
hb_stored = struct.unpack_from("<I", hb, 44)[0]
hb_calc = zlib.crc32(hb[:44]) & 0xFFFFFFFF
if hb_stored == hb_calc:
    struct.pack_into("<I", hb, 4, 0)
else:
    hb = bytearray(48)
    struct.pack_into("<II", hb, 0, 0, 0)
struct.pack_into("<I", hb, 44, zlib.crc32(hb[:44]) & 0xFFFFFFFF)
raw[HOBOT_OFF:HOBOT_OFF + 48] = hb

open(out_path, "wb").write(raw)
print(f"patched trial-a BCB: crc32=0x{struct.unpack_from('<I', bcb, 28)[0]:08x} slot_a=0x{bcb[12]:02x} slot_b=0x{bcb[14]:02x}")
PY
}

# 1. Validate local bundle artifacts and SHA256SUMS.
for req in "$BOOT_FIT" "$SYSTEM_IMG" "$SHA_FILE"; do
  if [ ! -s "$req" ]; then
    echo "error: missing or empty $req" >&2
    exit 1
  fi
done

BOOT_BYTES="$(file_size "$BOOT_FIT")"
SYS_BYTES="$(file_size "$SYSTEM_IMG")"
if [ "$BOOT_BYTES" -gt "$MAX_BOOT_BYTES" ]; then
  echo "error: boot.fit size $BOOT_BYTES exceeds $MAX_BOOT_BYTES" >&2
  exit 1
fi
if [ "$SYS_BYTES" -gt "$MAX_SYS_BYTES" ]; then
  echo "error: system.img size $SYS_BYTES exceeds $MAX_SYS_BYTES" >&2
  exit 1
fi

BOOT_SHA="$(sha256_file "$BOOT_FIT")"
SYS_SHA="$(sha256_file "$SYSTEM_IMG")"

grep -q "^${BOOT_SHA}  .*boot\.fit$" "$SHA_FILE" || {
  echo "error: boot.fit SHA-256 $BOOT_SHA does not match $SHA_FILE" >&2
  exit 1
}
grep -q "^${SYS_SHA}  .*system\.img$" "$SHA_FILE" || {
  echo "error: system.img SHA-256 $SYS_SHA does not match $SHA_FILE" >&2
  exit 1
}

echo "bundle ok: boot.fit=${BOOT_BYTES}B (${BOOT_SHA}), system.img=${SYS_BYTES}B (${SYS_SHA})"

TMPDIR_LOCAL="$(mktemp -d)"
trap 'rm -rf -- "$TMPDIR_LOCAL"' EXIT

# 2. Detect whether the mower is currently on LibreMotion slot_a (SSH 22) or stock slot_b (SSH 2222).
MODE=""
if ssh "${SSH_OPTS[@]}" -p 22 "root@${MOWER_IP}" 'true' >/dev/null 2>&1; then
  MODE="slot_a"
elif ssh "${SSH_OPTS[@]}" -p 2222 "root@${MOWER_IP}" 'true' >/dev/null 2>&1; then
  MODE="slot_b"
else
  echo "error: mower ${MOWER_IP} unreachable on both SSH port 22 (slot_a) and 2222 (slot_b)" >&2
  exit 1
fi
echo "detected active mower slot: ${MODE}"

upload_and_verify() {
  local port="$1"
  echo "uploading boot.fit, system.img, SHA256SUMS to ${MOWER_IP}:${port}:${STAGING}..."
  ssh "${SSH_OPTS[@]}" -p "$port" "root@${MOWER_IP}" "mkdir -p '$STAGING'"
  ssh "${SSH_OPTS[@]}" -p "$port" "root@${MOWER_IP}" "cat > '$STAGING/boot.fit'" < "$BOOT_FIT"
  ssh "${SSH_OPTS[@]}" -p "$port" "root@${MOWER_IP}" "cat > '$STAGING/system.img'" < "$SYSTEM_IMG"
  ssh "${SSH_OPTS[@]}" -p "$port" "root@${MOWER_IP}" "cat > '$STAGING/SHA256SUMS'" < "$SHA_FILE"
  ssh "${SSH_OPTS[@]}" -p "$port" "root@${MOWER_IP}" "set -eu
    set -- \$(sha256sum '$STAGING/boot.fit'); test \"\$1\" = '$BOOT_SHA'
    set -- \$(sha256sum '$STAGING/system.img'); test \"\$1\" = '$SYS_SHA'
    sync
    echo 'staging SHA-256 verified'"
}

wait_for_port() {
  local port="$1"
  local max_sec="$2"
  local start
  start="$(date +%s)"
  while true; do
    if ssh "${SSH_OPTS[@]}" -p "$port" "root@${MOWER_IP}" 'true' >/dev/null 2>&1; then
      return 0
    fi
    if [ $(( $(date +%s) - start )) -ge "$max_sec" ]; then
      return 1
    fi
    sleep 5
  done
}

# 3. If currently on slot_a, verify safety + slot_b fallback, stage images, and bounce into slot_b.
if [ "$MODE" = "slot_a" ]; then
  curl -sfS -X POST -H 'Content-Type: application/json' -d '{"action":"stop"}' "http://${MOWER_IP}:8080/api/control" >/dev/null || true
  STATE_JSON="$(curl -sfS "http://${MOWER_IP}:8080/api/state")"
  python3 - "$STATE_JSON" <<'PY'
import json, sys
s = json.loads(sys.argv[1])
if s.get("mowing_active") or s.get("settings", {}).get("blades_armed"):
    raise SystemExit(f"refusing flash while active: mowing_active={s.get('mowing_active')} blades_armed={s.get('settings', {}).get('blades_armed')}")
print("mower safety check ok: mowing_active=false blades_armed=false")
PY

  ssh "${SSH_OPTS[@]}" -p 22 "root@${MOWER_IP}" 'set -eu
    test -x /userdata/device_messaging_bridge
    test -s /userdata/.ssh/authorized_keys
    SLOT_ST="$(libremotiond slot status --device /dev/mmcblk0p4)"
    echo "$SLOT_ST"
    echo "$SLOT_ST" | grep -q "slot_b:.*successful_boot=true"
    test "$(blockdev --getsize64 /dev/mmcblk0p10)" -ge '"$BOOT_BYTES"'
    test "$(blockdev --getsize64 /dev/mmcblk0p12)" -ge '"$SYS_BYTES"'
  '

  upload_and_verify 22

  ssh "${SSH_OPTS[@]}" -p 22 "root@${MOWER_IP}" 'dd if=/dev/mmcblk0p4 bs=4096 count=1 2>/dev/null' > "$TMPDIR_LOCAL/misc-orig.bin"
  patch_misc_trial_a "$TMPDIR_LOCAL/misc-orig.bin" "$TMPDIR_LOCAL/misc-trial-a.bin"
  ssh "${SSH_OPTS[@]}" -p 22 "root@${MOWER_IP}" "cat > '$STAGING/misc-trial-a.bin'" < "$TMPDIR_LOCAL/misc-trial-a.bin"

  echo "switching to fallback slot_b (port 2222) so boot_a/system_a can be written unmounted..."
  ssh "${SSH_OPTS[@]}" -p 22 "root@${MOWER_IP}" 'set -eu
    libremotiond slot rollback --device /dev/mmcblk0p4
    libremotiond slot status --device /dev/mmcblk0p4
    sync
    nohup sh -c "sleep 1; systemctl --force --force reboot" >/dev/null 2>&1 &
  '
  sleep 10
  wait_for_port 2222 150 || {
    echo "error: timed out waiting for stock slot_b on port 2222" >&2
    exit 1
  }
  echo "stock slot_b is online on port 2222"
else
  upload_and_verify 2222
  ssh "${SSH_OPTS[@]}" -p 2222 "root@${MOWER_IP}" 'dd if=/dev/mmcblk0p4 bs=4096 count=1 2>/dev/null' > "$TMPDIR_LOCAL/misc-orig.bin"
  patch_misc_trial_a "$TMPDIR_LOCAL/misc-orig.bin" "$TMPDIR_LOCAL/misc-trial-a.bin"
  ssh "${SSH_OPTS[@]}" -p 2222 "root@${MOWER_IP}" "cat > '$STAGING/misc-trial-a.bin'" < "$TMPDIR_LOCAL/misc-trial-a.bin"
fi

# 4. On stock slot_b: verify p10/p12 unmounted, flash, readback SHA-256 verify, and arm tries=3 trial boot.
ssh "${SSH_OPTS[@]}" -p 2222 "root@${MOWER_IP}" "set -eu
  if grep -qE '^/dev/mmcblk0p1[02] ' /proc/mounts; then
    echo 'error: mmcblk0p10 or mmcblk0p12 is mounted!' >&2
    exit 1
  fi
  test -s '$STAGING/boot.fit'
  test -s '$STAGING/system.img'
  test -s '$STAGING/misc-trial-a.bin'

  echo 'writing boot_a (/dev/mmcblk0p10)...'
  dd if='$STAGING/boot.fit' of=/dev/mmcblk0p10 bs=1M conv=fsync
  echo 'writing system_a (/dev/mmcblk0p12)...'
  dd if='$STAGING/system.img' of=/dev/mmcblk0p12 bs=4M conv=fsync

  echo 'verifying readback SHA-256...'
  set -- \$(head -c '$BOOT_BYTES' /dev/mmcblk0p10 | sha256sum)
  if [ \"\$1\" != '$BOOT_SHA' ]; then
    echo \"error: boot_a readback mismatch: got \$1 expected $BOOT_SHA (staying on slot_b)\" >&2
    exit 1
  fi
  set -- \$(head -c '$SYS_BYTES' /dev/mmcblk0p12 | sha256sum)
  if [ \"\$1\" != '$SYS_SHA' ]; then
    echo \"error: system_a readback mismatch: got \$1 expected $SYS_SHA (staying on slot_b)\" >&2
    exit 1
  fi
  echo 'readback SHA-256 OK for boot_a and system_a'

  echo 'writing misc-trial-a.bin (tries=3, successful_boot=false) and rebooting into slot_a...'
  dd if='$STAGING/misc-trial-a.bin' of=/dev/mmcblk0p4 bs=4096 count=1 conv=fsync
  sync
  nohup sh -c 'sleep 1; reboot -f' >/dev/null 2>&1 &
"

# 5. Wait for either new slot_a (port 22 + HTTP /api/status) or auto-rollback to slot_b (port 2222).
sleep 12
BOOTED=""
START_WAIT="$(date +%s)"
while true; do
  if ssh "${SSH_OPTS[@]}" -p 22 "root@${MOWER_IP}" 'true' >/dev/null 2>&1 && \
     curl -sfS --max-time 2 "http://${MOWER_IP}:8080/api/status" >/dev/null 2>&1; then
    BOOTED="slot_a"
    break
  fi
  if ssh "${SSH_OPTS[@]}" -p 2222 "root@${MOWER_IP}" 'true' >/dev/null 2>&1; then
    BOOTED="slot_b"
    break
  fi
  if [ $(( $(date +%s) - START_WAIT )) -ge 240 ]; then
    echo "error: timed out (240s) waiting for mower on slot_a (22) or slot_b (2222)" >&2
    exit 1
  fi
  sleep 5
done

if [ "$BOOTED" = "slot_b" ]; then
  echo "AUTO-ROLLBACK SUCCEEDED -> mower recovered to stock slot_b (port 2222)" >&2
  ssh "${SSH_OPTS[@]}" -p 2222 "root@${MOWER_IP}" 'cat /userdata/libremotion-last-failure.log 2>/dev/null || true' >&2
  exit 1
fi

echo "slot_a booted and responding on HTTP :8080 and SSH :22; waiting for auto-confirm soak..."
SOAK_START="$(date +%s)"
while true; do
  if ssh "${SSH_OPTS[@]}" -p 22 "root@${MOWER_IP}" 'libremotiond slot is-confirmed --device /dev/mmcblk0p4' >/dev/null 2>&1; then
    echo "slot_a confirmed good!"
    break
  fi
  if ssh "${SSH_OPTS[@]}" -p 2222 "root@${MOWER_IP}" 'true' >/dev/null 2>&1; then
    echo "AUTO-ROLLBACK SUCCEEDED -> mower recovered to stock slot_b (port 2222)" >&2
    ssh "${SSH_OPTS[@]}" -p 2222 "root@${MOWER_IP}" 'cat /userdata/libremotion-last-failure.log 2>/dev/null || true' >&2
    exit 1
  fi
  if [ $(( $(date +%s) - SOAK_START )) -ge 260 ]; then
    echo "error: timed out (260s) waiting for slot_a confirmation" >&2
    ssh "${SSH_OPTS[@]}" -p 22 "root@${MOWER_IP}" 'libremotiond slot status --device /dev/mmcblk0p4; journalctl -u yuka-boot-healthcheck -n 30 --no-pager' >&2 || true
    exit 1
  fi
  sleep 8
done

ssh "${SSH_OPTS[@]}" -p 22 "root@${MOWER_IP}" "set -eu
  rm -rf -- '$STAGING'
  echo '=== FINAL SLOT STATUS ==='
  libremotiond slot status --device /dev/mmcblk0p4
  echo 'current-system:' \$(readlink -f /run/current-system)
"
