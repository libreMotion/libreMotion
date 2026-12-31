#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat >&2 <<EOF
usage: $0 <bundle-dir> [mower-ip] [--ssh-key <pubkey-file>]

options:
  --ssh-key <file>   Validate and install an OpenSSH public key into
                     /userdata/.ssh/authorized_keys before flashing.
  -h, --help         Show this help text.
EOF
}

POSITIONAL=()
SSH_KEY_FILE=""
while [ "$#" -gt 0 ]; do
  case "$1" in
    -h|--help)
      usage
      exit 0
      ;;
    --ssh-key)
      if [ "$#" -lt 2 ] || [ -z "${2:-}" ]; then
        echo "error: --ssh-key requires a public key file path" >&2
        usage
        exit 2
      fi
      SSH_KEY_FILE="$2"
      shift 2
      ;;
    --ssh-key=*)
      SSH_KEY_FILE="${1#--ssh-key=}"
      if [ -z "$SSH_KEY_FILE" ]; then
        echo "error: --ssh-key requires a non-empty public key file path" >&2
        usage
        exit 2
      fi
      shift
      ;;
    --)
      shift
      while [ "$#" -gt 0 ]; do
        POSITIONAL+=("$1")
        shift
      done
      ;;
    -*)
      echo "error: unknown option: $1" >&2
      usage
      exit 2
      ;;
    *)
      POSITIONAL+=("$1")
      shift
      ;;
  esac
done

if [ "${#POSITIONAL[@]}" -lt 1 ] || [ "${#POSITIONAL[@]}" -gt 2 ]; then
  usage
  exit 2
fi

BUNDLE_DIR="${POSITIONAL[0]%/}"
MOWER_IP="${POSITIONAL[1]:-172.16.1.122}"
MOWER_SSH_PORT="${MOWER_SSH_PORT:-22}"
BOOT_FIT="$BUNDLE_DIR/boot.fit"
SYSTEM_IMG="$BUNDLE_DIR/system.img"
SHA_FILE="$BUNDLE_DIR/SHA256SUMS"
MAX_BOOT_BYTES=134217728   # 128 MiB (boot_a p10 / boot_b p11)
MAX_SYS_BYTES=536870912    # 512 MiB (system_a p12 / system_b p13)
OPENSSH_KEY_REGEX='^(sk-)?ssh-(ed25519|rsa|dss)[[:space:]]+AAAA|^ecdsa-sha2-nistp(256|384|521)[[:space:]]+AAAA|^sk-ecdsa-sha2-nistp256@openssh\.com[[:space:]]+AAAA'

SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=5 -o StrictHostKeyChecking=accept-new -p "$MOWER_SSH_PORT")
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

image_has_ssh_pubkey() {
  local img="$1"
  if command -v debugfs >/dev/null 2>&1; then
    if debugfs -R 'cat /etc/ssh/authorized_keys.d/root' "$img" 2>/dev/null \
       | grep -Eq "$OPENSSH_KEY_REGEX"; then
      return 0
    fi
  fi
  python3 - "$img" <<'PY'
import re, sys

pat = re.compile(
    rb"(?:sk-)?(?:ssh-(?:ed25519|rsa|dss)|ecdsa-sha2-nistp(?:256|384|521))(?:@openssh\.com)?[ \t]+AAAA[A-Za-z0-9+/=]{40,}"
)
chunk_size = 4 * 1024 * 1024
overlap = 4096
tail = b""
with open(sys.argv[1], "rb") as fh:
    while True:
        chunk = fh.read(chunk_size)
        if not chunk:
            break
        buf = tail + chunk
        if pat.search(buf):
            sys.exit(0)
        tail = buf[-overlap:]
sys.exit(1)
PY
}

patch_misc_trial_slot() {
  local in_path="$1"
  local out_path="$2"
  local active_slot="$3"
  local target_slot="$4"
  python3 - "$in_path" "$out_path" "$active_slot" "$target_slot" <<'PY'
import struct, sys, zlib

in_path, out_path, active_slot, target_slot = sys.argv[1:5]
if active_slot not in ("a", "b") or target_slot not in ("a", "b") or active_slot == target_slot:
    raise SystemExit(f"invalid slot pair: active={active_slot} target={target_slot}")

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

active_idx = 0 if active_slot == "a" else 1
target_idx = 0 if target_slot == "a" else 1
a_off = 12 + active_idx * 2
t_off = 12 + target_idx * 2

# Require active slot to be a confirmed healthy fallback (successful_boot=true, tries_remaining >= 1).
a_meta0, a_meta1 = bcb[a_off], bcb[a_off + 1]
a_tries = (a_meta0 >> 4) & 0x07
a_succ = (a_meta0 & 0x80) != 0
if not a_succ or a_tries < 1:
    raise SystemExit(
        f"refusing flash: active slot_{active_slot} fallback not healthy "
        f"(successful_boot={a_succ}, tries_remaining={a_tries})"
    )

# Schedule target slot trial boot: priority=15, tries_remaining=3, successful_boot=false, verity_corrupted=false.
bcb[0:4] = target_slot.encode("ascii") + b"\x00\x00\x00"
bcb[t_off] = 15 | (3 << 4)
bcb[t_off + 1] = 0x00

# Keep active slot as standby fallback: priority=14, successful_boot=true, tries_remaining >= 2.
bcb[a_off] = 14 | (max(2, a_tries) << 4) | 0x80
bcb[a_off + 1] = a_meta1 & ~0x01

struct.pack_into("<I", bcb, 28, zlib.crc32(bcb[:28]) & 0xFFFFFFFF)
raw[BCB_OFF:BCB_OFF + 32] = bcb

# Update Hobot expected_slot block (0x0C00..0x0C30): 0 = slot_a, 1 = slot_b.
hb = bytearray(raw[HOBOT_OFF:HOBOT_OFF + 48])
hb_stored = struct.unpack_from("<I", hb, 44)[0]
hb_calc = zlib.crc32(hb[:44]) & 0xFFFFFFFF
if hb_stored == hb_calc:
    struct.pack_into("<I", hb, 4, target_idx)
else:
    hb = bytearray(48)
    struct.pack_into("<II", hb, 0, 0, target_idx)
struct.pack_into("<I", hb, 44, zlib.crc32(hb[:44]) & 0xFFFFFFFF)
raw[HOBOT_OFF:HOBOT_OFF + 48] = hb

open(out_path, "wb").write(raw)
print(
    f"patched trial-{target_slot} BCB: crc32=0x{struct.unpack_from('<I', bcb, 28)[0]:08x} "
    f"slot_a=0x{bcb[12]:02x} slot_b=0x{bcb[14]:02x} expected_slot={target_idx}"
)
PY
}

detect_remote_slot() {
  local cmdline
  cmdline="$(ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" 'cat /proc/cmdline')"
  case "$cmdline" in
    *"hobotboot.slot_suffix=_a"*) echo "a" ;;
    *"hobotboot.slot_suffix=_b"*) echo "b" ;;
    *)
      echo "error: could not detect hobotboot.slot_suffix from cmdline: $cmdline" >&2
      return 1
      ;;
  esac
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

# Validate optional --ssh-key locally before touching the mower.
VALID_SSH_KEYS="$TMPDIR_LOCAL/ssh-keys.pub"
if [ -n "$SSH_KEY_FILE" ]; then
  if [ ! -f "$SSH_KEY_FILE" ] || [ ! -s "$SSH_KEY_FILE" ]; then
    echo "error: --ssh-key file is missing or empty: $SSH_KEY_FILE" >&2
    exit 2
  fi
  grep -E "$OPENSSH_KEY_REGEX" "$SSH_KEY_FILE" > "$VALID_SSH_KEYS" || true
  if [ ! -s "$VALID_SSH_KEYS" ]; then
    echo "error: no valid OpenSSH public key line found in $SSH_KEY_FILE" >&2
    exit 2
  fi
  echo "ssh-key ok: $(wc -l < "$VALID_SSH_KEYS" | tr -d ' ') public key(s) validated from $SSH_KEY_FILE"
fi

# 2. Verify SSH connectivity and safety state (if libreMotion HTTP API is running).
if ! ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" 'true' >/dev/null 2>&1; then
  echo "error: mower ${MOWER_IP} unreachable on SSH port ${MOWER_SSH_PORT}" >&2
  exit 1
fi

if STATE_JSON="$(curl -sfS --connect-timeout 3 "http://${MOWER_IP}:8080/api/state" 2>/dev/null)"; then
  curl -sfS -X POST -H 'Content-Type: application/json' -d '{"action":"stop"}' "http://${MOWER_IP}:8080/api/control" >/dev/null || true
  python3 - "$STATE_JSON" <<'PY'
import json, sys
st = json.loads(sys.argv[1])["state"]
if st.get("mowing_active"):
    raise SystemExit("refusing flash: mower is currently mowing")
if st.get("settings", {}).get("blades_armed"):
    raise SystemExit("refusing flash: blades_armed is true")
print("mower safety check ok: mowing_active=false blades_armed=false")
PY
fi

# 2b. Install optional --ssh-key idempotently and enforce SSH lockout guard before any partition write.
if [ -s "$VALID_SSH_KEYS" ]; then
  echo "installing SSH public key(s) into /userdata/.ssh/authorized_keys..."
  ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" 'set -eu
    mkdir -p -m 0700 /userdata/.ssh
    ak=/userdata/.ssh/authorized_keys
    touch "$ak"
    chmod 0600 "$ak"
    if [ -s "$ak" ] && [ -n "$(tail -c 1 "$ak")" ]; then
      printf "\n" >> "$ak"
    fi
    added=0
    while IFS= read -r line || [ -n "$line" ]; do
      [ -n "$line" ] || continue
      if ! grep -qxF -- "$line" "$ak"; then
        printf "%s\n" "$line" >> "$ak"
        added=$((added + 1))
      fi
    done
    chmod 0600 "$ak"
    sync
    echo "authorized_keys updated (+${added} new key(s))"
  ' < "$VALID_SSH_KEYS"
fi

if ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" \
  "grep -Eq '${OPENSSH_KEY_REGEX}' /userdata/.ssh/authorized_keys 2>/dev/null"; then
  echo "ssh lockout guard ok: valid OpenSSH public key found in /userdata/.ssh/authorized_keys"
elif image_has_ssh_pubkey "$SYSTEM_IMG"; then
  echo "ssh lockout guard ok: valid OpenSSH public key found in system.img"
else
  echo "refusing flash: no SSH public key found in /userdata/.ssh/authorized_keys or system.img; pass --ssh-key ~/.ssh/id_ed25519.pub to prevent SSH lockout" >&2
  exit 1
fi

# 3. Determine active slot and inactive peer target partitions.
ACTIVE_SLOT="$(detect_remote_slot)"
if [ "$ACTIVE_SLOT" = "a" ]; then
  TARGET_SLOT="b"
  TARGET_BOOT="/dev/mmcblk0p11"
  TARGET_SYS="/dev/mmcblk0p13"
else
  TARGET_SLOT="a"
  TARGET_BOOT="/dev/mmcblk0p10"
  TARGET_SYS="/dev/mmcblk0p12"
fi
echo "dual-slot ping-pong plan: active slot_${ACTIVE_SLOT} -> target slot_${TARGET_SLOT} (${TARGET_BOOT}, ${TARGET_SYS})"

# 4. Verify active fallback health, target partitions unmounted, and partition sizes.
ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" "set -eu
  if command -v libremotiond >/dev/null 2>&1; then
    libremotiond slot status --device /dev/mmcblk0p4
    libremotiond slot is-confirmed --device /dev/mmcblk0p4 >/dev/null
  fi
  if grep -qE '^(${TARGET_BOOT}|${TARGET_SYS}) ' /proc/mounts; then
    echo 'error: target partition ${TARGET_BOOT} or ${TARGET_SYS} is mounted!' >&2
    exit 1
  fi
  test \"\$(blockdev --getsize64 '${TARGET_BOOT}')\" -ge '${BOOT_BYTES}'
  test \"\$(blockdev --getsize64 '${TARGET_SYS}')\" -ge '${SYS_BYTES}'
  echo 'target partition checks ok'"

# 5. Pull current misc, patch trial target slot, upload images to /userdata staging, and verify SHA-256.
ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" 'dd if=/dev/mmcblk0p4 bs=4096 count=1 2>/dev/null' > "$TMPDIR_LOCAL/misc-orig.bin"
patch_misc_trial_slot "$TMPDIR_LOCAL/misc-orig.bin" "$TMPDIR_LOCAL/misc-trial.bin" "$ACTIVE_SLOT" "$TARGET_SLOT"

echo "uploading boot.fit, system.img, SHA256SUMS, misc-trial.bin to ${MOWER_IP}:${MOWER_SSH_PORT}:${STAGING}..."
ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" "mkdir -p '$STAGING'"
ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" "cat > '$STAGING/boot.fit'" < "$BOOT_FIT"
ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" "cat > '$STAGING/system.img'" < "$SYSTEM_IMG"
ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" "cat > '$STAGING/SHA256SUMS'" < "$SHA_FILE"
ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" "cat > '$STAGING/misc-trial.bin'" < "$TMPDIR_LOCAL/misc-trial.bin"

ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" "set -eu
  set -- \$(sha256sum '$STAGING/boot.fit'); test \"\$1\" = '$BOOT_SHA'
  set -- \$(sha256sum '$STAGING/system.img'); test \"\$1\" = '$SYS_SHA'
  sync
  echo 'staging SHA-256 verified'"

# 6. Unlock only inactive target partitions, write images, re-lock, and verify readback SHA-256.
ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" "set -eu
  if grep -qE '^(${TARGET_BOOT}|${TARGET_SYS}) ' /proc/mounts; then
    echo 'error: target partition ${TARGET_BOOT} or ${TARGET_SYS} became mounted!' >&2
    exit 1
  fi
  trap 'blockdev --setro \"${TARGET_BOOT}\" \"${TARGET_SYS}\" 2>/dev/null || true' EXIT
  blockdev --setrw '${TARGET_BOOT}' '${TARGET_SYS}'
  echo 'writing boot_${TARGET_SLOT} (${TARGET_BOOT})...'
  dd if='$STAGING/boot.fit' of='${TARGET_BOOT}' bs=1M conv=fsync
  echo 'writing system_${TARGET_SLOT} (${TARGET_SYS})...'
  dd if='$STAGING/system.img' of='${TARGET_SYS}' bs=4M conv=fsync
  blockdev --setro '${TARGET_BOOT}' '${TARGET_SYS}'
  echo 'verifying readback SHA-256...'
  set -- \$(head -c '${BOOT_BYTES}' '${TARGET_BOOT}' | sha256sum)
  if [ \"\$1\" != '${BOOT_SHA}' ]; then
    echo \"error: boot_${TARGET_SLOT} readback mismatch: got \$1 expected ${BOOT_SHA} (staying on slot_${ACTIVE_SLOT})\" >&2
    rm -rf -- '$STAGING'
    exit 1
  fi
  set -- \$(head -c '${SYS_BYTES}' '${TARGET_SYS}' | sha256sum)
  if [ \"\$1\" != '${SYS_SHA}' ]; then
    echo \"error: system_${TARGET_SLOT} readback mismatch: got \$1 expected ${SYS_SHA} (staying on slot_${ACTIVE_SLOT})\" >&2
    rm -rf -- '$STAGING'
    exit 1
  fi
  echo 'readback SHA-256 OK for boot_${TARGET_SLOT} and system_${TARGET_SLOT}'
  echo 'writing misc-trial.bin (target=slot_${TARGET_SLOT}, tries=3, successful_boot=false) and rebooting...'
  dd if='$STAGING/misc-trial.bin' of=/dev/mmcblk0p4 bs=4096 count=1 conv=fsync
  rm -rf -- '$STAGING'
  sync
  (sleep 1; reboot) >/dev/null 2>&1 &"

# 7. Wait for target slot (or automatic rollback back to active fallback slot).
sleep 8
START="$(date +%s)"
BOOTED=""
while true; do
  if ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" 'true' >/dev/null 2>&1 \
     && curl -sfS --connect-timeout 2 "http://${MOWER_IP}:8080/api/status" >/dev/null 2>&1; then
    CUR_SLOT="$(detect_remote_slot)"
    if [ "$CUR_SLOT" = "$TARGET_SLOT" ]; then
      BOOTED="target"
      break
    elif [ "$CUR_SLOT" = "$ACTIVE_SLOT" ]; then
      BOOTED="rollback"
      break
    fi
  fi
  if [ $(( $(date +%s) - START )) -ge 240 ]; then
    echo "error: timed out (240s) waiting for mower on SSH ${MOWER_SSH_PORT} and HTTP :8080" >&2
    exit 1
  fi
  sleep 5
done

if [ "$BOOTED" = "rollback" ]; then
  echo "AUTO-ROLLBACK SUCCEEDED -> mower recovered to fallback slot_${ACTIVE_SLOT}" >&2
  ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" 'cat /userdata/libremotion-last-failure.log 2>/dev/null || true' >&2
  exit 1
fi

# 8. Wait for auto-confirm soak so the new slot reaches successful_boot=true.
echo "slot_${TARGET_SLOT} booted and responding on HTTP :8080 and SSH :${MOWER_SSH_PORT}; waiting for auto-confirm soak..."
SOAK_START="$(date +%s)"
while true; do
  if ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" 'true' >/dev/null 2>&1; then
    CUR_SLOT="$(detect_remote_slot)"
    if [ "$CUR_SLOT" = "$ACTIVE_SLOT" ]; then
      echo "AUTO-ROLLBACK SUCCEEDED -> mower recovered to fallback slot_${ACTIVE_SLOT}" >&2
      ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" 'cat /userdata/libremotion-last-failure.log 2>/dev/null || true' >&2
      exit 1
    fi
    if [ "$CUR_SLOT" = "$TARGET_SLOT" ] \
       && ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" 'libremotiond slot is-confirmed --device /dev/mmcblk0p4' >/dev/null 2>&1; then
      echo "slot_${TARGET_SLOT} confirmed good!"
      break
    fi
  fi
  if [ $(( $(date +%s) - SOAK_START )) -ge 240 ]; then
    echo "error: timed out (240s) waiting for slot_${TARGET_SLOT} confirmation" >&2
    ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" 'libremotiond slot status --device /dev/mmcblk0p4; journalctl -u yuka-boot-healthcheck -n 30 --no-pager' >&2 || true
    exit 1
  fi
  sleep 5
done

echo "=== FINAL SLOT STATUS ==="
ssh "${SSH_OPTS[@]}" "root@${MOWER_IP}" '
  libremotiond slot status --device /dev/mmcblk0p4
  echo "cmdline: $(cat /proc/cmdline)"
  echo "current-system: $(readlink -f /run/current-system || true)"'
