{
  lib,
  stdenv,
  closureInfo,
  e2fsprogs,
  coreutils,
  toplevel,
  maxSizeBytes ? 536870912,
  volumeLabel ? "system_lm",
}:

let
  rootClosure = closureInfo { rootPaths = [ toplevel ]; };
in
stdenv.mkDerivation {
  pname = "yuka-mini2-system-img";
  version = "0.1.0";

  dontUnpack = true;
  nativeBuildInputs = [
    e2fsprogs
    coreutils
  ];

  buildPhase = ''
    runHook preBuild

    mkdir -p rootfs/nix/store
    mkdir -p \
      rootfs/bin \
      rootfs/sbin \
      rootfs/lib \
      rootfs/proc \
      rootfs/sys \
      rootfs/dev \
      rootfs/run \
      rootfs/tmp \
      rootfs/var \
      rootfs/etc \
      rootfs/usr/bin \
      rootfs/usr/hobot \
      rootfs/usr/config \
      rootfs/usr/colmap_data \
      rootfs/usr/factory \
      rootfs/userdata \
      rootfs/root

    chmod 1777 rootfs/tmp
    chmod 700 rootfs/root
    chmod 1775 rootfs/nix/store

    while IFS= read -r store_path; do
      cp -a "$store_path" "rootfs$store_path"
    done < "${rootClosure}/store-paths"

    if [ ! -x "rootfs${toplevel}/libremotion-init" ] || [ ! -x "rootfs${toplevel}/usrbin-env" ]; then
      echo "ERROR: libremotion-init or usrbin-env missing in toplevel closure" >&2
      exit 1
    fi
    ln -s "${toplevel}/init" rootfs/sbin/stage2-init
    ln -s "${toplevel}/libremotion-init" rootfs/sbin/init
    if [ -e "rootfs${toplevel}/sw/bin/sh" ]; then
      ln -s "${toplevel}/sw/bin/sh" rootfs/bin/sh
    else
      sh_bin="$(find rootfs/nix/store -maxdepth 3 -path '*/bash-*/bin/sh' | head -n 1)"
      if [ -z "$sh_bin" ]; then
        echo "ERROR: could not locate /bin/sh target inside rootfs closure" >&2
        exit 1
      fi
      ln -s "''${sh_bin#rootfs}" rootfs/bin/sh
    fi
    ln -s "$(readlink rootfs/bin/sh)" rootfs/usr/bin/sh
    ln -s "${toplevel}/usrbin-env" rootfs/usr/bin/env

    if [ -e "rootfs${toplevel}/firmware" ]; then
      ln -s "${toplevel}/firmware" rootfs/lib/firmware
    fi
    if [ ! -f "rootfs/lib/firmware/regulatory.db" ] || [ ! -f "rootfs/lib/firmware/regulatory.db.p7s" ]; then
      echo "ERROR: uncompressed /lib/firmware/regulatory.db(.p7s) missing in rootfs" >&2
      exit 1
    fi

    # Also expose a static /nix/var/nix stub for tools that expect it to exist.
    mkdir -p rootfs/nix/var/nix

    # Build a sparse max-size read-only ext4 (^has_journal, -m 0) to measure real
    # allocated blocks (immune to ZFS compression on the builder), then rebuild tightly
    # so flex_bg does not leave an empty middle block group that defeats resize2fs -M.
    file_count="$(find rootfs | wc -l)"
    inode_count="$((file_count + 1024))"
    max_mb="$((${toString maxSizeBytes} / (1024 * 1024)))"

    echo "file_count=$file_count inode_count=$inode_count max_mb=$max_mb"
    mkfs.ext4 \
      -d rootfs \
      -L "${volumeLabel}" \
      -b 4096 \
      -N "$inode_count" \
      -m 0 \
      -O '^has_journal' \
      -E lazy_itable_init=0,lazy_journal_init=0 \
      system.img \
      "''${max_mb}M"

    total_blocks="$(dumpe2fs -h system.img 2>/dev/null | sed -n 's/^Block count:[[:space:]]*//p')"
    free_blocks="$(dumpe2fs -h system.img 2>/dev/null | sed -n 's/^Free blocks:[[:space:]]*//p')"
    used_blocks="$((total_blocks - free_blocks))"
    target_blocks="$((used_blocks + (used_blocks * 3) / 100 + 2048))"
    align_blocks=1024
    target_blocks="$((((target_blocks + align_blocks - 1) / align_blocks) * align_blocks))"
    tight_mb="$((target_blocks * 4 / 1024))"
    echo "total_blocks=$total_blocks free_blocks=$free_blocks used_blocks=$used_blocks tight_mb=$tight_mb"
    rm -f system.img

    mkfs.ext4 \
      -d rootfs \
      -L "${volumeLabel}" \
      -b 4096 \
      -N "$inode_count" \
      -m 0 \
      -O '^has_journal' \
      -E lazy_itable_init=0,lazy_journal_init=0 \
      system.img \
      "''${tight_mb}M"

    echo "Running e2fsck -nf system.img"
    e2fsck -nf system.img

    actual_bytes="$(stat -c%s system.img)"
    echo "system.img size: $actual_bytes bytes (limit: ${toString maxSizeBytes})"
    if [ "$actual_bytes" -gt ${toString maxSizeBytes} ]; then
      echo "ERROR: system.img exceeds system_a partition limit (${toString maxSizeBytes} bytes)" >&2
      exit 1
    fi

    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall

    mkdir -p "$out"
    cp system.img "$out/system.img"
    cp "${rootClosure}/store-paths" "$out/store-paths.txt"
    stat -c%s "$out/system.img" > "$out/size-bytes.txt"

    runHook postInstall
  '';

  meta = with lib; {
    description = "Read-only ext4 rootfs image for Mammotion YUKA mini 2 system_a/system_b";
    platforms = platforms.linux;
  };
}
