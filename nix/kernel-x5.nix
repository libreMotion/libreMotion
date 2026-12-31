{
  lib,
  stdenv,
  buildPackages,
  bison,
  flex,
  bc,
  openssl,
  elfutils,
  zlib,
  zstd,
  lz4,
  perl,
  python3,
  kmod,
  pkg-config,
  src,
  camsysSrc ? null,
  stockConfig ? ../firmware/extracted/kernel/stock-6.1.83.config,
  extraConfig ? "",
  version ? "6.1.83-x5-libremotion",
}:

let
  isCross = stdenv.buildPlatform.config != stdenv.hostPlatform.config;
  crossCompileFlag = lib.optionalString isCross "CROSS_COMPILE=${stdenv.cc.targetPrefix}";
in
stdenv.mkDerivation {
  pname = "linux-x5-libremotion";
  inherit version src;

  outputs = [
    "out"
    "dev"
  ];

  # Avoid Nix hardening flags interfering with kernel Kbuild.
  hardeningDisable = [ "all" ];

  depsBuildBuild = [ buildPackages.stdenv.cc ];

  nativeBuildInputs = [
    bison
    flex
    bc
    openssl
    elfutils
    zlib
    zstd
    lz4
    perl
    python3
    kmod
    pkg-config
  ];

  # Disable automatic patches/configure hooks; Kbuild manages everything.
  dontConfigure = true;
  dontFixup = true;

  buildPhase = ''
    runHook preBuild

    export KBUILD_BUILD_USER=libremotion
    export KBUILD_BUILD_HOST=nix-builder
    export KBUILD_BUILD_TIMESTAMP="Thu Jan  1 00:00:00 UTC 1970"
    export HOSTCC="${buildPackages.stdenv.cc}/bin/cc"
    export HOSTCXX="${buildPackages.stdenv.cc}/bin/c++"
    export HOSTLD="${buildPackages.stdenv.cc.bintools}/bin/ld"

    makeFlags="ARCH=arm64 ${crossCompileFlag}"
    kbuildFlags="KCFLAGS=-Wno-error KAFLAGS=-Wno-error"

    patchShebangs scripts

    ${
      if camsysSrc != null then
        ''
          # Drop in pure-C D-Robotics x5-drv-camsys (MIPI CSI-2, VSI ISP/VSE/SIF, GDC, VIN V4L2).
          rm -rf drivers/media/platform/horizon/camsys
          cp -r "${camsysSrc}" drivers/media/platform/horizon/camsys
          chmod -R u+w drivers/media/platform/horizon/camsys
        ''
      else
        ''
          # D-Robotics ships camera ISP/VIO (camsys/) in a separate repository; remove
          # the dangling Kconfig source when building without camsysSrc.
          if [ ! -f drivers/media/platform/horizon/camsys/Kconfig ]; then
            sed -i '/horizon\/camsys\/Kconfig/d' drivers/media/platform/horizon/Kconfig
            sed -i '/+= camsys\//d' drivers/media/platform/horizon/Makefile
          fi
        ''
    }

    # phy-snps-mipi-dphy calls phy_mipi_dphy_config_validate() but its Kconfig
    # omits the promptless GENERIC_PHY_MIPI_DPHY select.
    sed -i 's/^\([[:space:]]*\)select GENERIC_PHY$/\1select GENERIC_PHY\n\1select GENERIC_PHY_MIPI_DPHY/' drivers/phy/verisilicon/Kconfig
    grep -q 'select GENERIC_PHY_MIPI_DPHY' drivers/phy/verisilicon/Kconfig

    cp "${stockConfig}" .config
    chmod u+w .config
    cp "${stockConfig}" stock.config

    # Ensure NixOS / systemd required options, open-source drivers, and clean module loading.
    camsysFlags=()
    ${
      if camsysSrc != null then
        ''
          camsysFlags+=(
            --module HOBOT_VIO
            --enable HOBOT_VIO_JPLUS
            --module HOBOT_VIO_COMMON
            --module HOBOT_VIN_NODE
            --module HOBOT_VCON
            --module HOBOT_CAMSYS
            --module HOBOT_GDC_JPLUS
            --module HOBOT_SENSOR
            --module HOBOT_LPWM
            --enable HOBOT_MIPI_CSI
            --module HOBOT_MIPI_CSI_DRV
            --module HOBOT_MIPI_PHY
            --module VIDEO_VS_ISP_NAT
            --module VIDEO_VS_VSE_NAT
            --module VIDEO_VS_SIF_NAT
            --disable VIDEO_VS_VID_V4L
            --disable VIDEO_VS_ISP_V4L
            --disable VIDEO_VS_VSE_V4L
            --disable VIDEO_VS_SIF_V4L
            --disable VIDEO_VS_CSI2_SNPS_V4L
            --disable VIDEO_VS_GDC_ARM_V4L
            --disable VIDEO_VS_CSI_WRAPPER
            --disable VIDEO_VS_CSI2_SNPS_NAT
            --disable HOBOT_IDU
          )
        ''
      else
        ''
          camsysFlags+=(--disable HOBOT_VIO)
        ''
    }

    ./scripts/config --file .config \
      --disable WERROR \
      "''${camsysFlags[@]}" \
      --disable HOBOT_VIO_N2D \
      --disable VERISILICON_GC_PROC_SUPPORT \
      --disable DRM_VERISILICON \
      --disable DRM_LONTIUM_LT8618 \
      --disable DRM_PANEL_JC_050HD134 \
      --disable VS_GC8000L \
      --disable RTL8723BS \
      --disable RTL8852BS \
      --disable LOCALVERSION_AUTO \
      --set-str LOCALVERSION "-x5-libremotion" \
      --enable OVERLAY_FS \
      --enable EROFS_FS \
      --enable EROFS_FS_ZIP \
      --enable EROFS_FS_ZIP_LZMA \
      --enable EROFS_FS_ZIP_ZSTD \
      --enable SQUASHFS \
      --enable SQUASHFS_ZSTD \
      --enable SQUASHFS_XZ \
      --enable AUTOFS_FS \
      --enable BPF_SYSCALL \
      --enable CGROUP_BPF \
      --enable EXT4_FS_SECURITY \
      --enable TMPFS_XATTR \
      --enable TMPFS_POSIX_ACL \
      --enable FHANDLE \
      --enable INOTIFY_USER \
      --enable SECCOMP \
      --enable DEVTMPFS \
      --enable CGROUPS \
      --enable CGROUP_FREEZER \
      --enable NAMESPACES \
      --enable PSI \
      --enable NLS_UTF8 \
      --enable IPV6 \
      --enable SPI_SPIDEV \
      --disable RTL8723DU \
      --module BT_HCIBTUSB_RTLBTUSB \
      --disable MODULE_COMPRESS_NONE \
      --enable MODULE_COMPRESS_ZSTD \
      --disable MODULE_SIG_FORCE \
      --disable MODULE_SIG_ALL \
      --disable MODULE_SIG \
      --disable CFG80211_REQUIRE_SIGNED_REGDB \
      --disable CFG80211_USE_KERNEL_REGDB_KEYS \
      --enable PANIC_ON_OOPS \
      --set-val PANIC_TIMEOUT 5 \
      --enable WATCHDOG \
      --enable WATCHDOG_CORE \
      --enable WATCHDOG_HANDLE_BOOT_ENABLED \
      --enable DW_WATCHDOG \
      --enable PSTORE \
      --enable PSTORE_CONSOLE \
      --enable PSTORE_PMSG \
      --enable PSTORE_RAM \
      --module NETCONSOLE \
      --enable NETCONSOLE_DYNAMIC

    ${lib.optionalString (extraConfig != "") ''
      cat >> .config <<'EOF'
      ${extraConfig}
      EOF
    ''}

    make $makeFlags olddefconfig

    # Record deterministic delta between stock 6.1.83 config and final .config.
    python3 - <<'PY' > config-diff.txt
    import re
    def parse(path):
        d = {}
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                line = line.strip()
                m = re.match(r"^(CONFIG_[A-Za-z0-9_]+)=(.*)$", line)
                if m:
                    d[m.group(1)] = m.group(2)
                    continue
                m = re.match(r"^# (CONFIG_[A-Za-z0-9_]+) is not set$", line)
                if m:
                    d[m.group(1)] = "n"
        return d

    stock = parse("stock.config")
    built = parse(".config")
    keys = sorted(set(stock) | set(built))
    added = []
    removed = []
    changed = []
    for k in keys:
        if k not in stock:
            added.append((k, built[k]))
        elif k not in built:
            removed.append((k, stock[k]))
        elif stock[k] != built[k]:
            changed.append((k, stock[k], built[k]))

    print(f"Summary: changed={len(changed)} added={len(added)} removed={len(removed)}")
    print("\n=== CHANGED ===")
    for k, a, b in changed:
        print(f"{k}: {a} -> {b}")
    print("\n=== REMOVED (present in stock, absent in x5-kernel) ===")
    for k, a in removed:
        print(f"{k}: was {a}")
    print("\n=== ADDED (absent in stock, present in x5-kernel) ===")
    for k, b in added:
        print(f"{k}: now {b}")
    PY

    make $makeFlags $kbuildFlags -j"$NIX_BUILD_CORES" Image modules

    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall

    makeFlags="ARCH=arm64 ${crossCompileFlag}"
    kver="$(make -s $makeFlags kernelrelease)"
    echo "kernelrelease=$kver"

    mkdir -p "$out" "$dev/lib/modules/$kver/build"
    cp arch/arm64/boot/Image "$out/Image"
    cp .config "$out/.config"
    cp config-diff.txt "$out/config-diff.txt"
    echo "$kver" > "$out/kernelrelease.txt"

    make $makeFlags INSTALL_MOD_PATH="$out" INSTALL_MOD_STRIP=1 modules_install

    # Remove build/source symlinks so the rootfs closure never references the build tree.
    rm -f "$out/lib/modules/$kver/build" "$out/lib/modules/$kver/source"

    # Regenerate modules.dep for the installed module tree (handles zstd-compressed .ko.zst).
    depmod -b "$out" "$kver"

    # Populate minimal dev output for out-of-tree module builds (agilex-compat).
    mkdir -p "$dev/lib/modules/$kver/build/arch"
    cp -a .config Module.symvers System.map Makefile Kbuild scripts include "$dev/lib/modules/$kver/build/"
    cp -a arch/arm64 "$dev/lib/modules/$kver/build/arch/"
    find "$dev/lib/modules/$kver/build/arch/arm64" -name '*.o' -o -name '*.cmd' | xargs rm -f || true
    ln -s "$dev/lib/modules/$kver/build" "$dev/build"

    runHook postInstall
  '';

  passthru = {
    modDirVersion = "${version}";
    features = { };
  };

  meta = with lib; {
    description = "D-Robotics Horizon X5 Linux 6.1.83 kernel for Mammotion YUKA mini 2";
    platforms = platforms.linux;
  };
}
