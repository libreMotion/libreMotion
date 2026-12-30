{
  lib,
  stdenv,
  buildPackages,
  bc,
  bison,
  flex,
  openssl,
  elfutils,
  zstd,
  perl,
  python3,
  kmod,
  kernel,
  src,
  moduleDirVersion ? kernel.modDirVersion or "6.1.83-x5-libremotion",
}:

let
  isCross = stdenv.buildPlatform.config != stdenv.hostPlatform.config;
  crossCompileFlag = lib.optionalString isCross "CROSS_COMPILE=${stdenv.cc.targetPrefix}";
in
stdenv.mkDerivation {
  pname = "rtk-btusb";
  version = "0.1.0-${moduleDirVersion}";

  dontUnpack = true;

  hardeningDisable = [ "all" ];

  depsBuildBuild = [ buildPackages.stdenv.cc ];

  nativeBuildInputs = [
    bc
    bison
    flex
    openssl
    elfutils
    zstd
    perl
    python3
    kmod
  ]
  ++ (kernel.moduleBuildDependencies or [ ]);

  dontConfigure = true;
  dontFixup = true;

  buildPhase = ''
        runHook preBuild

        cp "${src}/drivers/bluetooth/rtk_bt.c" .
        cp "${src}/drivers/bluetooth/rtk_bt.h" .
        cp "${src}/drivers/bluetooth/rtk_coex.c" .
        cp "${src}/drivers/bluetooth/rtk_coex.h" .
        cp "${src}/drivers/bluetooth/rtk_misc.c" .
        cp "${src}/drivers/bluetooth/rtk_misc.h" .
        chmod u+w rtk_bt.c rtk_bt.h rtk_coex.c rtk_coex.h rtk_misc.c rtk_misc.h

        cat > Makefile <<'EOF'
    obj-m += rtk_btusb.o
    rtk_btusb-objs := rtk_bt.o rtk_misc.o rtk_coex.o
    EOF

        # RTL8733BU Rev B patch entry (rtl8733bu_fw.bin) is 44253 bytes plus 14 bytes config,
        # exceeding D-Robotics' stock 40*1024+529 (41489 byte) cap for RTL8723FU.
        sed -i 's/40 \* 1024 + 529/76 * 1024 + 529/' rtk_misc.c
        grep -q '76 \* 1024 + 529' rtk_misc.c

        make \
          -C "${kernel.dev}/lib/modules/${moduleDirVersion}/build" \
          M="$PWD" \
          ARCH=arm64 \
          ${crossCompileFlag} \
          HOSTCC="${buildPackages.stdenv.cc}/bin/cc" \
          KCFLAGS="-Wno-error" \
          -j"$NIX_BUILD_CORES" \
          modules

        runHook postBuild
  '';

  installPhase = ''
    runHook preInstall

    mkdir -p "$out/lib/modules/${moduleDirVersion}/extra"
    cp -v rtk_btusb.ko "$out/lib/modules/${moduleDirVersion}/extra/rtk_btusb.ko"
    ${stdenv.cc.targetPrefix}strip --strip-debug "$out/lib/modules/${moduleDirVersion}/extra/rtk_btusb.ko"
    zstd -19 --rm "$out/lib/modules/${moduleDirVersion}/extra/rtk_btusb.ko"

    runHook postInstall
  '';

  meta = with lib; {
    description = "Patched Realtek rtk_btusb Bluetooth kernel module (USB 0bda:b733) for Mammotion YUKA mini 2";
    license = licenses.gpl2Only;
    platforms = platforms.linux;
  };
}
