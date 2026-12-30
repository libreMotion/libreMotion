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
  pname = "rtl8733bu";
  version = "0.1.0-${moduleDirVersion}";

  inherit src;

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

  postPatch = ''
    sed -i 's/^ARCH := arm$/ARCH ?= arm64/' Makefile
    sed -i '/REGULATORY_IGNORE_STALE_KICKOFF/d' os_dep/linux/wifi_regd.c
  '';

  buildPhase = ''
    runHook preBuild

    make \
      ARCH=arm64 \
      ${crossCompileFlag} \
      KSRC="${kernel.dev}/lib/modules/${moduleDirVersion}/build" \
      HOSTCC="${buildPackages.stdenv.cc}/bin/cc" \
      USER_EXTRA_CFLAGS="-Wno-error" \
      KCFLAGS="-Wno-error" \
      -j"$NIX_BUILD_CORES" \
      modules

    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall

    mkdir -p "$out/lib/modules/${moduleDirVersion}/extra"
    cp -v 8733bu.ko "$out/lib/modules/${moduleDirVersion}/extra/8733bu.ko"
    ${stdenv.cc.targetPrefix}strip --strip-debug "$out/lib/modules/${moduleDirVersion}/extra/8733bu.ko"
    zstd -19 --rm "$out/lib/modules/${moduleDirVersion}/extra/8733bu.ko"

    runHook postInstall
  '';

  meta = with lib; {
    description = "GPLv2 Realtek RTL8733BU Wi-Fi kernel module (USB 0bda:b733) for Mammotion YUKA mini 2";
    license = licenses.gpl2Only;
    platforms = platforms.linux;
  };
}
