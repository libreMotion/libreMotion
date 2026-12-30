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
  pname = "agilex-compat";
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

  buildPhase = ''
    runHook preBuild

    make -C "${kernel.dev}/lib/modules/${moduleDirVersion}/build" \
      M="$PWD" \
      ARCH=arm64 \
      ${crossCompileFlag} \
      HOSTCC="${buildPackages.stdenv.cc}/bin/cc" \
      KCFLAGS=-Wno-error \
      -j"$NIX_BUILD_CORES" \
      modules

    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall

    mkdir -p "$out/lib/modules/${moduleDirVersion}/extra"
    find . -name '*.ko' -exec cp -v {} "$out/lib/modules/${moduleDirVersion}/extra/" \;
    ${stdenv.cc.targetPrefix}strip --strip-debug "$out/lib/modules/${moduleDirVersion}/extra/"*.ko

    runHook postInstall
  '';

  meta = with lib; {
    description = "Clean-room GPLv2 AgileX compatibility kernel modules (agilex_efd, agilex_icm42688)";
    platforms = platforms.linux;
  };
}
