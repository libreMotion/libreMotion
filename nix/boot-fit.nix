{
  lib,
  stdenv,
  ubootTools,
  dtc,
  lz4,
  x5Kernel,
  dtsFile ? ../firmware/extracted/kernel/x5-yuka-mini2-0x0202.dts,
  boardId ? "boardid-0x0202",
  fdtNode ? "fdt5",
  fdtDescription ? "FDT-EVB-LP4-1_B",
  configDescription ? "X5-EVB-LP4-1_B",
  maxSizeBytes ? 134217728,
}:

stdenv.mkDerivation {
  pname = "yuka-mini2-boot-fit";
  version = x5Kernel.version;

  dontUnpack = true;
  nativeBuildInputs = [
    ubootTools
    dtc
    lz4
  ];

  buildPhase = ''
    runHook preBuild

    # Stock boot.fit uses standard LZ4 frame format (magic 04224d18, FLG 0x64, BD 0x70):
    # B.Indep=1, B.Checksum=0, C.Size=0, C.Checksum=1, 4 MiB blocks.
    lz4 -9 -B7 -c "${x5Kernel}/Image" > kernel.lz4

    header_hex="$(od -An -tx1 -N7 kernel.lz4 | tr -d ' \n')"
    echo "kernel.lz4 header: $header_hex"
    if [ "$header_hex" != "04224d186470b9" ]; then
      echo "ERROR: unexpected LZ4 frame header: $header_hex (expected 04224d186470b9)" >&2
      exit 1
    fi

    dtc -I dts -O dtb -@ \
      -Wno-unit_address_vs_reg \
      -Wno-unique_unit_address \
      -Wno-simple_bus_reg \
      -Wno-interrupt_provider \
      -o fdt5.dtb "${dtsFile}"

    cat > boot.its <<'EOF'
    /dts-v1/;

    / {
      description = "U-Boot FIT for x5 (libreMotion)";
      #address-cells = <1>;

      images {
        kernel {
          description = "Linux kernel";
          data = /incbin/("kernel.lz4");
          type = "kernel";
          arch = "arm64";
          os = "linux";
          compression = "lz4";
          load = <0x84000000>;
          entry = <0x84000000>;
        };

        ${fdtNode} {
          description = "${fdtDescription}";
          data = /incbin/("fdt5.dtb");
          type = "flat_dt";
          arch = "arm64";
          compression = "none";
        };
      };

      configurations {
        default = "${boardId}";

        ${boardId} {
          description = "${configDescription}";
          kernel = "kernel";
          fdt = "${fdtNode}";
        };
      };
    };
    EOF

    mkimage -f boot.its boot.fit

    runHook postBuild
  '';

  installPhase = ''
    runHook preInstall

    mkdir -p "$out"
    cp boot.fit "$out/boot.fit"
    cp kernel.lz4 "$out/kernel.lz4"
    cp fdt5.dtb "$out/fdt5.dtb"
    cp boot.its "$out/boot.its"

    size_bytes="$(stat -c%s "$out/boot.fit")"
    echo "boot.fit size: $size_bytes bytes (limit: ${toString maxSizeBytes})"
    if [ "$size_bytes" -gt ${toString maxSizeBytes} ]; then
      echo "ERROR: boot.fit exceeds boot_a partition size (${toString maxSizeBytes} bytes)" >&2
      exit 1
    fi

    dumpimage -l "$out/boot.fit" | tee "$out/dumpimage.txt"

    runHook postInstall
  '';

  meta = with lib; {
    description = "Unsigned U-Boot FIT boot image for Mammotion Horizon X5 mowers (${boardId})";
    platforms = platforms.linux;
  };
}
