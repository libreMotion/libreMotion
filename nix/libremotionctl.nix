{
  lib,
  rustPlatform,
  pkg-config ? null,
  src,
  cargoLock ? {
    lockFile = src + "/Cargo.lock";
  },
}:

rustPlatform.buildRustPackage {
  pname = "libremotionctl";
  version = "0.1.0";

  inherit src cargoLock;

  cargoBuildFlags = [
    "--bin"
    "libremotionctl"
  ];

  nativeBuildInputs = lib.optional (pkg-config != null) pkg-config;

  # Tests are run separately in CI or devShell; release workflows build per-platform binaries.
  doCheck = false;

  meta = with lib; {
    description = "libreMotion CLI for mower control, diagnostics, and OTA inspection";
    mainProgram = "libremotionctl";
    platforms = platforms.unix;
  };
}
