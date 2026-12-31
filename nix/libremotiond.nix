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
  pname = "libremotiond";
  version = "0.1.0";

  inherit src cargoLock;

  cargoBuildFlags = [
    "--bin"
    "libremotiond"
  ];

  nativeBuildInputs = lib.optional (pkg-config != null) pkg-config;

  # Tests are run separately in CI or devShell; image builds cross/native target binaries.
  doCheck = false;

  meta = with lib; {
    description = "libreMotion control daemon for Mammotion robotic lawn mowers";
    mainProgram = "libremotiond";
    platforms = platforms.unix;
  };
}
