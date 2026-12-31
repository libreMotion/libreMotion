{
  description = "libreMotion: pure-source NixOS firmware and local autonomy for Mammotion robotic lawn mowers";

  inputs = {
    nixpkgs.url = "github:nixos/nixpkgs/23bf3288d87fd6d46b0f2ef6e7050b770839f5d6";
    x5-kernel = {
      url = "github:D-Robotics/x5-kernel/b2edb450c6eaef1c7277885d49f74efb6088b634";
      flake = false;
    };
    x5-drv-camsys = {
      url = "github:D-Robotics/x5-drv-camsys/22c7c2e870622fe779d832ef1753b27191772cdd";
      flake = false;
    };
    rtl8733bu-src = {
      url = "github:wirenboard/rtl8733bu/37fef34a97547ecc6367e566a7ce13f742271310";
      flake = false;
    };
  };

  outputs =
    {
      self,
      nixpkgs,
      x5-kernel,
      x5-drv-camsys,
      rtl8733bu-src,
    }:
    let
      lib = nixpkgs.lib;

      pkgsAarch64 = import nixpkgs {
        system = "aarch64-linux";
      };

      pkgsX86 = import nixpkgs {
        system = "x86_64-linux";
      };

      pkgsDarwin = import nixpkgs {
        system = "aarch64-darwin";
      };

      pkgsCrossAarch64 = pkgsX86.pkgsCross.aarch64-multiplatform;

      # Strict fileset avoids copying gigabytes of firmware/ dumps into /nix/store.
      rustSrc = lib.fileset.toSource {
        root = ./.;
        fileset = lib.fileset.unions [
          ./Cargo.toml
          ./Cargo.lock
          ./LICENSE
          ./crates
          ./web
        ];
      };

      libremotiondCross = pkgsCrossAarch64.callPackage ./nix/libremotiond.nix {
        src = rustSrc;
      };

      libremotiondTarget =
        pkgsX86.runCommand "libremotiond-aarch64-linux-0.1.0"
          {
            nativeBuildInputs = [ pkgsX86.patchelf ];
            meta.mainProgram = "libremotiond";
          }
          ''
            mkdir -p "$out/bin"
            cp "${libremotiondCross}/bin/libremotiond" "$out/bin/libremotiond"
            chmod 755 "$out/bin/libremotiond"
            patchelf \
              --set-interpreter "${pkgsAarch64.glibc}/lib/ld-linux-aarch64.so.1" \
              --set-rpath "${pkgsAarch64.glibc}/lib:${pkgsAarch64.stdenv.cc.cc.lib}/lib:${pkgsAarch64.openssl.out}/lib" \
              "$out/bin/libremotiond"
            if grep -aq "aarch64-unknown-linux-gnu" "$out/bin/libremotiond"; then
              echo "ERROR: residual cross-toolchain store reference in libremotiond" >&2
              exit 1
            fi
          '';

      libremotiondAarch64 = pkgsAarch64.callPackage ./nix/libremotiond.nix {
        src = rustSrc;
      };

      libremotiondX86 = pkgsX86.callPackage ./nix/libremotiond.nix {
        src = rustSrc;
      };

      libremotiondDarwin = pkgsDarwin.callPackage ./nix/libremotiond.nix {
        src = rustSrc;
      };

      libremotionctlAarch64 = pkgsAarch64.callPackage ./nix/libremotionctl.nix {
        src = rustSrc;
      };

      libremotionctlX86 = pkgsX86.callPackage ./nix/libremotionctl.nix {
        src = rustSrc;
      };

      libremotionctlDarwin = pkgsDarwin.callPackage ./nix/libremotionctl.nix {
        src = rustSrc;
      };

      x5KernelAarch64 = pkgsAarch64.callPackage ./nix/kernel-x5.nix {
        src = x5-kernel;
        camsysSrc = x5-drv-camsys;
      };

      x5KernelCross = pkgsCrossAarch64.callPackage ./nix/kernel-x5.nix {
        src = x5-kernel;
        camsysSrc = x5-drv-camsys;
      };

      agilexCompatCross = pkgsCrossAarch64.callPackage ./nix/agilex-compat.nix {
        kernel = x5KernelCross;
        src = ./kernel/drivers/agilex-compat;
        moduleDirVersion = "6.1.83-x5-libremotion";
      };

      agilexCompatAarch64 = pkgsAarch64.callPackage ./nix/agilex-compat.nix {
        kernel = x5KernelAarch64;
        src = ./kernel/drivers/agilex-compat;
        moduleDirVersion = "6.1.83-x5-libremotion";
      };

      rtl8733buCross = pkgsCrossAarch64.callPackage ./nix/rtl8733bu.nix {
        kernel = x5KernelCross;
        src = rtl8733bu-src;
        moduleDirVersion = "6.1.83-x5-libremotion";
      };

      rtl8733buAarch64 = pkgsAarch64.callPackage ./nix/rtl8733bu.nix {
        kernel = x5KernelAarch64;
        src = rtl8733bu-src;
        moduleDirVersion = "6.1.83-x5-libremotion";
      };

      rtkBtusbCross = pkgsCrossAarch64.callPackage ./nix/rtk-btusb.nix {
        kernel = x5KernelCross;
        src = x5-kernel;
        moduleDirVersion = "6.1.83-x5-libremotion";
      };

      rtkBtusbAarch64 = pkgsAarch64.callPackage ./nix/rtk-btusb.nix {
        kernel = x5KernelAarch64;
        src = x5-kernel;
        moduleDirVersion = "6.1.83-x5-libremotion";
      };

      mkMergedKernelModules =
        builderPkgs: kernelPkg: extraPkgs:
        builderPkgs.runCommand "yuka-mini2-kernel-modules"
          {
            nativeBuildInputs = [ builderPkgs.kmod ];
          }
          ''
            kver="6.1.83-x5-libremotion"
            dst="$out/lib/modules/$kver"
            mkdir -p "$dst"
            cp -a "${kernelPkg}/lib/modules/$kver/." "$dst/"
            chmod -R u+w "$out"
            rm -f "$dst"/modules.dep* "$dst"/modules.alias* "$dst"/modules.symbols* "$dst"/modules.devname "$dst"/modules.softdep "$dst"/modules.builtin.bin "$dst"/modules.builtin.alias.bin
            # Remove unpatched rtk_btusb and mainline btusb so only the patched extra/rtk_btusb binds USB 0bda:b733.
            rm -f "$dst"/kernel/drivers/bluetooth/rtk_btusb.ko* "$dst"/kernel/drivers/bluetooth/btusb.ko*
            mkdir -p "$dst/extra"
            for extraPkg in ${lib.concatStringsSep " " extraPkgs}; do
              cp -a "$extraPkg/lib/modules/$kver/extra/." "$dst/extra/"
              chmod -R u+w "$dst/extra"
            done
            depmod -b "$out" "$kver"
            grep -q agilex_efd "$dst/modules.dep"
            grep -q agilex_icm42688 "$dst/modules.dep"
            grep -q 8733bu "$dst/modules.dep"
            grep -q "extra/rtk_btusb.ko" "$dst/modules.dep"
            ! grep -q "kernel/drivers/bluetooth/btusb.ko" "$dst/modules.dep"
            grep -qi "v0BDApB733.*8733bu" "$dst/modules.alias"
            grep -q hobot_vin_vnode "$dst/modules.dep"
            grep -q netconsole "$dst/modules.dep"
          '';

      kernelModulesCross = mkMergedKernelModules pkgsX86 x5KernelCross [
        agilexCompatCross
        rtl8733buCross
        rtkBtusbCross
      ];
      kernelModulesAarch64 = mkMergedKernelModules pkgsAarch64 x5KernelAarch64 [
        agilexCompatAarch64
        rtl8733buAarch64
        rtkBtusbAarch64
      ];

      bootFitAarch64 = pkgsAarch64.callPackage ./nix/boot-fit.nix {
        x5Kernel = x5KernelAarch64;
      };

      bootFitCross = pkgsX86.callPackage ./nix/boot-fit.nix {
        x5Kernel = x5KernelCross;
      };

      slimSystemd = pkgsAarch64.systemd.override {
        withAnalyze = false;
        withApparmor = false;
        withAudit = false;
        withBootloader = false;
        withCoredump = false;
        withCryptsetup = false;
        withDocumentation = false;
        withEfi = false;
        withFido2 = false;
        withFirstboot = false;
        withHomed = false;
        withHostnamed = false;
        withHwdb = false;
        withImds = false;
        withImportd = false;
        withKexectools = false;
        withLibBPF = false;
        withLibarchive = false;
        withLibidn2 = false;
        withLocaled = false;
        withMachined = false;
        withMan = false;
        withNspawn = false;
        withOomd = false;
        withPasswordQuality = false;
        withPolkit = false;
        withPortabled = false;
        withQrencode = false;
        withRemote = false;
        withRepart = false;
        withShellCompletions = false;
        withSysinstall = false;
        withSysupdate = false;
        withTimedated = false;
        withTpm2Tss = false;
        withVmspawn = false;
        withVConsole = false;
      };

      slimDbus = pkgsAarch64.dbus.override {
        systemdMinimal = slimSystemd;
        x11Support = false;
      };

      # Shallow package override so prebuilt cache.nixos.org packages stay cached while NixOS
      # modules use util-linuxMinimal, db-less iproute2, dbus-less wpa_supplicant, and slimDbus.
      pkgsAarch64Slim = pkgsAarch64 // {
        util-linux = pkgsAarch64.util-linuxMinimal;
        iproute2 = pkgsAarch64.iproute2.override { db = null; };
        wpa_supplicant = pkgsAarch64.wpa_supplicant.override {
          dbusSupport = false;
          withPcsclite = false;
        };
        dbus = slimDbus;
      };

      models = import ./nix/models;
      defaultModel = models.yuka-mini2-800-lidar;

      mkMammotionSystem =
        {
          model ? "yuka-mini2-800-lidar",
          pkgs ? pkgsAarch64Slim,
          kernelModules ? kernelModulesCross,
          libremotiond ? libremotiondTarget,
          authorizedKeys ? [ ],
          extraModules ? [ ],
        }:
        lib.nixosSystem {
          system = null;
          modules = [
            (
              { modulesPath, ... }:
              {
                imports = [ (modulesPath + "/misc/nixpkgs/read-only.nix") ];
                nixpkgs.pkgs = pkgs;
              }
            )
            ./nix/module-mammotion.nix
            {
              libremotion = {
                enable = true;
                inherit model;
                backend = "native";
                mountVendorHbre = false;
                kernel = kernelModules;
                package = libremotiond;
                systemdPackage = slimSystemd;
                extraModulePackages = [ ];
                inherit authorizedKeys;
              };
            }
          ]
          ++ extraModules;
        };

      mkMammotionFirmware =
        {
          model ? "yuka-mini2-800-lidar",
          authorizedKeys ? [ ],
          extraModules ? [ ],
          kernelModules ? kernelModulesCross,
          libremotiond ? libremotiondTarget,
          bootFit ? bootFitCross,
          builderPkgs ? pkgsX86,
        }:
        let
          nixos = mkMammotionSystem {
            inherit
              model
              kernelModules
              libremotiond
              authorizedKeys
              extraModules
              ;
          };
          systemImage = builderPkgs.callPackage ./nix/system-image.nix {
            toplevel = nixos.config.system.build.toplevel;
          };
          firmwareBundle = builderPkgs.runCommand "yuka-mini2-firmware-bundle" { } ''
            mkdir -p "$out"
            cp "${bootFit}/boot.fit" "$out/boot.fit"
            cp "${systemImage}/system.img" "$out/system.img"
            cp "${systemImage}/store-paths.txt" "$out/store-paths.txt"
            cp "${x5KernelCross}/config-diff.txt" "$out/kernel-config-diff.txt"
            cp "${x5KernelCross}/.config" "$out/kernel.config"
            cp -a "${agilexCompatCross}/lib" "$out/agilex-compat-lib"
            cp -a "${rtl8733buCross}/lib" "$out/rtl8733bu-lib"
            cp -a "${rtkBtusbCross}/lib" "$out/rtk-btusb-lib"
            cp "${kernelModules}/lib/modules/6.1.83-x5-libremotion/modules.dep" "$out/modules.dep"
            cp "${kernelModules}/lib/modules/6.1.83-x5-libremotion/modules.alias" "$out/modules.alias"
            (cd "$out" && sha256sum boot.fit system.img > SHA256SUMS)
          '';
        in
        {
          inherit
            nixos
            bootFit
            systemImage
            firmwareBundle
            ;
          modelProfile = models.${model} or defaultModel;
          toplevel = nixos.config.system.build.toplevel;
        };

      mkYukaSystem = args: mkMammotionSystem ({ model = "yuka-mini2-800-lidar"; } // args);
      mkYukaFirmware = args: mkMammotionFirmware ({ model = "yuka-mini2-800-lidar"; } // args);

      # Keep NixOS's lockout assertion active for lib.mkMammotionFirmware / lib.mkYukaFirmware
      # and nixosModules.default; allow building the unconfigured default bundle without personal keys.
      yukaFirmwareCross = mkMammotionFirmware {
        extraModules = [ { users.allowNoPasswordLogin = true; } ];
      };
      yukaSystem = yukaFirmwareCross.nixos;
      systemImageCross = yukaFirmwareCross.systemImage;
      firmwareBundleX86 = yukaFirmwareCross.firmwareBundle;

      systemImageAarch64 = pkgsAarch64.callPackage ./nix/system-image.nix {
        toplevel = yukaSystem.config.system.build.toplevel;
      };

      formatterFor = system: nixpkgs.legacyPackages.${system}.nixfmt;
    in
    {
      inherit models;

      nixosModules = {
        default = ./nix/module-mammotion.nix;
        mammotion = ./nix/module-mammotion.nix;
        yuka-mini2 = ./nix/module-yuka.nix;
      };

      lib = {
        inherit
          mkMammotionSystem
          mkMammotionFirmware
          mkYukaSystem
          mkYukaFirmware
          ;
      };

      nixosConfigurations = {
        yuka-mini2 = yukaSystem;
      };

      packages.aarch64-linux = {
        x5Kernel = x5KernelAarch64;
        agilexCompat = agilexCompatAarch64;
        rtl8733bu = rtl8733buAarch64;
        rtkBtusb = rtkBtusbAarch64;
        kernelModules = kernelModulesAarch64;
        bootFit = bootFitAarch64;
        systemImage = systemImageAarch64;
        libremotiond = libremotiondAarch64;
        libremotionctl = libremotionctlAarch64;
      };

      packages.x86_64-linux = {
        x5Kernel = x5KernelCross;
        agilexCompat = agilexCompatCross;
        rtl8733bu = rtl8733buCross;
        rtkBtusb = rtkBtusbCross;
        kernelModules = kernelModulesCross;
        bootFit = bootFitCross;
        libremotiond = libremotiondX86;
        libremotiondCross = libremotiondCross;
        libremotionctl = libremotionctlX86;
        systemImage = systemImageCross;
        firmwareBundle = firmwareBundleX86;
      };

      packages.aarch64-darwin = {
        libremotiond = libremotiondDarwin;
        libremotionctl = libremotionctlDarwin;
      };

      checks.x86_64-linux = {
        bootFit = bootFitCross;
        systemImage = systemImageCross;
      };

      checks.aarch64-darwin = {
        libremotiond = libremotiondDarwin;
        libremotionctl = libremotionctlDarwin;
      };

      formatter = {
        aarch64-linux = formatterFor "aarch64-linux";
        x86_64-linux = formatterFor "x86_64-linux";
        aarch64-darwin = formatterFor "aarch64-darwin";
      };
    };
}
