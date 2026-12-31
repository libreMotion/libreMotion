# Models and Hardware Matrix

Clean-room hardware, partition, DTB, bus, sensor, MCU, and kinematics comparison for Mammotion platforms supported or tracked by libreMotion.

Sources inspected (read-only analysis in isolated scratch storage, no vendor blobs copied into this repository):

- YUKA mini 2 (`YMNX5R`, FW `2.3.35.18`): `YMNX5RBsp` `1.0.0.442 (abe0c6340)`, `YMNX5RMidware` `5.0.0.5470 (1a66b5602)`
- LUBA 3 AWD (`HM442` / `VA`, FW `2.3.35.12`): `LB2PLX5Bsp` `1.0.0.442 (abe0c6340)`, `LB2PLX5MidWare` `6.0.0.2252 (e8a45c54)` (`build_info`: `5.0.0.5459 (97605fae9)`)
- LUBA 2 AWD X / Pro (`HM441` / `VP`, FW `1.30.31.19`): `LB2PX3Bsp` `1.0.0.323 (0482b991a)`, `LB2PX3Midware` `6.0.0.1722 (65f9c49e)` (`build_info`: `4.1.1`)
- App metadata tables: `device_configuration_form.json` (139 entries), `product_types.json`, `apk_product_keys.json`, and `product_params-all.json`
- Community LoRa link documentation for `RBS03` (`mammotion-rtk-lora`)

Note on container unpacking: `LB2PLX5Bsp` uses `CVQH_zstd` (ZIP payload); `APP-HM442` uses `ATOY` (`ATO_zstd` ext4); `LB2PX3Bsp` uses `ATOu` (`ATO_raw` ZIP containing `boot.zip`, `system.zip`, `uboot.zip`); `APP-HM441` uses `ATO!` (`ATO_zstd`) whose sparse XOR descramble matches `scripts/ato_decode.py` up to byte offset `154543879 / 154543900` (trailing 21 bytes caused zstd error 36; the ext4 prefix yielded 508,035,072 / 508,768,256 bytes, sufficient for full config extraction).

## 1. Platform Overview

| Dimension | Horizon X3 (`LB2PX3`) | Horizon X5 (`YMNX5R`) | Horizon X5 (`LB2PLX5` / `HM442`) | Rockchip RK3576 (`LB4RK3576` / `CM900RK3576`) |
|---|---|---|---|---|
| Representative models | LUBA 2 AWD X / Pro (`HM441` / `VP`) | YUKA mini 2 800/1000 LiDAR (`MN260`) | LUBA 3 AWD 1500/3000/5000/10000 (`HM442` / `VA`) | LUBA 4 AWD (`HM610`), `CM900` |
| SoC family enum | `horizon-x3` | `horizon-x5` | `horizon-x5` | `rockchip-rk3576` |
| BSP identify | `LB2PX3Bsp` (`1.0.0.323`) | `YMNX5RBsp` (`1.0.0.442`) | `LB2PLX5Bsp` (`1.0.0.442`) | Not yet unpacked |
| Middleware identify | `LB2PX3Midware` | `YMNX5RMidware` | `LB2PLX5MidWare` | `LB4RK3576MidWare`, `CM900RK3576MW` |
| Kernel | Linux `4.14.87` (`gcc 9.3.0`, `x3j3_lnx_db_20251110`) | Linux `6.1.83` (`PL5.1_V1.0.20_20261023-1835`) | Linux `6.1.83` (`PL5.1_V1.0.20_20261023-1921`) | Pending BSP capture |
| Boot image format | Android boot (`ANDROID!`, page 2048, LZ4 kernel, 6 appended DTBs) | U-Boot FIT (`0xd00dfeed`, LZ4 kernel, 9 DTBs, `12,635,751` B) | U-Boot FIT (`0xd00dfeed`, LZ4 kernel, 9 DTBs, `12,660,199` B) | Pending BSP capture |
| CPU pinning (`start_agl_application.sh`) | Unpinned / `chrt` only | `perfdisplay=0`, `sensor=1`, `midware=2-7`, `algo=2-7` | `perfdisplay=0`, `sensor=1`, `midware=2-7`, `algo=2-7` | `perfdisplay=0`, `sensor=1-2`, `midware=3-7`, `algo=3-7` |
| `mcu-data` UART | `/dev/ttyS1` @ `1152000` | `/dev/ttyS2` @ `1152000` | `/dev/ttyS2` @ `1152000` | Pending BSP capture |
| `mcu-log` UART | `/dev/ttyS2` @ `1152000` | `/dev/ttyS3` @ `1152000` | `/dev/ttyS3` @ `1152000` | Pending BSP capture |
| `eth0` config | `169.1.1.1/24` | `169.1.1.1/24` | `169.199.1.10/24` | Pending BSP capture |
| `ptp4l` (gPTP L2 master) | Absent | Commented out | Enabled for Mid-360 (skipped for AK1/REX96) | Pending BSP capture |
| Camera sensors | `SC132GS`, `GC2093` (stereo, `libsensor.so`) | Dual `SC132GS` (`mipi_host` 0/1, `sensor_id` 4/15) | Dual `SC132GS` (`mipi_host` 0/1, `sensor_id` 4/15) | `gdc-camera-rk 4 1` (`LB4`), `2 1` (`CM900`) |
| IMU | SPI IMU (`dds_imu`, `imu_spi_init`) | `/dev/imu-icm42688`, `/dev/imu-icm45605`, `/dev/efd0` | `/dev/imu-icm42688`, `/dev/imu-icm45605`, `/dev/efd0` | SPI `2ad00000.spi` (vs X5 `34010000.spi`) |
| LiDAR stack | None on VP (`LMNX3R` uses `/app/pkgs/sensor/pub/lidar`) | AK1 (`RSAIRYLITE`, `/dev/ttyS1` + `/dev/ttyS7` @ 4 Mbaud) | Mid-360s (`169.199.1.50`), AK1, JT16, RSE1, REX96 | Pending BSP capture |
| Chassis MCU | `STM32H562` | `STM32H5` (`MNGMcuH5`) | `STM32H562` (`LB2PLMCuH5` / `HM442MCUGPSH5`) | `STM32H5` (exact sub-part unconfirmed) |
| Sensor stack enum | `stereo-vision+netrtk` | `3d-lidar+stereo-vision` | `360-lidar+stereo-vision+rtk` | `3d-lidar+stereo-vision` |

## 2. Partition Tables (`gpt.conf`)

### Horizon X5 (24 partitions, identical on `YMNX5RBsp` and `LB2PLX5Bsp`)

`gpt.conf` stores byte offsets (`name:start_byte:end_byte:2`).

| Partition | Slots | Size | Notes |
|---|---|---|---|
| `mbr` | single | 4 KiB | `20480..24575` |
| `miniboot` / `miniboot_bak1` | BAK | 2.25 MiB each | First-stage bootloader (`2,359,296` B) |
| `misc` | single | 4 KiB | A/B boot control |
| `uboot_a` / `uboot_b` | A/B | 2 MiB each | U-Boot |
| `ubootenv` | single | 256 KiB | U-Boot env |
| `vbmeta_a` / `vbmeta_b` | A/B | 16 KiB each | AVB metadata |
| `boot_a` / `boot_b` | A/B | 128 MiB each | FIT image (kernel + 9 DTBs) |
| `system_a` / `system_b` | A/B | 512 MiB each | ext4 Buildroot rootfs (`/`) |
| `hbre_a` / `hbre_b` | A/B | 256 MiB each | Horizon BPU runtime (`/usr/hobot`) |
| `app_a` / `app_b` | A/B | 2 GiB each | Mammotion middleware (`/app`) |
| `factory` | single | 128 MiB | Read-only calibration |
| `config` | single | 512 MiB | Persistent config |
| `liferec_a` / `liferec_b` | A/B | 64 MiB each | System state |
| `colmap_data` | single | 6 GiB | Map storage |
| `fota` | single | 6 GiB | OTA staging |
| `userdata` | single | 50 MiB nominal | Expanded on device (~11 GiB on 30 GB eMMC) |

### Horizon X3 (15 partitions, `LB2PX3Bsp`)

`gpt.conf` stores 512-byte sector offsets (`name:start_s:end_s`).

| Partition | Slots | Sectors | Size | Notes |
|---|---|---|---|---|
| `veeprom` | single | `34..39` | 3 KiB | Hobot virtual EEPROM / boot status |
| `miniboot` | single | `40..2047` | 1004 KiB | First-stage loader |
| `uboot` / `uboot_b` | A/B | 4096 each | 2 MiB each | `uboot.img` is `899,200` B |
| `vbmeta` / `vbmeta_b` | A/B | 256 each | 128 KiB each | `vbmeta.img` is `1,920` B (`AVB0`) |
| `boot` / `boot_b` | A/B | 32768 each | 16 MiB each | Android boot image + LZ4 kernel + 6 DTBs |
| `system` / `system_b` | A/B | 524288 each | 256 MiB each | ext4 rootfs (`/`) |
| `bpu` | single | 204800 | 100 MiB | Single-slot BPU runtime (not A/B) |
| `factory` | single | 32768 | 16 MiB | Read-only (`/usr/factory`) |
| `config` | single | 65536 | 32 MiB | Persistent config (`/usr/config`) |
| `app` / `app_b` | A/B | 3145728 each | 1.5 GiB each | Mammotion middleware (`/app`) |

### Rockchip RK3576

No RK3576 BSP package was available for inspection. Partition sizes, loader stages, and DTB definitions remain pending BSP capture.

## 3. FIT and Embedded DTBs

### Horizon X5 (`YMNX5RBsp` and `LB2PLX5Bsp`, identical node layout)

| Config node | Description | FDT node | Compatible | Model |
|---|---|---|---|---|
| `boardid-0xFFFF` | `x5-fpga` | `fdt1` | `Horizon, x5` | `Horizon X5 FPGA board` |
| `boardid-0xFE01` | `x5-som` | `fdt2` | `Horizon, x5` | `Horizon Robotics X5 SOM board` |
| `boardid-0xFF10` | `x5-svb` | `fdt3` | `Horizon, x5` | `Horizon X5 ASIC Evaluation board` |
| `boardid-0x0201` | `X5-EVB-LP4-1_A` | `fdt4` | `D-Robotics, x5` | `D-Robotics X5 EVB LP4 1_A board` |
| `boardid-0x0202` | `X5-EVB-LP4-1_B` | `fdt5` | `D-Robotics, x5` | `D-Robotics X5 EVB LP4 1_B board` |
| `boardid-0x0203` | `X5-EVB-LP4-V1P2` | `fdt6` | `D-Robotics, x5` | `D-Robotics X5 EVB LP4 V1P2 board` |
| `boardid-0x0204` | `X5-EVB-LP4-V1P3` | `fdt7` | `D-Robotics, x5` | `D-Robotics X5 EVB LP4 V1P3 board` |
| `boardid-0x0205` | `X5-EVB-LP4-V2P0` | `fdt9` | `D-Robotics, x5` | `D-Robotics X5 EVB LP4 V2P0 board` |
| `boardid-0x0401` | `X5-EVB-LP4X-V0P1` | `fdt8` | `D-Robotics, x5` | `D-Robotics X5 EVB LP4X V0P1 board` |

YUKA mini 2 is verified on `boardid-0x0202` (`fdt5`). `LB2PLX5Bsp` bundles the same 9 DTBs (kernel size `11,323,704` B vs YUKA mini 2 `11,298,661` B).

### Horizon X3 (`LB2PX3Bsp`, 6 appended DTBs in `boot.img`)

| Offset | Size (B) | Compatible | Model |
|---|---|---|---|
| `0x90c400` | `76098` | `hobot,x3-soc` | `Hobot X3 SOC MP DVB` |
| `0x91f400` | `71997` | `hobot,x3-soc` | `Hobot XJ3 SOC MP CVB` |
| `0x931400` | `69599` | `hobot,x3` | `Hobot XJ3 SOC SDB` |
| `0x942400` | `72750` | `hobot,x3-soc` | `Hobot J3 SOC MP DVB` |
| `0x954400` | `69565` | `hobot,x3` | `Hobot XJ3 SOC SDB` |
| `0x965400` | `69396` | `hobot,x3` | `Hobot X3 PI` |

## 4. `pkgs/mcu_proxy/cfg/io_map.json` Delta

`YMNX5R` and `LB2PLX5` (`HM442`) have **byte-identical** `io_map.json` files (17 entries, zero diff). `LB2PX3` (`HM441`) has 19 entries.

| `msg_type` | Topic | Direction | X5 (`YMNX5R` / `LB2PLX5`) | X3 (`LB2PX3`) |
|---|---|---|---|---|
| 164 | `vio_vision_data` | 1 | Absent | Present |
| 165 | `perception_vision_data` | 1 (`timeout_ms: 2000`) | Absent | Present |
| 166 | `raw_rtk_signal` | 2 | Present | Present |
| 168 | `vio_to_app_msg` | 1 | Absent | Present |
| 169 | `chassis_state` | 2 | Present | Present |
| 170 | `chassis_ctrl_cmd` | 1 | Present | Present |
| 171 | `obstacle_statistics` | 1 | Absent | Present |
| 173 | `chassis_wheel_pos_data` | 2 | Present | Present |
| 174 | `wheel_odom_data` | 2 | Present | Absent |
| 175 | `headlamp_ctrl_multimode` | 1 | Present | Present |
| 78 | `error_code_to_app` | 2 | Present | Present |
| 79 | `chassis_simulation_data` | 2 | Present | Present |
| 80 | `audio_play` | 2 | Present | Present |
| 88 | `chassis_status` | 1 | Present | Absent |
| 90 | `vio_state` | 1 | Absent | Present |
| 91 | `localization_data_local` | 1 | Present | Present |
| 94 | `perception_person_result` | 1 | Present | Absent |
| 185 | `maintain_data` | 2 | Present | Present |
| 188 | `lora_info` | 2 | Present | Present |
| 211 | `ins_pos` / `ahrs_pos` | 1 | Present | Present |
| 216 | `led_control_yuka` | 1 | Present | Present |

## 5. GPIO and LiDAR Networking Deltas (`start_agl_bsp.sh`)

- **YUKA mini 2 (`YMNX5R`)**: GPIOs `348` (`R_LED`), `407` (`G_LED`), `408` (`B_LED`), `356` (`FAN_CTRL`), `425` (`SPK_EN`), `400` (`LADAR_POWER`), `399` (`HUB_POWER`), `499` (`WIFI`). `eth0` `169.1.1.1/24`. `ptp4l` disabled.
- **LUBA 3 AWD (`HM442` / `LB2PLX5`)**: Drops `348`, `407`, `408`, `356`; adds `402` (`USB_HUB`) and `424` (`485_EN`); keeps `425`, `400`, `399`, `499`. Checks USB ID `0bda:b733` before toggling Wi-Fi power. Sets `eth0` to `169.199.1.10/24`, raises `net.ipv4.udp_mem` to `124764 166356 249528`, and runs `ptp4l` (802.1AS gPTP L2 P2P master, `domainNumber 0`, `logSyncInterval -3`) unless AK1 or REX96 is selected.
- **Supported LiDAR transports in `LB2PLX5` `pkgs/sensor/lidar/`**:
  - Livox Mid-360s (`17-LdMid360`, UDP `56100-56500` lidar / `56101-56501` host, `169.199.1.10` or `192.168.1.10`)
  - RoboSense AiryLite AK1 (`17-LdAK1`, RS-485 `/dev/ttyS1` and `/dev/ttyS7` @ `4000000` baud, 104-byte packets, MSOP sync `0x5A 0xFF 0x55 0xAA`)
  - JT16 (RS-232 `/dev/ttyUSB0` + RS-485 `/dev/ttyUSB1` @ `3125000` baud)
  - RSE1 (`lidar_config/config.yaml`, UDP `31003`/`31004`, `169.254.254.254`)
  - Agilex REX96 (`lidar_agilex/`)

## 6. MCU and Subsystem Firmware Inventory

| Subsystem | Module ID | YUKA mini 2 (`2.3.35.18`) | LUBA 3 AWD `VA` (`2.3.35.12`) | LUBA 2 AWD X `VP` (`1.30.31.19`) |
|---|---|---|---|---|
| Main chassis MCU | 1 / 8 | `MNGMcuH5` / `MNGMcuH5BT` (STM32H5) | `LB2PLMCuH5` + `HM442MCUGPSH5` `5.1.2.3048` / boot `5.1.2.2431` (STM32H562) | `LB2PMcuH5` `5.1.2.1612` / boot `5.1.2.1124` (STM32H562) |
| Wheel hub MCUs | 3, 4 / 9, 10 | `MNWheelfG4` / `MNWheelfG4BT` (STM32G4) | `LB2PLWheelG4` `1.2.0.528` / boot `1.2.0.486` (STM32G431RBT) | `LB2PWheelG4` `1.2.0.466` / boot `1.2.0.379` (STM32G431) |
| Cutter MCUs | 203 / 204 | `MNCutterfG4` / `MNCutterfG4BT` (STM32G4) | `LB2PLFCutterG4` `1.2.0.528` (FOC) & `LB2PLCutterG4` `1.2.0.471` | `LB2PCutterG4` `1.2.0.466` / boot `1.2.0.379` (STM32G431) |
| GNSS receiver | 5 | Not listed in baseline dir | `GnssUM960E` (`26024`), `LubaGnssUM960` (`26025`) | `GnssUM960E` (`26024`), `LubaGnssUM960` (`26025`) |
| BMS | 7 | Not listed in baseline dir | `BmsBwCd6S5P` `5.17`, `6S4P` `4.17`, `6S4P_9600` `6.3` | `BmsBwCd6S5P` `5.15`, `6S4P` `4.15` |
| LoRa radio | 14 | Not listed in baseline dir | `stm32llcc68` `5.1.2.64` | `stm32llcc68` `5.1.2.62`, `LoraDU1021D` `A033.06.15` |
| Cellular modem | 16 | Fibocom/Quectel supported | `NL668AM`, `LE270` (Cat-1) | Not bundled |
| LiDAR | 17 | `LdAK1` | `LdMid360` `35.01.0111` + `LdAK1` `PS2601152a...` | None on VP |

## 7. Kinematics Summary (`pkgs/nav/versions/*.cfg`)

`YMNX5R` and `LB2PLX5` ship the exact same 91 `.cfg` files (zero diff, 22 distinct geometry/speed signatures). Key profiles:

| Config family | L x W (m) | Track (m) | Wheel r (m) | Rot. center (m) | Blade W (m) | Height (mm) | Stereo base (m) | Max mow v (m/s) | Notes |
|---|---|---|---|---|---|---|---|---|---|
| `MN26002_LIDAR` / `MN26003` | `0.555 x 0.4158` | `0.30` | `0.085` | `0.175` | `0.22` | `25..100` | `0.0` (calib: `0.0702`) | `1.0` (app: `0.6`) | YUKA mini 2 LiDAR; `15.0 kg` |
| `MN26001_VISION` | `0.555 x 0.4158` | `0.30` | `0.17` (likely dia. typo) | `0.175` | `0.22` | `25..100` | `0.08` | `1.0` | YUKA mini 2 Vision; `15.0 kg` |
| `MN23101..23104` | `0.52 x 0.3934` | `0.34335` | `0.10` | `0.17` | `0.20` | app `20..60` / H `50..90` | `0.00` | `0.6` | YUKA mini Vision |
| `MN23201..23205` | `0.5238 x 0.4138` | `0.34335` | `0.10` | `0.17` | `0.20` | app `55` (fixed in form) | `0.072` | `0.6` | YUKA LiDAR |
| `MN10001` / `MN10101` | `0.52 x 0.3934` | `0.34335` | `0.10` | `0.17` | `0.20` | app `20..60` | `0.08` | `0.6` | EzMow 350/500/800 |
| `HM432*` (std / H) | `0.59 x 0.49` | `0.34` | `0.085` | `0.17` | `0.20` | `20..65` / H `55..100` | `0.065` | `0.6` | LUBA mini 2 AWD LiDAR |
| `HM434SE*` | `0.59 x 0.49` | `0.34` | `0.085` | `0.17` | `0.20` | `20..65` | `0.0792` | `0.6` | LUBA mini AWD Vision |
| `LUBA2_PRO_AWD_*` (X3 `HM441`) | `0.69 x 0.52` | `0.35` | unset (`0.085`) | `0.215` | `0.37` | `30..70` / NA `60..100` | `0.09` | `0.8` (3000X) / `1.0` (5/10kX) | App form clamps `0.6` / `0.8` |
| `LUBA2_AWD_3000` (X3) | `0.69 x 0.52` | `0.35` | unset (`0.085`) | `0.215` | `0.37` | `30..70` / H `60..100` | `0.09` | `0.6` | Legacy LUBA 2 AWD |
| `LUBA2_AWD_LIDAR_*` (X5 `HM442`) | `0.69 x 0.52` | `0.34` | `0.085` | `0.215` | `0.40` | `30..70` / H `60..100` | `0.07` | `1.0` | LUBA 3 AWD; app form `25..70` / H `55..100` |
| `HM43501..43507` | `0.6347 x 0.47` | `0.366` | `0.095` | `0.204` | `0.35` | `25..95` | `0.08` | `0.6` | Distinct `17.0 kg` chassis (not `HM442`) |
| `HM436_TARU_*` | `0.6596 x 0.587` | `0.387` | `0.10` | `0.223` | `0.35` | `20..90` | `0.08` | `1.0` | Taru LiDAR; `18.0 kg` |
| `HM610_3000` / `6000` | `0.706 x 0.561` | `0.402` | `0.095` | `0.225` | `0.428` | `25..95` | `0.08` | `1.0` (app: `1.2`) | LUBA 4 AWD; `23.66 kg` (2-knife variant `W=0.606`) |
| `HM610_12000` (3-knife) | `0.706 x 0.650` | `0.402` | `0.095` | `0.225` | `0.53` | `25..80` | `0.08` | `1.0` (app: `1.2`) | LUBA 4 AWD 12000; `28.0 kg` |
| `HM620_2000..8000` | `0.753 x 0.570` | `0.402` | `0.095` | `0.25` | `0.44` | `35..95` (AU/EU `100`) | `0.08` | `1.0` | `31.0 kg` heavy platform |
| `CM900A01` / `CM901` | `1.0 x 0.791` | `0.58` | unset | `0.40` | `0.63` | `10..85` / `25..100` | `0.10` | `2.0` | Commercial mower; `leaveDockDis=1.8` |

### Key Clarification: `HM442` vs `HM435`

`mower_lidar_mapping/config/config.yaml` inside `APP-HM442` explicitly sets `project_type: HM442`, and `system_io` embeds `LB2PLX5MidWare` and `uY54W5rM8YH`. Cross-referencing `device_configuration_form.json` and `product_params-all.json` confirms that `LUBA2_AWD_LIDAR_*` (`0.69 x 0.52 m`, `0.40 m` blade) corresponds to production **LUBA 3 AWD (`HM442` / `VA`)**, whereas `HM435` (`0.6347 x 0.47 m`, `0.35 m` blade, `17.0 kg`) is a separate chassis. Previous `models.rs` entries had assigned `HM435` dimensions to `LUBA3_AWD`; `LUBA3_AWD` now reflects the verified `HM442` / `LB2PLX5` configuration.

## 8. Product Keys and `intMod` Mapping

| Profile slug | `middleware_id` | Aliyun / MaIoT `product_keys` | Notable `intMod` codes |
|---|---|---|---|
| `yuka-mini2-800-lidar` | `YMNX5RMidware` | `5BMtap5Q3Yq`, `a1OWGO8WXbh`, `a1s6znKxGvI` | `103`, `118`, `120`, `136`, `162`, `HM020060YKMNL10` |
| `yuka-mini-vision` | `YMNX5RMidware` | `USpE46bNTC7`, `a1jFe8HzcDb`, `a16cz0iXgUJ`, `pdA6uJrBfjz`, `8xMGQS6DESC`, `a1biqVGvxrE`, `a1BqmEWMRbX` | `135`, `HM020080YKMINI05..09`, `HM020080YKMINIV07..09` |
| `yuka-lidar` | `MN101X5Midware` | `rBGTwYhfhyY`, `NnbeYtaEUGE` | `100`, `117`, `MN23201..23205` |
| `luba-mini2-awd-lidar` | `LMNX5AMidWare` | `CDYuKXTYrSP`, `a1YbcqQYFv2`, `FpstPz2SpwH`, `a1jDMfG2Fgj`, `a1vtZq9LUFS` | `56`, `70`, `106`, `129..133`, `149`, `HM020065LB2MINIAWD*` |
| `luba2-awd-x3` | `LB2PX3Midware` | `ATyVu9QkAdX`, `a1pHsTqyoPR`, `a1mb8v6tnAa` | `HM030070LB2PAWD{30,50,100}OMNI`, `HM060100LB2PAWD{30,50,100}OMNIH` |
| `luba3-awd` | `LB2PLX5MidWare` | `uY54W5rM8YH`, `a1Ce85210Be`, `a1BBOJnnjb9` | `61..68`, `91`, `104`, `107..116`, `119`, `121..124`, `146..148`, `HM025070LB2PAWDL*OMNI` |
| `luba2-awd-lidar` | `LB2PLX5MidWare` | `uY54W5rM8YH`, `a1Ce85210Be`, `a1BBOJnnjb9` | Alias for `LB2PLX5` pre-release naming (`LUBA2_AWD_LIDAR_*`) |
| `luba4-awd` | `LB4RK3576MidWare` | Unconfirmed (none in APK 2.3.8.201 tables) | `137`, `138`, `139`, `143`, `144` |

## 9. RTK Reference Base Stations

| Slug | Model codes | MCU / SoC | GNSS chip | Radio link | Product keys | USB baud |
|---|---|---|---|---|---|---|
| `rtk0001-luba1` | `RTK0001`, `HMRTKV1`, `RtkRefStationV1`, `RTK1` | `STM32G070 / STM32G071` | Unicorecomm `UM980` | E22 LoRa (sub-GHz ISM) | `a1qXkZ5P39W`, `a1Nc68bGZzX` | Unconfirmed |
| `rtk310-mn320` | `RTK310`, `RTK300`, `RTK301`, `MN320`, `HMRTKV2`, `SolarRtkV2` | `ESP32-S3` | Unicorecomm `UM960E` | Sub-GHz ISM LoRa | `a1wIIUUdAMX`, `a1mGLcddn4u`, `a1NfZqdSREf`, `a1ZuQVL7UiN` | Unconfirmed |
| `rtk3-rbs03` | `RBS03`, `RBS03A0`, `RBS03A1`, `RBS03A2`, `RTK3` | STM32 + LoRa RF (exact rev. unconfirmed) | Unicorecomm `UM960 / UM980` | 25-ch FHSS LoRa (SF7, 250 kHz BW, CR 4/5, sync `0x12`, preamble 16, 1.0 MHz step, 600 ms dwell / 15 s cycle, RTCM3 + CRC16/MODBUS) | `a1wIIUUdAMX`, `a1mGLcddn4u` | Unconfirmed |
