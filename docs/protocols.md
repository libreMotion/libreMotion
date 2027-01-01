# Protocols and IPC Specification (Firmware 2.3.30.39)

All findings below are derived strictly offline from the unpacked Yuka Mini 2 firmware (`2.3.30.39`) under `firmware/stock/2.3.30.39/unpacked-bins/`. Verified disassembly facts are separated from unverified fields.

## 1. Serialization Overview

| Binary | Serialization | Notes |
| --- | --- | --- |
| `agilex_navigation` | Full `libprotobuf.so.31` | 2 embedded `FileDescriptorProto`s recovered losslessly (`service_enum.proto`, `work_service.proto`) |
| `mower_lidar_mapping` | Links `libprotobuf.so.31` | Delegates descriptors to `libmower_lidar_mapping_lib.so` (not present in `unpacked-bins/app/`) |
| `libagl_capi.so` (identical to `libmsgbus.so`, SHA-256 `482dc15d5a2a6763089757dbc9a765369169336588ad6bfe2574d8f2cfafee34`) | nanopb + CycloneDDS + libcson | 292 nanopb `*_msg` descriptors recovered structurally into `proto/vendor/luba_nanopb.proto`; 137 CycloneDDS topic entries |
| `mcuproxy`, `imu`, `lidar`, `system_io`, `embed_service`, `multimedia` | `libagl_capi.so` (nanopb/DDS/cson) | Do not link `libprotobuf` |

Recovered `.proto` files under `proto/vendor/` (`service_enum.proto`, `work_service.proto`, `luba_nanopb.proto`) compile cleanly with `protoc -I proto/vendor --descriptor_set_out=/dev/null proto/vendor/*.proto`.

## 2. `libmsgbus` Framing

### 2.1 Internal `msg_t` Structure (24 bytes / `0x18`)

Verified in `libagl_capi.so` (`msg_frame_encap` at `0x46bb4`, decap helper at `0x46d20`, local Unix encap at `0x47680`):

| Offset | Type | Field | Notes |
| --- | --- | --- | --- |
| `0x00` | `uint8_t` | `ctrl` | Control byte (see `0xfe` forwarding note below) |
| `0x01` | `uint8_t` | `type` | Message type ID |
| `0x02` | `uint8_t` | `src` | Source module ID |
| `0x03` | `uint8_t` | `dst` | Destination module ID |
| `0x04` | `uint16_t` | `len` | Payload length (LE) |
| `0x08` | `uint64_t` | `data_or_ptr` | Inline payload if `dyn_data == 0 && len <= 4`, otherwise heap pointer |
| `0x10` | `uint8_t` | `flags0` | bit0: `highprio`, bit1: `nowait`, bit2: `dyn_data` |
| `0x11` | `uint8_t` | `flags1` | bit0: `req`, bit1: `resp`, bit2: `seqs` |
| `0x12` | `uint16_t` | `seq` | Sequence number (LE) |

### 2.2 Serial / UART Wire Frame (`msg_frame_encap` at `0x46bb4`)

Total frame length is `len + 12` bytes:

| Byte offset | Size | Field | Encoding / Notes |
| --- | --- | --- | --- |
| `0..1` | 2 | Magic | `0x5AA5` little-endian (`0xA5, 0x5A`) |
| `2` | 1 | `dst` | `msg_t+0x03` |
| `3` | 1 | `src` | `msg_t+0x02` |
| `4` | 1 | `ctrl` | `msg_t+0x00` |
| `5` | 1 | `type` | `msg_t+0x01` |
| `6..7` | 2 | `len` | Payload length, little-endian |
| `8..9` | 2 | `seq` | Sequence number, little-endian |
| `10..10+len-1` | `len` | `payload` | Raw payload bytes |
| `10+len..11+len` | 2 | `crc16` | CRC-16/MODBUS over bytes `[0 .. 10+len-1]`, little-endian |

`CRC16_MODBUS` (`0x45b50`, verified by disassembly): initial value `0xFFFF`, input byte bit-reflection (`InvertUint8`), polynomial `0x8005` (reflected `0xA001`), output 16-bit reflection (`InvertUint16`), `xorout = 0x0000`.

Routing note (`msg_frame_deliver_process` at `0x469bc`): when `ctrl == 0xFE`, `libmsgbus` byte-swaps (`rev16`) the `src`/`dst` pair, sets the `seqs` flag, and forwards asynchronously via `msgbus_async_send`.

### 2.3 Local Unix Domain Socket Framing (`msg_local_unix_frame_encap` at `0x47680`)

- Socket type: `AF_UNIX`, `SOCK_DGRAM`, `SO_SNDTIMEO = 3s`, `FD_CLOEXEC`.
- Library limits: max 20 Unix ports, max 2 UART ports (`msgbus_port_local_unix_init` at `0x47ca4`).
- Wire format: raw 24-byte `msg_t` header immediately followed by `len` payload bytes (no `0xA5 0x5A` magic and no CRC-16).
- Path note: `libagl_capi.so` passes `rx_unix_path` and `tx_unix_path` verbatim to `bind()`/`sendto()` without prepending `/tmp/`. In `app/startup/init.sh`, no `cd` is executed before calling `start_agl_application.sh`, and `start_lidar` / `start_sensors` do not `cd` either, so relative `*.unix_domain` names resolve against each process's working directory at launch (not hardcoded to `/tmp/` by `libmsgbus`).

## 3. Transport Settings (`mcu_proxy/cfg/`)

### 3.1 UART Ports (`msgbus_cfg.json`, `msgbus_port_uart_init` at `0x482d4`)

Both UART ports use 8N1 raw mode with `O_NONBLOCK` cleared (blocking reads). Supported termios baud rates in `libagl_capi.so` span `9600` to `4000000` (including `B1152000 = 0x1009` and `B4000000 = 0x100f`).

| Port name | Device | Baud | `vmin` | `vtime` | `tx_mtu` | `rx_mtu` |
| --- | --- | --- | --- | --- | --- | --- |
| `mcu-log` | `/dev/ttyS3` | `1152000` | `16` | `1` | `2048` | `2048` |
| `mcu-data` | `/dev/ttyS2` | `1152000` | `1` | `0` | `2048` | `2048` |

### 3.2 UDP Ports

- `msgbus_cfg.json` (`pcfdt`): UDP peer `192.168.2.100`, `rx_port = 9001`, `tx_port = 9000`, `tx_mtu = rx_mtu = 5120`.
- `mcu_udp.json` (`nav_debug`, disabled with `is_open: 0`): `rx_port = 14001`, `msg_type = 167`, `rx_mtu = 100`.

### 3.3 `mcuproxy` Unix Domain Socket Peers

| Port name | `rx_unix_path` | `tx_unix_path` | MTU (tx/rx) |
| --- | --- | --- | --- |
| `fota` | `fota2mcu-proxy.unix_domain` | `mcu-proxy2fota.unix_domain` | `5120 / 5120` |
| `socfdt` | `socfdt2mcu-proxy.unix_domain` | `mcu-proxy2socfdt.unix_domain` | `2048 / 2048` |
| `system_io` | `systemio2mcu-proxy.unix_domain` | `mcu-proxy2systemio.unix_domain` | `2048 / 2048` |
| `embed_service` | `embed_service2mcu-proxy.unix_domain` | `mcu-proxy2embed_service.unix_domain` | `2048 / 2048` |
| `navigation` | `navigation2mcu-proxy.unix_domain` | `mcu-proxy2navigation.unix_domain` | `2048 / 2048` |
| `socdebug` | `socdebug2mcu-proxy.unix_domain` | `mcu-proxy2socdebug.unix_domain` | `2048 / 2048` |
| `sensor_proxy` | `sensor2mcu-proxy.unix_domain` | `mcu-proxy2sensor.unix_domain` | `2048 / 2048` |
| `multimedia` | `multimedia2mcu-proxy.unix_domain` | `mcu-proxy2multimedia.unix_domain` | `2048 / 2048` |
| `lidar_driver` | `lidar2mcu-proxy.unix_domain` | `mcu-proxy2lidar.unix_domain` | `5120 / 5120` |
| `data_trace` | `data_trace2mcu-proxy.unix_domain` | `mcu-proxy2data_trace.unix_domain` | `5120 / 5120` |
| `stress_test` | `stresstest2mcu-proxy.unix_domain` | `mcu-proxy2stresstest.unix_domain` | `2048 / 2048` |
| `gnss_service` | `gnss_service2mcu-proxy.unix_domain` | `mcu-proxy2gnss_service.unix_domain` | `2048 / 2048` |

`to_host` destinations handled by `mcuproxy`: `SOC_MODULE_PROXY_LOG`, `SOC_MODULE_PROXY_DATA`, `MODULE_PERCEPTION`.

## 4. Module ID Table (`libagl_capi.so` at `0x7cb20`)

Complete 61-entry table (`0x00..0x3C`):

| ID | Hex | Name | Route in `mcuproxy` |
| --- | --- | --- | --- |
| 0 | `0x00` | `ESP32_DEVICE` | `mcu-log` |
| 1 | `0x01` | `MSGBUS_DEV_MC_MCU` | `mcu-data` |
| 2 | `0x02` | `LEFT_MOTOR` | `mcu-data` |
| 3 | `0x03` | `RIGHT_MOTOR` | `mcu-data` |
| 4 | `0x04` | `BASE_STATION_RTK` | `mcu-data` |
| 5 | `0x05` | `DEVICE_RTK` | `mcu-data` |
| 6 | `0x06` | `MCU_USB_HOST` | |
| 7 | `0x07` | `MOBILE_APP` | `system_io` |
| 8 | `0x08` | `IOT_SERVER` | `system_io` |
| 9 | `0x09` | `BMS_DEVICE` | `mcu-data` |
| 10 | `0x0a` | `SOC_MODULE_PROXY_LOG` | host (`mcuproxy`) |
| 11 | `0x0b` | `SOC_MODULE_PROXY_DATA` | host (`mcuproxy`) |
| 12 | `0x0c` | `SOC_MODULE_FOTA` | `fota` |
| 13 | `0x0d` | `SOC_MODULE_PDT` | `socfdt` |
| 14 | `0x0e` | `PC_MODULE_PDT` | `pcfdt` |
| 15 | `0x0f` | `SOC_EMBED_SYS` | `system_io` |
| 16 | `0x10` | `SOC_MODULE_BLACKBOX` | |
| 17 | `0x11` | `MODULE_NAVIGATION` | `navigation` |
| 18 | `0x12` | `MODULE_LOCALIZATION` | |
| 19 | `0x13` | `MODULE_PERCEPTION` | host (`mcuproxy`) |
| 20 | `0x14` | `STM32_LORA` | `mcu-data` |
| 21 | `0x15` | `SOC_MODULE_MULTIMEDIA` | `multimedia` |
| 22 | `0x16` | `MSGBUS_DEV_COLLECTOR_MOTOR` | `mcu-data` |
| 23 | `0x17` | `MSG_DEV_PMU` | `mcu-data` |
| 24 | `0x18` | `MSG_DEV_KEYBD` | `mcu-data` |
| 25 | `0x19` | `MSG_DEV_BMS_BAK` | `mcu-data` |
| 26 | `0x1a` | `SOC_SENSOR_SYS` | `sensor_proxy` |
| 27 | `0x1b` | `SOC_MODULE_PDTLOG` | `socfdt` |
| 28 | `0x1c` | `MCU_MODULE_PDTLOG` | `mcu-log` |
| 29 | `0x1d` | `IOT_CTRL` | |
| 30 | `0x1e` | `LIDAR_E1` | `lidar_driver` |
| 31 | `0x1f` | `SOC_MODULE_EMBED_SERVICE` | `embed_service` |
| 32 | `0x20` | `MNET_4G` | |
| 33 | `0x21` | `FOURTH_MOTOR` | `mcu-data` |
| 34 | `0x22` | `LIDAR` | `lidar_driver` |
| 35 | `0x23` | `SOC_SENSOR_CAM_SYS` | |
| 36 | `0x24` | `LIDAR_AGILEX` | |
| 37 | `0x25` | `LIDAR_AGILEX_TURRET` | |
| 38 | `0x26` | `FIFTH_MOTOR` | `mcu-data` |
| 39 | `0x27` | `SIXTH_MOTOR` | `mcu-data` |
| 40 | `0x28` | `SOC_DATA_TRACE_SERVICE` | `data_trace` |
| 41..49 | `0x29..0x31` | (empty) | |
| 50 | `0x32` | `LIDAR_AGILEX_MONITOR` | |
| 51 | `0x33` | `CAN2_VIRTUAL_DEV` | |
| 52 | `0x34` | `CAN1_VIRTUAL_DEV` | |
| 53 | `0x35` | `MSG_DEV_BAT_CTRL` | |
| 54 | `0x36` | (empty) | |
| 55 | `0x37` | `SEVENTH_MOTOR` | `mcu-data` |
| 56 | `0x38` | `SOC_MODULE_MAMO_GNSS` | `gnss_service` |
| 57 | `0x39` | `EIGHTH_MOTOR` | |
| 58 | `0x3a` | `CALIBRATION` | |
| 59 | `0x3b` | (empty) | |
| 60 | `0x3c` | `STRESS_TEST` | `stress_test` |

## 5. `mcuproxy` Message Types

### 5.1 Built-in Handlers (`mcuproxy`)

| `msg_type` | Hex | Handler behavior (verified) |
| --- | --- | --- |
| 3 | `0x03` | Factory reset + reboot (`0x402f20`: runs `touch /usr/config/format_userdata`, `sync`, `sleep(1)`, `reboot`) |
| 37 | `0x25` | FOTA control (`type == 4` prepare, `type == 5` exit, calls `msg_tx_clr_filter`) |
| 43 | `0x2b` | MCU log handler (`0x403960`) |
| 52 | `0x34` | MCU handshake responder (`0x4043a4`, logs `ack_mcu_handshake_request.`) |
| 161, 162, 163, 174 | `0xa1`, `0xa2`, `0xa3`, `0xae` | Timestamped DDS forwarder (`0x4035f4`): reads tick from `/dev/efd0` mmap (`0x403500`), checks jump > 10.0 against payload `double` timestamp for `0xa2`, logs `sensor ts_normal:%lu, zero:%lu, errors:%lu.` |
| 206 | `0xce` | Ping/pong responder (`0x4031a0`) |
| 207 | `0xcf` | `io_map` forwarder (`0x402f60`): packs `{dir=1, ctrl, type, ptr, len}` and calls `0x402840` |
| 240 | `0xf0` | Navigation `LubaMsg` nanopb decoder (`0x4032b0`): allocates `0x8178` bytes, calls `pb_decode_from_pbbuf`, checks nav command `0x33` at `+0x20` |

### 5.2 `io_map.json` Bridge Entries

Direction `1` = DDS to MCU, direction `2` = MCU to DDS. All entries have `timeout_ms: 0`.

| DDS Topic | `msg_type` | Hex | Direction |
| --- | --- | --- | --- |
| `raw_rtk_signal` | 166 | `0xa6` | 2 (MCU -> DDS) |
| `chassis_state` | 169 | `0xa9` | 2 (MCU -> DDS) |
| `chassis_ctrl_cmd` | 170 | `0xaa` | 1 (DDS -> MCU) |
| `wheel_odom_data` | 174 | `0xae` | 2 (MCU -> DDS) |
| `error_code_to_app` | 78 | `0x4e` | 2 (MCU -> DDS) |
| `chassis_simulation_data` | 79 | `0x4f` | 2 (MCU -> DDS) |
| `audio_play` | 80 | `0x50` | 2 (MCU -> DDS) |
| `maintain_data` | 185 | `0xb9` | 2 (MCU -> DDS) |
| `chassis_wheel_pos_data` | 173 | `0xad` | 2 (MCU -> DDS) |
| `lora_info` | 188 | `0xbc` | 2 (MCU -> DDS) |
| `led_control_yuka` | 216 | `0xd8` | 1 (DDS -> MCU) |
| `ins_pos` | 211 | `0xd3` | 1 (DDS -> MCU) |
| `headlamp_ctrl_multimode` | 175 | `0xaf` | 1 (DDS -> MCU) |
| `ahrs_pos` | 211 | `0xd3` | 1 (DDS -> MCU) |
| `localization_data_local` | 91 | `0x5b` | 1 (DDS -> MCU) |
| `chassis_status` | 88 | `0x58` | 1 (DDS -> MCU) |
| `perception_person_result` | 94 (92 in `2.3.30.39`) | `0x5e` | 1 (DDS -> MCU) |

Note: `ins_pos` and `ahrs_pos` share both `msg_type = 211` and descriptor `ins_pos_t_desc`.

## 6. CycloneDDS Configuration and Struct Layouts

### 6.1 Domain / Multicast Mapping (`app/startup/cyclonedds.xml`)

- Network interface: loopback (`lo`), `AllowMulticast = true`.
- Receive socket buffer minimum: `SocketReceiveBufferSize min="100MB"`.
- Discovery multicast group: `239.255.0.2`.
- Topic partitions: 136 `NetworkPartition` entries spanning `239.255.1.1` through `239.255.1.136`, mapped by `.topic_name` tag.
- `libagl_capi.so` topic descriptor table (`0x75ec8..0x76ff0`, stride 32 bytes) contains **137** topic entries.

### 6.2 Verified Topic Descriptor Layouts (`libagl_capi.so`)

Layouts are decoded directly from CycloneDDS `m_ops` arrays (`DDS_OP_ADR = 0x01`, `FP = 0x02`, `SGN = 0x04`). Field names are not retained in CycloneDDS C descriptors; named fields below are marked only where cross-verified against binary code (e.g. `imu`).

| Topic | Descriptor symbol (`typename`) | Size (align) | Exact field layout (byte offset: type) |
| --- | --- | --- | --- |
| `chassis_ctrl_cmd` | `chassis_data_t_desc` (`chassis::data_t`) | 128 (1) | `0x00`: opaque `uint8_t[128]` in DDS; inner fields verified in `agilex_navigation` (see section 6.3) |
| `chassis_state` | `chassis_data_t_desc` (`chassis::data_t`) | 128 (1) | `0x00`: opaque `uint8_t[128]` in DDS; inner fields verified in `agilex_navigation` / `embed_service` (see section 6.3) |
| `wheel_odom_data` | `sensor_wheel_odom_data_t_desc` (`sensor::wheel_odom_data_t`) | 80 (8) | `0x00`: `double` `timestamp_s`, `0x08`: `uint64_t` `seq`, `0x10`: `double` `linear_vel_mps` (body FLU `+X`), `0x18`: `double` `angular_vel_radps` (body FLU `+Z`), `0x20..0x37`: 3x `double` integrated odom `(x, y, z)`, `0x38..0x4f`: 3x `double` attitude fields (verified in `SocRunSlam::WheelOdomCallback` `0x1e850`, `DeadReckoning::WheelOdomCallback` `0x1a7770`, and `lidar` `0x40c0f0`) |
| `dds_imu` | `imu_data_t_desc` (`imu::data_t`) | 72 (8) | `0x00`: `double` temp (degC), `0x08`: `double` accel_y, `0x10`: `double` -accel_x, `0x18`: `double` accel_z, `0x20`: `double` gyro_y, `0x28`: `double` -gyro_x, `0x30`: `double` gyro_z, `0x38`: `double` stamp (`tick * 0.001`), `0x40`: `uint32_t` seq (verified against `imu` at `0x401300`) |
| `lidar_data` | `sensor_proxy_desc` (`sensor_proxy`) | 1164040 (1) | `0x00`: opaque `uint8_t[1164040]`, matching `sizeof(sensor_pointcloud_data_t)` |
| (pointcloud type) | `sensor_pointcloud_data_t_desc` (`sensor_pointcloud_data_t`) | 1164040 (8) | `0x00`: `double`, `0x08`: `double`, `0x10`: `uint32_t`, `0x14`: `uint32_t`, `0x18`: `uint8_t`, `0x20`: `sensor_point_data_t[48500]` (each 24B: `0x00`: `double`, `0x08`: `float`, `0x0c`: `float`, `0x10`: `float`, `0x14`: `uint8_t`, `0x15`: `uint8_t`, `0x16`: `uint16_t`), `0x11c300`: `uint8_t`, `0x11c301`: `uint8_t` |
| `localization_data` | `localization_state_t_desc` (`localization_state_t`) | 160 (8) | `0x00..0x70`: 15x `double`, `0x78..0x7a`: 3x `uint8_t`, `0x7c`: `uint32_t`, `0x80..0x98`: 4x `double` |
| `localization_data_local` | `local_localization_state_t_desc` (`local_localization_state_t`) | 120 (8) | `0x00..0x68`: 14x `double`, `0x70`: `uint8_t` |
| `nav_state` | `nav_state_data_t_desc` (`nav_state_data_t`) | 80 (8) | `0x00..0x03`: 4x `uint8_t`, `0x04..0x0c`: 3x `float`, `0x10..0x20`: 3x `double`, `0x28..0x29`: 2x `uint8_t`, `0x30`: `uint64_t`, `0x38`: `float`, `0x3c..0x3e`: 3x `uint8_t`, `0x40`: `uint32_t`, `0x44..0x45`: 2x `uint8_t`, `0x48`: `double` |
| `map_cover_state` | `map_covered_state_t_desc` (`map_covered_state_t`) | 1664 (8) | `0x00`: `uint64_t`, `0x08`: `uint64_t`, `0x10`: `uint16_t`, `0x12`: `uint16_t`, `0x14`: `uint8_t`, `0x18..0x2c`: 6x `float`, `0x30`: `uint8_t`, `0x38`: `zone_finished_state_t[100]` (elem 16B: `0x00`: `uint64_t`, `0x08`: `uint8_t`), `0x678`: `float`, `0x67c`: `float` |
| `led_control_yuka` | `mul_led_t_desc` (`mul_led_t`) | 16 (4) | `0x00..0x02`: 3x `uint8_t`, `0x04`: `int32_t`, `0x08`: `int32_t`, `0x0c`: `int32_t` |
| `audio_play` | `mul_audio_t_desc` (`mul_audio_t`) | 4 (4) | `0x00`: `int32_t` |
| `error_code_to_app` | `system_error_code_t_desc` (`system_error_code_t`) | 4 (4) | `0x00`: `int32_t` |
| `chassis_simulation_data` | `chassis_simulation_data_t_desc` (`chassis::simulation_data_t`) | 12 (2) | `0x00..0x07`: 8x `uint8_t`, `0x08`: `int16_t`, `0x0a`: `int16_t` |
| `ins_pos` / `ahrs_pos` | `ins_pos_t_desc` (`ins::pos_t`) | 72 (8) | `0x00..0x38`: 8x `double`, `0x40..0x42`: 3x `uint8_t`, `0x44`: `uint32_t` |
| `raw_rtk_signal` | `sensor_rtk_signal_t_desc` (`sensor::rtk_signal_t`) | 24 (8) | `0x00`: `double`, `0x08..0x12`: 11x `uint8_t` |
| `maintain_data` | `maintain_data_t_desc` (`maintain_data_t`) | 24 (8) | `0x00`: `double` `mileage_m`, `0x08`: `uint32_t` `mowing_time_sec` (divided by `3600.0` for hours), `0x0c`: `uint16_t` `bat_cycles`, `0x0e`: `uint16_t` `bat2_cycles`, `0x10`: `uint32_t` (unverified name, passed to `emb 0x44d690` arg0), `0x14`: `uint32_t` (unverified name, arg1); verified at `embed_service` `0x44a668..0x44a70c` and format string `0x62c710` |
| `lora_info` | `lora_info_t_desc` (`lora_info_t`) | 20 (4) | `0x00..0x10`: 5x `uint32_t` |
| `chassis_wheel_pos_data` | `wheel_pos_data_t_desc` (`wheel_pos_data_t`) | 12 (2) | `0x00..0x0a`: 6x `uint16_t` |
| `headlamp_ctrl_multimode` | `headlamp_t_desc` (`headlamp_t`) | 1 (1) | `0x00`: `uint8_t` (brightness `0` = OFF, `100` = ON) |

Note on headlamp actuation (verified in `multimedia` / `headlamp_server.c` `0x407400..0x4079f4`): stock drives **both** Horizon X5 SoC GPIO `355` (`0x163`, `ls_gpio1` / `gpio@34130000`, `/sys/class/gpio/gpio355/value = "1" | "0"`) and the `headlamp_ctrl_multimode` (`msg_type = 0xAF`) MCU UART frame (`src = SocProxyData`, `dst = McMcu`, `sub_cmd = 0`, 1-byte payload `100` ON / `0` OFF). `libreMotion` mirrors both paths and auto-enables headlights while driving when the AE-normalized `SC132GS` ambient score falls below threshold.
| `chassis_status` | `system_fusion_state_t_desc` (`system_fusion_state_t`) | 8 (4) | `0x00`: `int32_t`, `0x04`: `int32_t` |
| `perception_person_result` | `person_result_t_desc` (`person_result_t`) | 16 (8) | `0x00`: `double`, `0x08`: `uint8_t`, `0x0c`: `float` |

### 6.3 Verified Inner Layouts for `chassis_state` and `chassis_ctrl_cmd`

All multi-byte fields are little-endian. `chassis_state` (`msg_type = 0xa9`, MCU -> DDS) was recovered from `agilex_navigation` (`0x646d50` copies the first `0x46` = 70 bytes; `0x501668..0x5018bc` and `0x492764..0x4928e0` unpack them) and `embed_service` (`0x4159b0`, `0x43bd90`, `0x44a5c0`, `0x450e14`, `0x471f64`).

| Byte offset | Type | `chassis_state` field | Verification status |
| --- | --- | --- | --- |
| `0x00` | `uint8_t` | Ready/flag byte | Stored at `embed_service` `0x720aa8` (exact enum name unverified) |
| `0x01..0x08` | `double` | `timestamp` | Copied in `embed_service` `0x44a63c` |
| `0x09` | `uint8_t` | Status byte (candidate `sys_status`) | Checked for `1`/`2` in `embed_service` `0x417040` (exact name unverified) |
| `0x0a` | `uint8_t` | `lock_state` bitfield | Verified (`nav 0x50176c..0x5017b0`, string `0x864e48`): bit0 `StopKeyPressed`, bit1 `StopKeyPressing`, bit2 `SafeKeyNotInserted`, bit3 `ChassisLifted`, bit4 `ChassisTilted`, bit5 `ChassisRollover`, bit6 `SafeBracketUninstalled` |
| `0x0b..0x12` | `double` | `rc_lin` (linear velocity) | Verified (`nav 0x646e8c`, string `0x87cd30`: `"Info:current rc_lin %f,rc_ang %f"`) |
| `0x13..0x1a` | `double` | `rc_ang` (angular velocity) | Verified (`nav 0x646e94`, string `0x87cd30`) |
| `0x1b..0x20` | 6 bytes | Opaque | Copied in `0x1b` 8-byte chunk; not named |
| `0x21` | `uint8_t` | `blade_motor_state` | Verified (`nav 0x50173c..0x50175c`) |
| `0x23` | `uint8_t` | `cut_height` | Verified (`embed_service` `0x44a5e0` -> `0x44d5c0` `set_system_cut_height`) |
| `0x25, 0x26, 0x28, 0x29` | `uint8_t` | Status/flag bytes | Forwarded to `embed_service` `0x44c2d0`, `0x44dfc0(8/9)`, `0x44eea4` (exact names unverified) |
| `0x2a` | `uint8_t` | `battery_val` | Verified (`embed_service` `0x44a5c8` -> `0x44d470` `set_system_battery_Val`) |
| `0x2b` | `uint8_t` | `charge_state` | Verified (`embed_service` `0x44a5d0` -> `0x44d3e0` `set_system_charge_State`) |
| `0x2d..0x2e` | `uint8_t[2]` | Rear dock IR receiver flags (`ir: %d %d`) | Verified (`nav 0x49287c`, swapped when machine type == 3, and `embed_service` `0x43bda4` self-check `0x1c`) |
| `0x2f..0x36` | `uint16_t[4]` | Raw rear dock IR readings | Loaded at `nav 0x4928d4..0x4928e0` in `CMotionDockIR` |
| `0x39` | `uint8_t` | Status byte | Stored at `embed_service` `0x72e170` and `0x7245f8+0x13a` (name unverified) |
| `0x3a` | `uint8_t` | `bumper_flags` | Verified (`nav 0x492798..0x4927b0`): bit0 and bit4 are bumper triggers |
| `0x3d` | `uint8_t` | Flag byte | Passed to `embed_service` `0x44dfc0(0, val)` (name unverified) |
| `0x3f` | `int8_t` | Signed byte | Read via `ldrsb` at `nav 0x5017ec` (name unverified) |
| `0x40` | `uint8_t` | `charge_mos_state` | Verified (`nav 0x5016d0..0x50171c`) |
| `0x41` | `uint8_t` | `side_blade_motor_state` | Verified (`nav 0x501840..0x501890`) |
| `0x42` | `uint8_t` | `battery_heat_flag` | Verified (`embed_service` `0x44a5d8` -> `0x44d514` `set_system_battery_heat_flag`) |
| `0x43` | `uint8_t` | `side_blade_motor_state` (2nd) | Verified (`nav 0x501894..0x5018b4`) |
| `0x45` | `uint8_t` | Byte | Read at `nav 0x501804` (name unverified) |
| `0x46..0x7f` | 58 bytes | Opaque | Not copied by `agilex_navigation` |

`chassis_ctrl_cmd` (`msg_type = 0xaa`, DDS -> MCU) was recovered from `agilex_navigation` `0x651060..0x65151c`:

| Byte offset | Type | `chassis_ctrl_cmd` field | Verification status |
| --- | --- | --- | --- |
| `0x00` | `uint8_t` | `enable` | Verified constant `1` (`0x6514a4`) |
| `0x01..0x08` | `double` | `timestamp_ms` | Verified `steady_clock::now() / 1e6` (`0x6510e0`, `0x65147c`) |
| `0x09` (mirrored `0x25, 0x2c`) | `uint8_t` | Actuator gate (`charge_mos_cmd`) | Verified (`nav 0x87e748`, STM32H5 `0x0801cade`): when `mode_0f == 1`, `0` zeroes `cmd_0a` (cutter gate); stock sets `0` idle, `1` active |
| `0x0a` | `uint8_t` | `cutter_work_cmd` | Verified (`ActuatesDriver setCutterModuleWorkCmd`, `0` = OFF, `1` = ON) |
| `0x0b` (mirrored `0x0d, 0x20`) | `uint8_t` | Active velocity-control flag | Verified (`nav 0x65116c`, `0x652090`): `0` idle, `1` active |
| `0x0c` | `uint8_t` | `collect_work_cmd` | Verified (`setCollectModuleWorkCmd`, `0` without sweeper) |
| `0x0e` | `uint8_t` | `unload_work_cmd` | Verified (`setUnloadModuleWorkCmd`, `0` without sweeper) |
| `0x0f` | `uint8_t` | `nav vel_ctrl_enable` | Verified (`STM32H5 0x0801c7ec, 0x0801ca78`): `0` idle permits `set_charge_mos_cmd(1)` at `0x0801cba8`; `1` active velocity control; `2` special mode |
| `0x10..0x17` | `double` | `linear_vel` | Verified, clamped to `[-3.0, +3.0]` m/s (`0x6510c0..0x6510f0`) |
| `0x18..0x1f` | `double` | `angular_vel` | Verified, clamped to `[-3.0, +3.0]` rad/s (`0x6510f4..0x651108`) |
| `0x21..0x22` | `int16_t` | `knife_height_mm` | Verified (`setCutterModuleKnifeHeight`, `20..=70` mm, or `0` uncommanded) |
| `0x23` | `uint8_t` | `(q_590 << 1) \| q_4e0` | Bit 1 is `power_wakeup_flag` (`STM32H5 0x0801d9ae..0x0801d9b6`); stock defaults to `2` (`0x6528fc`) |
| `0x24` | `uint8_t` | Charge-MOS keep-open flag | Verified (`STM32H5 0x0801cb0a`): `0` forces `set_charge_mos_cmd(2)` (`IC_CLOSE -> MOS_CLOSE`); default `1` |
| `0x26` | `uint8_t` | `side_cutter_work_cmd` | Verified (`setSideCutterModuleWorkCmd`, `0` on YUKA mini 2) |
| `0x27..0x2a` | `uint32_t` | `next_schedule_remain_sec` | Verified (`STM32H5 0x08026aa0`), clamped `[0, 0x168e6a00]`; `<= 10799` s overrides smart-charge hold |
| `0x2b` | `uint8_t` | `force_charge_enable` | Verified (`STM32H5 0x08026644`): `1` makes `0x0802eb2c` return `1` and `0x0802bd58` return `0` (overrides smart/valley limits) |
| `0x2d` | `uint8_t` | `edge_work_cmd` | Verified (`setEdgeModuleWorkCmd`, `0` on YUKA mini 2) |
| `0x2e..0x7f` | 82 bytes | Zeroed | Verified (`movi v0.4s, #0` at `0x65146c..0x651518`) |

Additional MCU charging diagnostics and live `/dev/ttyS3` telemetry verified in STM32H5 (`1-MNGMcuH5.bin`):

- `chassis_state[0x40]` (`charge_mos_state` via `0x08026950` -> `[0x20006d38 + 60]`) is `0` when Charge-MOS turn-on is permitted (`0x0803e72c`) and `1` only during the 3-second cooldown timer (`0x08020dd8`).
- `0x78` (`120`, 29 bytes, `0x0803eb90`) and `0x7C` (`124`, 31 bytes, `0x08026be0`) are internal STM32H5 `rp_data_set_binary` DATATRACE record IDs (`0x0803ca94`), not `/dev/ttyS2` `McuFrame` `msg_type`s.
- `/dev/ttyS3` (`mcu-log`, `1152000` baud) carries CRC-16 `McuFrame` packets (`src=0x01, dst=0x0A, msg_type=0x2B`). `sub_cmd=0x00` streams `mcu_system` ASCII text containing `blms_handler` (`BATTERY vol:...,cur:...,soc:...,temperature:...` every 30 s, where `temperature` is degrees C divided by 100) and `CHG:[sc8815_...]` state transitions and register logs; `sub_cmd=0x01` carries `mcu_nav` raw binary data; `sub_cmd=0x02` streams `mcu_rtk` RTK NMEA sentences. After a cold boot, STM32H5 waits for the `mcuproxy` handshake (`0x4038d4..0x4039e8`): request `msg_type=0x2B, sub_cmd=0x01, payload=[0x23]` answered with `src=0x0B, dst=0x01, msg_type=0x2B, sub_cmd=0x01, payload=[0x23]` unlocks `sub_cmd=0x00` `mcu_system` streaming.
- `sc8815_get_charge_state` (`0x0803f370`) returns: `0` off dock, `1` starting, `2` charging (IC enabled), `3` battery heating, `4` peak-valley hold, `5` charge limit/hold on dock (including SC8815 `st0 = 0x40` EOC when the smart BMS blocks charging on a cold `BW_BATTERY_25P_6S2P` pack).

## 7. RoboSense AiryLite (`RSAIRYLITE` / AK1) UART Protocol

### 7.1 Configuration (`app/pkgs/sensor/lidar/ak1_config.yaml`)

- `msg_source: 4`, `lidar_type: RSAIRYLITE` (decoder class `robosense::lidar::DecoderRS0352`)
- UART devices: `PORT_NAME: /dev/ttyS1` (`serial@34070000`), `PORT_NAME2: /dev/ttyS7` (`serial@34060000`)
- Baud rate: `4000000`
- `RS485_PKT_LEN: 104` (`0x68`), `MSOP_ID_LEN: 4`
- MSOP sync header: `0x5A 0xFF 0x55 0xAA`
- `dense_points: false`, `wait_for_difop: false`

### 7.2 Decoder Constants (`lidar` `.data` at `0x470758`, file offset `0x60758`)

- `msop_pkt_len = 104` (`0x0068`), `difop_pkt_len = 337` (`0x0151`)
- `msop_id_len = 4`, `difop_id_len = 4`, both with magic `0x5A 0xFF 0x55 0xAA`
- Float constants at `0x470778`: `DISTANCE_MIN = 0.1` m, `DISTANCE_MAX = 100.0` m, `DISTANCE_RES = 0.005` m, `TEMPERATURE_RES = 0.01`, `RX = 0.0088` m, `RY = 0.0066` m, `RZ = 0.0483` m. At `0x431f50..0x431f64` -> `0x432084`, the decoder precomputes `r_off = sqrt(RX^2 + RY^2) = 0.011` m.
- `BLOCK_TDURATION` at `0x451630`: `0.0001666` s (`166.6` us). Azimuth scale at `0x435a60`: `36000` units per revolution (`0.01` deg per LSB).
- Channel count: 24. The table at `0x44b920` (24 floats: six entries each of `0.0`, `25.0`, `75.0`, `125.0`) is the per-channel **firing time offset in microseconds** (divided by `166.6f` at `0x4329a0`), NOT a vertical angle table. The table at `0x44d6e0` (24 `int32_t` values `68, 67, 65, 64, 62, 62, 61, 59, 57, 57, 55, 54, 52, 51, 50, 48, 47, 46, 45, 43, 42, 41, 39, 38`) is a static **vertical angle correction in `0.01` deg** added to the DIFOP vertical angle at `0x435c34`.
- Base per-channel angles are loaded from the 337-byte DIFOP packet (`ChanAngles::loadFromDifop` at `0x429d90`): `0x52..0x81` = 24 BE `uint16_t` vertical angle magnitudes (`0.01` deg), `0x82..0x84` = vertical sign bitmap (bit set => negate), `0x85..0xb4` = 24 BE `uint16_t` horizontal angle magnitudes (`0.01` deg), `0xb5..0xb7` = horizontal sign bitmap.
- Point projection (`0x435c34..0x435cf0`): `dist = raw14 * 0.005`, `elev = vert_cdeg[ch] + corr[ch]`, `az_base = az_raw + int(time_frac[ch] * block_az_delta)`, `az_ch = az_base + horiz_cdeg[ch]`, `r_xy = dist * cos(elev)`, `x = r_xy * cos(az_ch) + r_off * cos(az_base)`, `y = r_off * sin(az_base) - r_xy * sin(az_ch)`, `z = dist * sin(elev) + RZ`. Channel byte `+2` is verified as intensity (`0x435cc4: ldrb w0, [x2, #0x14]`).

### 7.3 MSOP / IMU / DIFOP Packet Framing (`input_serial_4m.hpp` at `0x421ea8..0x421f50`, `DecoderRS0352` at `0x42e180`, `0x435710`)

All three sensor-to-host AK1 packet types share the 4-byte sync magic `0x5A 0xFF 0x55 0xAA` and do **not** carry `crc16_x25` (`0x40ff60` is used only on host-to-LiDAR commands). Byte `0x05` discriminates packet type and length:

- `0x01`: MSOP point packet (`104` bytes)
- `0x02`: AK1 internal IMU packet (`51` bytes)
- `0x03`: DIFOP calibration angle packet (`337` bytes, angles at `0x52..0xB7`)

Verified MSOP fields (`0x435710..0x435988`):

| Byte offset | Size | Field | Notes |
| --- | --- | --- | --- |
| `0x00..0x03` | 4 | Sync header | `0x5A 0xFF 0x55 0xAA` |
| `0x04..0x05` | 2 | Header | `buf[5]` = packet type (`0x01` MSOP, `0x02` IMU, `0x03` DIFOP) |
| `0x06..0x0B` | 6 | Timestamp seconds | Big-endian 48-bit unsigned |
| `0x0C..0x0F` | 4 | Timestamp microseconds | Big-endian 32-bit unsigned; `t = (sec * 1e6 + usec) * 1e-6` |
| `0x10..0x11` | 2 | Azimuth | Big-endian `uint16_t` |
| `0x12..0x59` | 72 | 24 channel entries (stride 3) | Big-endian `uint16_t` at `+0..+1`: bits `[13:0]` = raw distance (`0.005` m/LSB), bits `[15:14]` = 2-bit flag/echo field; byte `+2` = intensity (verified at `0x435cc4`) |
| `0x5A..0x63` | 10 | Uninspected | Not read in excerpt |
| `0x64..0x65` | 2 | Packet counter / tail | Big-endian `uint16_t` (`rev16`, saved to `[this+0x9d4]`) |
| `0x66..0x67` | 2 | Tail / checksum (uninspected) | Not read in excerpt |

### 7.4 Host-to-LiDAR UART Command Framing (`lidar` at `0x446c60`, `0x4450e0`, `0x4451e4`)

Verified command frame builder `0x446c60`:

| Byte offset | Size | Field | Value / Encoding |
| --- | --- | --- | --- |
| `0..1` | 2 | Magic | `0x5A, 0xFF` |
| `2..4` | 3 | Reserved / address | `0x00, 0x00, 0x00` |
| `5` | 1 | Frame tag | `0x04` |
| `6..7` | 2 | `payload_len` | Big-endian `uint16_t` |
| `8..8+len-1` | `len` | `payload` | Command payload |
| `8+len..9+len` | 2 | `crc16` | Big-endian CRC-16/X-25 (`0x40ff60`: init `0xFFFF`, `refin=true`, poly `0x1021`, `refout=true`, `xorout=0xFFFF`) |

Observed command payloads:
- Mode control (`0x4450e0`): 4 bytes `{0x2E, 0xFD, 0x0F, (mode != 2 ? 1 : 0)}`.
- Gap angle setter (`0x4451e4`): 5 bytes `{0x2E, 0xFD, 0x16, angle_hi, angle_lo}` (big-endian `uint16_t` angle).

## 8. Stereo Camera Calibration and SC132GS Sensor

- Factory calibration (`garden-backup/usr/factory/cam_parameters.yaml`): dual `KANNALA_BRANDT` equidistant fisheye cameras (`cam0`, `cam1`), calibrated at `640x544`. Euclidean baseline between `body_T_cam0` and `body_T_cam1` translations is `0.070200` m (`70.20` mm).
- Factory LiDAR extrinsics (`garden-backup/usr/factory/lidar_parameters.yaml`): `camera_T_lidar`, `Lidar_T_IMU`, `Lidar_T_IMU_timelag = 0.005975755593360721` s (`imu_real_ts = imu_sensor_ts - timelag`), and `gyro_bias`. The raw camera/body extrinsic is VINS RFU (`+X` right, `+Y` forward, `+Z` up): `body_T_lidar = body_T_cam0 * camera_T_lidar`. libreMotion rotates this into ROS FLU (`+X` forward, `+Y` left, `+Z` up) via `flu_from_rfu * body_T_lidar` (`(x, y, z) -> (y, -x, z)`) to match `GardenMap`, `imu_icm42688.rs`, `ObstacleShield`, and `AutonomousNavigator`.
- SC132GS I2C protocol (from upstream D-Robotics `x5-libcam-sensor` commit `8c4159238e5a0db768d273853e4dce0039522cba`): 16-bit big-endian register address, 8-bit value (`A16D8`), stream on `(0x0100, 0x01)`, stream off `(0x0100, 0x00)`, exposure `0x3E00..0x3E02`, digital gain `0x3E06..0x3E07`, analog gain `0x3E08..0x3E09`. Upstream `sc132gs_setting.h` provides `1088x1280` (60 fps master / 30 fps slave) and `896x896` (10 fps) init sequences; no native `640x544` register table is present upstream.

## 9. Known Gaps / Unverified Items

- `chassis_state` bytes `0x1b..0x20`, `0x22`, `0x24`, `0x27`, `0x2c`, `0x37..0x38`, `0x3b..0x3c`, `0x3e`, `0x44`, and `0x46..0x7f` remain opaque; semantic names for `0x00`, `0x09`, `0x25..0x29`, `0x2d..0x36`, `0x39`, `0x3d`, `0x3f`, and `0x45` are not confirmed by binary strings.
- `chassis_ctrl_cmd` queue-derived fields (`0x0a`, `0x0b`/`0x0d`/`0x20`, `0x0c`, `0x0e`, `0x0f`, `0x21..0x22`, `0x23`, `0x24`, `0x26`, `0x27..0x2a`, `0x2b`, `0x2d`) have verified wire offsets and clamping, but their exact MCU names are not proven by log strings (`0x21..0x22` is a cutter RPM/speed candidate).
- `libmower_lidar_mapping_lib.so` is absent from `unpacked-bins/app/`, so any protobuf definitions inside it could not be recovered.
- `libagl_capi.so` nanopb metadata strips original field names, enum definitions, and `float`/`double` vs. `fixed32`/`fixed64` (and signed fixed) distinctions.
- AK1 MSOP bytes `0x04..0x05`, `0x5A..0x63`, and `0x66..0x67` were not read by `DecoderRS0352` at `0x435710..0x435d38`.
- `mcuproxy` `msg_type` dynamic meanings for `io_map.json` entries beyond their DDS descriptor layouts depend on MCU firmware and consumer binaries.
