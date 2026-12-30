# Custom Kernel Drivers ABI (Stock 6.1.83 vs. `agilex-compat`)

Reverse-engineered offline from `firmware/stock/2.3.30.39/unpacked-bins/vmlinux.bin` (ARM64 Linux 6.1.83, `CONFIG_RELOCATABLE=y`, virtual base `0xffff800008000000`, `Elf64_Rela` table at `0x1276068..0x157ff50`) and cross-checked against `app/pkgs/sensor/imu/imu`, `app/pkgs/mcu_proxy/mcuproxy`, `kallsyms.txt`, and `x5-yuka-mini2-0x0202.dts`.

Clean-room GPLv2 out-of-tree replacements live in `kernel/drivers/agilex-compat/`:
- `agilex_efd.c` (replaces built-ins `agilex_timer` + `agilex_dev`)
- `agilex_icm42688.c` (replaces built-in `agilex_imu`)
- `Kbuild`, `Makefile`

## 1. Symbol Summary (`kallsyms.txt`)

| Built-in module | Key symbols (virtual address) |
| --- | --- |
| `agilex_timer` | `agilex_timer_get_trigger_tick` (`0xffff800008555db0`), `agilex_hrtimer_reset` (`0x08555de0`), `agilex_vision_trigger` (`0x08555eb4`), `agilex_hrtimer_handler` (`0x08555fa0`), `agilex_timer_set_para` (`0x08556160`), `agilex_timer_get_para` (`0x08556184`), `agilex_shm_get_page` (`0x085561c0`), `agilex_vision_sync` (`0x085561f0`), `agilex_write` (`0x08556250`), `agilex_vision_set_para` (`0x08556350`), `agilex_read` (`0x08c6ae54`), `agilex_hrtimer_init` (`0x09186310`), `agilex_proc_ops` (`0x08d29df0`) |
| `agilex_dev` | `agilex_dev_mmap` (`0x08556450`), `agilex_shm_init` (`0x085569c0`), `agilex_dev_notify` (`0x08556a60`), `efd_open` (`0x08c6af9c`), `efd_release` (`0x08c6affc`), `agilex_dev_init` (`0x091864b4`), `efd_ioctl` (via `fops @ 0x08d29e80 +0x50`) |
| `agilex_imu` | `imu_spi_complete` (`0x08556ae0`), `imu_dev_probe` (`0x08556c40`), `imu_ioctl` (`0x08557134`), `icm42688_spi_async` (`0x085572b0`), `imu_regmap_spi_driver` (`0x096ef3c8`), `imu_regmap_config` (`0x08d2a128`), `imu_fops` (`0x08d2a268`) |

Note on `agilex_ble_handle`: no symbol or string matching `agilex_ble_handle` or `ble_handle` exists anywhere in `kallsyms.txt` or `vmlinux.bin` for firmware `2.3.30.39` (it is absent from this kernel image).

## 2. `agilex_timer` (`/proc/agilex_timer`)

- Created with mode `0660` (`proc_create("agilex_timer", 0660, NULL, &agilex_proc_ops)`).
- Uses `hrtimer_init(..., CLOCK_MONOTONIC, HRTIMER_MODE_REL_PINNED)`. Default rate is `1000 Hz` (1 ms tick).
- Shared memory page allocated with `alloc_page(GFP_KERNEL | __GFP_ZERO)` and exposed via `/dev/efd0` `mmap(offset=0)`.

### 2.1 Shared Memory Page Layout (`0x28` bytes used)

| Offset | Type | Field |
| --- | --- | --- |
| `0x00` | `uint64_t` | `tick` (incremented each hrtimer expiry) |
| `0x08` | `uint64_t` | `vision_trigger_tick` |
| `0x10` | `uint64_t` | `pps_trigger_tick` |
| `0x18` | `int64_t` | `ktime_ns` (`ktime_get()`) |
| `0x20` | `uint64_t` | `lidar_pps_trigger_tick` |

### 2.2 Default `vsensor` Parameters (`0xffff8000096ef350`)

| Offset | Field | Default |
| --- | --- | --- |
| `0x00` | `fsync_gpio_num` | `347` (`GPIO_FSYNC`) |
| `0x04` | `fsync2_gpio_num` | `349` (`GPIO_FSYNC2`) |
| `0x0c` | `pps_gpio_num` | `421` (`GPIO_PPS`) |
| `0x10` | `lidar_pps_gpio_num` | `422` (`LIDAR_PPS`) |
| `0x1c` | `trigger_pulse_us` | `160` (`0xa0`) |
| `0x20` | `vision_period_ticks` | `100` (10 Hz at 1 kHz) |
| `0x24` | `pps_period_ticks` | `5000` (toggle every 5 s) |
| `0x28` | `lidar_pps_period_ticks` | `1000` (high at `tick % 1000 == 0`, low at `== 50`) |
| `0x2c` | `imu_period_ticks` | `5` (200 Hz IMU trigger + `agilex_dev_notify()` at 1 kHz) |
| `0x60` | `vision_phase` | `0` |
| `0x68` | `vision_sync_tick` | `INT64_MAX` (`0x7fffffffffffffff`) |
| `0x70` | `pps_state` | `1` |

In `agilex_efd.c`, requesting stock GPIO numbers is gated behind module parameter `enable_gpios` (default `false`) so loading on generic or differently muxed trees will not touch unexpected pins.

### 2.3 `/proc/agilex_timer` Read / Write Format

- **Read** (`128`-byte buffer via `simple_read_from_buffer`):
  ```text
  agilex_tick:(%llu,%llu,%llu),jiffes:%lld,vision:(%d,%d,%lld,%lld,%lld,%d)\n
  ```
  Fields verified from `agilex_read` (`0xffff800008c6af00..0x08c6af44`):
  `(tick, freq_hz, vision_trigger_tick)`, `jiffes` (stock spelling preserved): `jiffies_64`, `vision:(fsync_gpio_num, trigger_pulse_us, gpio_req_times, gpio_req_err, vision_trigger_count, vision_period_ticks)`.
- **Write**: decimal integer string (`<= 32` bytes), parsed with `kstrtoll(..., 10, &val)`. Valid range is `1..1000` Hz. Calls `agilex_hrtimer_reset(val)` (zeroes the 40-byte shm header, resets `vision_sync_tick = INT64_MAX`, restarts hrtimer at `1000000000 / freq` ns), then calls `agilex_vision_sync(0)`.

## 3. `agilex_dev` (`/dev/efd0`)

- Character device name `"efd"`, class `"efd"`, node `/dev/efd0` (minor 0 only; `efd_open` returns `-ENODEV` for minor != 0).
- `mmap`: requires `vm_pgoff == 0` (`-EINVAL` otherwise) and `1 <= size <= PAGE_SIZE` (`-EFAULT` otherwise). Maps the single shared-memory page from `agilex_shm_get_page()`. Both `imu` and `mcuproxy` open `/dev/efd0` and map one page with `PROT_READ | MAP_SHARED`.

### 3.1 `efd_ioctl` Commands (verified against kernel and `imu` binary)

| Name | Cmd number | Macro | Direction & payload |
| --- | --- | --- | --- |
| `EFD_RESET` | `0x00007801` | `_IO('x', 1)` | No argument; returns `0` |
| `EFD_READ` | `0x80047802` | `_IOR('x', 2, int)` | Copies 4-byte `int` `s_val` to userspace |
| `EFD_WRITE` | `0x40047803` | `_IOW('x', 3, int)` | Copies 4-byte `int` from userspace into `s_val` |
| `EFD_NOTIFICATION` | `0x40047804` | `_IOW('x', 4, int)` | Copies 4-byte `int fd`, resolves `eventfd_ctx_fdget(fd)`; signaled with `eventfd_signal(ctx, 1)` on each IMU tick |
| `AGILEX_TIMER_SET_PARA` | `0x40047806` | `_IOW('x', 6, int)` | Stock kernel reads 24 bytes and passes `*(u64*)buf` as frequency (Hz). Userspace `imu` (`0x401cb0`) only allocates 16 bytes on stack, so `agilex_efd.c` safely copies `sizeof(u64)` (8 bytes) |
| `AGILEX_TIMER_GET_PARA` | `0x40047807` | `_IOW('x', 7, int)` | **ABI quirk**: direction bit says write, but driver fills `{ u64 freq; u64 tick; u64 vision_trigger_tick; }` (24 bytes) and copies it **to** userspace |
| `AGILEX_VISION_SET_PARA` | `0x40047808` | `_IOW('x', 8, int)` | Copies 24 bytes (`{ s64 gpio; s64 pulse_us; s64 period_ticks; }`), updates held GPIO if `gpio > 0` and changed, updates `pulse_us`/`period_ticks` if `> 0` |
| `AGILEX_VISION_SYNC` | `0x40047809` | `_IOW('x', 9, int)` | Argument `(int)arg` passed by value as tick offset; sets `vision_sync_tick = tick + offset`, `vision_phase = period - (sync % period)` |
| (unknown in stock) | `0x4004780a` | `_IOW('x', 10, int)` | Referenced by a helper in `imu` (`0x401cc0`), but rejected by stock `efd_ioctl` as `-EINVAL` (`"unkownd cmd..."`) |

Difference in `agilex_efd.c`: on `copy_from_user`/`copy_to_user` failure, returns `-EFAULT` instead of raw uncopied byte count. Also holds `efd_ctx_lock` around `eventfd_ctx` swaps and signals to eliminate the stock race with `hrtimer` expiry, and caps `udelay(pulse_us)` at `500` us.

## 4. `agilex_imu` (`/dev/imu_icm42688`)

### 4.1 Device Tree and Runtime Setup

- DTS (`x5-yuka-mini2-0x0202.dts:4565`): child of `spi1: spi@34010000` with `compatible = "icm42688"`, `reg = <0>`, `spi-max-frequency = <0x1e84800>` (32 MHz in DT; overridden to `10000000` Hz in probe).
- `start_agl_application.sh` pins the `34010000.spi` IRQ affinity to CPU 1 (`echo 2 > /proc/irq/$SPI1_IRQ_NUM/smp_affinity`).
- Probe sets `spi->max_speed_hz = 10000000`, `bits_per_word = 8`, `mode = SPI_MODE_0`, keeps the SPI controller runtime PM active, initializes regmap (`reg_bits = 8`, `val_bits = 8`, `max_register = 0xff`), and checks `WHO_AM_I` (`0x75`) == `0x47`.
- Stock `imu_regmap_config` (`0x08d2a128`) sets `cache_type = 1` (`REGCACHE_RBTREE`) with `read_flag_mask = 0` (the Linux SPI regmap bus applies `0x80`). `agilex_icm42688.c` intentionally uses `REGCACHE_NONE` to prevent cross-bank register aliasing across `REG_BANK_SEL` (`0x76`) writes.
- Device node: class `"imu_dev"`, node `/dev/imu_icm42688`. Userspace `imu` probes `/dev/imu-icm45605`, `/dev/imu-icm42688`, `/dev/imu_icm42688`, `/dev/agilex_imu` in order.

### 4.2 Exact 14-Entry Register Initialization Table (`0xffff8000096ef478`)

| Index | Reg | Val | Meaning |
| --- | --- | --- | --- |
| 0 | `0x76` | `0x01` | Select Bank 1 |
| 1 | `0x0c` | `0x01` | Bank 1 init |
| 2 | `0x0d` | `0x01` | Bank 1 init |
| 3 | `0x0e` | `0xf0` | Bank 1 init |
| 4 | `0x76` | `0x02` | Select Bank 2 |
| 5 | `0x03` | `0x02` | Bank 2 init |
| 6 | `0x04` | `0x01` | Bank 2 init |
| 7 | `0x05` | `0xf0` | Bank 2 init |
| 8 | `0x76` | `0x00` | Select Bank 0 |
| 9 | `0x4e` | `0x0f` | `PWR_MGMT0`: accel + gyro Low-Noise mode |
| 10 | `0x4f` | `0x46` | `GYRO_CONFIG0`: +/-500 dps, 1 kHz ODR |
| 11 | `0x50` | `0x26` | `ACCEL_CONFIG0`: +/-8 g, 1 kHz ODR |
| 12 | `0x14` | `0x03` | `INT_CONFIG`: INT1 active-high, push-pull |
| 13 | `0x65` | `0x08` | `INT_SOURCE0`: `UI_DRDY_INT1_EN` |

### 4.3 Async SPI Readout

Verified from `imu_dev_probe` (`0x08556f70..0x08556fb4`), `icm42688_spi_async` (`0x085572b0`), and `imu_spi_complete` (`0x08556ae0`):
- Uses a 2-transfer `spi_message`:
  - Transfer 0: 1-byte TX `0x9d` (`0x1d | 0x80`, starting at `TEMP_DATA1`).
  - Transfer 1: 14-byte RX into `rx_buf[0..13]`.
- On completion, byte-swaps 7 big-endian `int16_t` words (`temp`, `accel[0..2]`, `gyro[0..2]`) under spinlock, records `trigger_tick`, increments `seq`, sets `data_ready = 1`, and wakes `usr_wq`.
- If a prior transfer is still in flight for more than `20` consecutive ticks, resets busy state and retries (`"SPI time, retry"`).

### 4.4 `imu_ioctl` and Sample Layout

Single command: `0x80206901` (`_IOR('i', 1, struct agilex_imu_sample)`, 32 bytes). Blocks interruptibly on `usr_wq` until `data_ready != 0`, clears `data_ready`, and copies 32 bytes to userspace:

| Offset | Type | Field |
| --- | --- | --- |
| `0x00` | `int16_t` | `temp` |
| `0x02` | `int16_t[3]` | `accel[0..2]` |
| `0x08` | `int16_t[3]` | `gyro[0..2]` |
| `0x0e` | `uint16_t` | `reserved0` |
| `0x10` | `uint64_t` | `trigger_tick` |
| `0x18` | `uint32_t` | `seq` |
| `0x1c` | `uint32_t` | `reserved1` |

Userspace `imu` (`0x401300`) scaling and axis remap to `dds_imu`:
- `temp_c = raw_temp / 132.48 + 25.0`
- `accel = raw_accel * (1.0 / 4096.0) * 9.7803267714`, remapped to `(ay, -ax, az)`
- `gyro = raw_gyro / 65.572 * pi / 180.0`, remapped to `(gy, -gx, gz)`
- `stamp = trigger_tick * 0.001`
- Reports `-2501` if opening the device fails; logs/flags `-2000402` (`0xffe179ee`) and `-2000401` (`0xffe179ef`) on timestamp gap (> 5 ms) or sequence anomalies.

## 5. Module Decoupling and Compilation Notes

- `agilex_efd.ko` does not hard-depend on `agilex_icm42688.ko`; instead, `agilex_icm42688.ko` registers/unregisters `icm42688_spi_async` via `agilex_register_imu_trigger()` / `agilex_unregister_imu_trigger()`. Load `agilex_efd.ko` before `agilex_icm42688.ko`.
- Written for Linux 6.1.x APIs (`class_create(THIS_MODULE, ...)`, `struct proc_ops`, `void (*remove)(struct spi_device *)`, 2-arg `eventfd_signal(ctx, 1)`). Upgrading to Linux 6.4+ requires changing `class_create` to 1 argument and Linux 6.8+ requires changing `eventfd_signal` to 1 argument.
- Not compiled against kernel headers on macOS (`aarch64-darwin`); full Kbuild compilation must be run against `D-Robotics/x5-kernel` 6.1.83 (`make KDIR=/path/to/x5-kernel`).
