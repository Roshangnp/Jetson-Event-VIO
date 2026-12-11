# ARK SCH16T on the Jetson (planned)

**Superseded:** first by `IMU_to_Jetson.md` (SCH16T on the FC's SPI6), then by `gimbal_board.md` (SCH16T on the gimbal board, DroneCAN to the FC). The sensor details and connector pinout below still apply.

Plan: connect the ARK SCH16T IMU straight to the Jetson's SPI, instead of taking the gyro from PX4 over MAVLink. HIGHRES_IMU over TELEM2 tops out at ~320 Hz with ~5 ms arrival jitter (PX4's MAVLink loop, Dec 2026).

Sources (Dec 2026):
- ARK product and docs pages: [SCH16T](https://docs.arkelectron.com/products/imu/ark-sch16t), [Jetson PAB Carrier pinout](https://docs.arkelectron.com/products/flight-controller/jetson-pabs/ark-jetson-pab-carrier/hardware/pinout.md), [GPIO control](https://docs.arkelectron.com/products/flight-controller/jetson-pabs/ark-jetson-pab-carrier/hardware/gpio-control.md).
- PX4's driver (`src/drivers/imu/murata/sch16t/`).
- Murata's [SCH16T lineup page](https://www.murata.com/en-us/products/sensor/gyro/overview/lineup/sch16t).
- The Murata datasheet PDF has not been read yet (see "To check").

## Sensor

- Murata SCH16T (K01 class): gyro ±300 °/s, accel ±8 g, 20-bit data (1600 LSB/(°/s), 3200 LSB/(m/s²)); 16-bit temperature (100 LSB/°C).
- SafeSPI v2.0: 48-bit frames, and each answer comes back in the **next** frame. PX4 reads 8 frames per sample (rates, accels, temperature; the first frame primes the pipeline). Gyro only would be ~4–5 frames.
- **No FIFO.** Every sample has to be read before the next one replaces it.
- Data-ready output (DRDY), a SYNC input, and a timestamp index in the data, which can be used to count missed samples.
- Output rates, decimated, no interpolation (PX4 uses the RATE2/ACC2 channels; `SCH16T_DECIM`):

  | Rate | Interval |
  |---|---|
  | 11.8 kHz | 85 µs |
  | 5.9 kHz | 169 µs |
  | 2.95 kHz | 338 µs |
  | 1.475 kHz | 678 µs |
  | 738 Hz | 1355 µs |

- Low-pass filter options (gyro and accel): 13, 30, 68, 235, 280, 370 Hz, or bypass.
- The board takes 5 V and draws 46 mA average. The sensor itself runs at 3.0–3.6 V, with 3.3 V logic on the connector.

## Rates to expect in a userspace program

What limits the rate is how quickly the program reacts to each DRDY, not the SPI bandwidth. Per sample (typical figures, not measured on this board):

- **SPI wire time:** ~40 µs for 8 frames at ~10 MHz (check the max clock in the datasheet).
- **One `spidev` call:** ~50–150 µs on Tegra. Put all frames in a single `SPI_IOC_MESSAGE` request; separate calls cost several times more.
- **Wake-up on DRDY** with libgpiod edge events: typically 20–100 µs on the stock kernel, with occasional tails over 1 ms under load (GPU pipeline, NVMe logging). With no FIFO, a late wake-up loses the sample.

| Sensor rate | From userspace |
|---|---|
| 738 Hz | No problem |
| **1.475 kHz** | **Target.** Reliable with a dedicated thread; rare misses only under heavy load |
| 2.95 kHz | Doable with `SCHED_FIFO` and the thread pinned to its own core; occasional misses |
| 5.9 / 11.8 kHz | Not reliable from userspace without a FIFO. Needs a kernel driver (no upstream Linux SCH16T driver known) or JetPack's PREEMPT_RT kernel |

- **Timestamps:** libgpiod edge events carry the kernel's interrupt timestamp (`CLOCK_MONOTONIC`, the same clock as `MavlinkDriver`'s `host_time_ns`). That gives each sample a time accurate to a few µs, however late the thread wakes.
- **Missed samples:** the sensor's timestamp index shows gaps, the same idea as missing TIME_HIGH ticks.
- **Code shape:** a `Sch16tDriver` (SPI + DRDY) under `src/drivers/`, feeding the same kind of gyro ring the planned HIGHRES_IMU gyro streamer would fill, so VIO doesn't care which IMU the data comes from.

## Wiring to the ARK Jetson PAB Carrier V1

The SCH16T's 11-pin JST-GH matches the flight controller's **SPI6** connector (ARK PAB / Pixhawk), not the Jetson's. The carrier's Jetson SPI connectors are 7-pin (SPI0, SPI1) and lack nSYNC, DRDY and nRESET. Plan: a custom adapter cable to two carrier connectors. Everything is 3.3 V logic on both sides, so no level shifting.

### SCH16T connector (11-pin JST-GH)

| Pin | Signal | Needed? |
|---|---|---|
| 1 (red) | VDD_5V_IN | yes |
| 2 | SPI6_SCK | yes |
| 3 | SPI6_MISO | yes |
| 4 | SPI6_MOSI | yes |
| 5 | SPI6_nCS1 | yes |
| 6 | NC (nCS2 on the FC side) | – |
| 7 | SPIX_nSYNC | optional, active low; don't leave it floating unless the schematic/datasheet says that's safe |
| 8 | SPI6_DRDY1 | yes, for 1.5 kHz without a FIFO |
| 9 | NC (DRDY2 on the FC side) | – |
| 10 | SPI6_nRESET (10 k pull-up to 3.3 V on the IMU board) | optional; safe unconnected |
| 11 (black) | GND | yes |

### Carrier connectors used

Jetson SPI0 (7-pin JST-GH, 3.3 V). It has two chip selects; SPI1's pin 6 is not connected, so it has only CS0.

| Pin | Signal |
|---|---|
| 1 | VDD_5V_JPERIPH (5 V, shared rail, ~1.5 A) |
| 2 | SPI0_MOSI_3V3 |
| 3 | SPI0_SCK_3V3 |
| 4 | SPI0_MISO_3V3 |
| 5 | SPI0_CS0N_3V3 |
| 6 | SPI0_CS1N_3V3 |
| 7 | GND |

I2S0 (7-pin JST-GH, 3.3 V). ARK documents these pins as general-purpose GPIOs by default:

| Pin | Signal | 40-pin header | libgpiod name | At boot |
|---|---|---|---|---|
| 1 | VDD_5V_JPERIPH | – | – | – |
| 2 | I2S0_DOUT_3V3 | 40 | PI.00 | HIGH (pulled) |
| 3 | I2S0_DIN_3V3 | 38 | PI.01 | hi-z (input) |
| 4 | I2S0_LRCLK_3V3 | 35 | PI.02 | HIGH (pulled) |
| 5 | I2S0_SCLK_3V3 | 12 | PH.07 | HIGH (pulled) |
| 6 | AUD_MCLK_3V3 | 7 | PAC.06 | HIGH (pulled) |
| 7 | GND | – | – | – |

A GPIO keeps its last written value after the program exits, until reboot.

### Adapter cable

| SCH16T pin | → Carrier connector | Pin | Signal |
|---|---|---|---|
| 1 VDD_5V_IN | Jetson SPI0 | 1 | VDD_5V_JPERIPH |
| 2 SCK | Jetson SPI0 | 3 | SPI0_SCK |
| 3 MISO | Jetson SPI0 | 4 | SPI0_MISO |
| 4 MOSI | Jetson SPI0 | 2 | SPI0_MOSI |
| 5 nCS1 | Jetson SPI0 | 5 | SPI0_CS0N |
| 11 GND | Jetson SPI0 | 7 | GND |
| 8 DRDY1 | I2S0 | 3 | PI.01 (header pin 38) |
| 7 nSYNC | I2S0 | 2 | PI.00 (header pin 40) |
| 10 nRESET | unconnected, or I2S0 | 4 | PI.02 (header pin 35) |

- **SPI0:** leaves CS1 free for another SPI device later.
- **DRDY → PI.01:** that pin idles as a high-impedance input at boot, which suits a signal the sensor drives.
- **nSYNC → PI.00:** pulled HIGH at boot, which is the inactive level for an active-low input. It is safe by default and can be driven later to synchronize sampling, for example with the camera.
- **nRESET:** the IMU board's pull-up keeps it running. Wire it to PI.02 only for a hardware reset from software.
- **Ground:** SPI0's GND is enough for a short cable. I2S0 pin 7 can be added if the cable is split.
- **Cable length:** keep the SPI cable short (tens of cm).

## To check

1. Murata SCH16T datasheet:
   - whether SYNC needs a defined level when unused;
   - the max SPI clock and SPI mode;
   - filter group delay;
   - the soft-reset command.
2. ARK SCH16T schematic: is there already a pull-up on nSYNC? If so, it can stay unconnected.
3. Jetson setup (changes system settings, so ask first):
   - enable SPI0 as `spidev` (pinmux/device tree, e.g. `jetson-io`);
   - find which `/dev/spidevX.Y` it becomes;
   - confirm the DRDY line name with `gpioinfo` (ARK's docs say `PI.01`).
4. PX4's gyro scale has a REV_2 branch (100 LSB/(°/s)) that doesn't match Murata's public tables. Read the chip's COMP/ASIC IDs and check against the datasheet before trusting a scale.
5. Later, for fusion: the GenX320's EVT2.1 stream has EXT_TRIGGER events. If the camera board exposes its trigger input, feeding DRDY (or a divided-down version) into it would timestamp IMU samples in the camera's own clock.
