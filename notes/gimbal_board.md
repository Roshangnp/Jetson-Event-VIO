# Gimbal board: STM32H7 running PX4, on the payload bus (planned)

Plan (Dec 11 2026): the event cameras and the ARK SCH16T sit on a 3-axis brushless gimbal. A custom PCB mounted in the gimbal **base** runs the gimbal and sends the SCH16T's data to the Jetson. It connects through the ARK Jetson PAB Carrier **V3**'s Pixhawk Payload Bus.

Revisions, all Dec 11 2026:
1. First plan: SCH16T → DroneCAN → PX4 → DDS on TELEM2 (CAN-limited to ~400 Hz), on an STM32F4 with FreeRTOS.
2. The SCH16T goes **straight to the Jetson over Ethernet** (uXRCE-DDS, ~1 kHz). PX4's own uXRCE-DDS client also moves from TELEM2 to Ethernet. Gimbal management stays MAVLink, now over Ethernet, with UART4 as the fallback. See "Network".
3. The board runs **PX4 on an STM32H743/H753** (a new board target), not FreeRTOS on an F4. The SCH16T driver, calibration, the DDS client, MAVLink and camera capture all come from PX4. FOC runs in NuttX zero-latency interrupts. See "Firmware: PX4 on the board", checked against PX4 `main` 688262ce (Dec 11 2026).

Supersedes:
- `IMU_to_Jetson.md` "SCH16T on the FC's SPI6": the SCH16T no longer goes to SPI6. Its transport parts (agent on `/dev/ttyTHS1`, `UXRCE_DDS_CFG` = TELEM2, the TELEM2 bandwidth table and baud requirement) are also superseded by the Ethernet plan here. That note hasn't been rewritten yet. Its `vehicle_imu` / `sensor_combined` semantics, client rate limits and camera-trigger clock sync still apply.
- `Ark SCH16T.md` "Wiring to the ARK Jetson PAB Carrier V1" (already superseded by the SPI6 plan).

Status: design only, nothing tested on hardware. PX4 details were read from PX4 `main`. Items marked *(unverified)* are from memory.

## Overview

```
                 ┌──────────── camera plate ────────────┐
                 │ GenX320 ×2        SCH16T             │
                 └──┬──────────────────┬────────────────┘
       CSI ribbons  │   trigger pairs  │ SPI (flex, through the joints)
     (to carrier)   │        ┌─────────┴──────────────────────────┐
                    │        │ gimbal board (base): STM32H7, PX4   │
                    │        │ 3× FOC driver + 3× SPI encoders     │◀── 12 V motor power
                    │        └─────────┬──────────────────────────┘
                    │                  │ 30-pin payload bus FFC: Ethernet, CAN2, triggers, (UART4)
                    ▼                  ▼
          Jetson CSI     ┌──── PAB V3 onboard 10/100 switch ────┐
                         │                                      │
                  Jetson enP8p1s0                         FC (ARK FMU v6X) eth0
                  MicroXRCEAgent udp4 ◀── DDS ── PX4 uXRCE-DDS client
                         ▲                                      ▲
                         └── DDS: SCH16T, trigger capture ── board ── MAVLink gimbal ──┘
                                                        └── CAN2 (optional) ──▶ FC
```

Wires leaving the gimbal: the camera CSI ribbons, the payload bus FFC, and 12 V motor power (the payload bus carries no main power).

## Network

ARK's V3 docs: "The flight controller and Jetson are connected through a 100 Mbps switch on the board, along with two external connections: the 4-pin JST-GH Ethernet connector and the Pixhawk Payload Bus FFC." The Jetson is `enP8p1s0` and the FC is `eth0`. ARK documents no default IPs on this link: DHCP from the external port, or static IPs. The block diagram is only an image, so the topology wasn't checked against it.

| Link | Transport | Payload |
|---|---|---|
| PX4 ↔ Jetson | uXRCE-DDS over UDP (FC client → Jetson agent) | `sensor_combined`, FC `vehicle_imu`, `camera_trigger`, `gimbal_device_attitude_status` out; `vehicle_command`, `vehicle_visual_odometry` in |
| Board → Jetson | uXRCE-DDS over UDP (board's PX4 client → same agent, own namespace) | SCH16T `vehicle_imu` ~1 kHz, board `camera_trigger` (trigger capture, for the clock map), optionally gimbal status |
| Board ↔ PX4 | MAVLink over UDP | Gimbal device protocol v2 |
| Board ↔ FC (optional) | DroneCAN on CAN2 | `RawIMU` if EKF2 should see the SCH16T; not needed for timing (see "Clock") |
| Jetson ↔ PX4 | MAVLink on TELEM2 (`/dev/ttyTHS1`) | Fallback and debug: the existing `MavlinkDriver` / `imu_mavlink` path |

- **One agent:** `MicroXRCEAgent udp4 -p 8888` serves both clients, told apart by their client keys (`UXRCE_DDS_KEY`, different on the FC and the board).
- **Separate onboard subnet:** the Jetson's `enP8p1s0` is also on the home LAN by DHCP (192.168.1.x), with HaLow on the same subnet as backup. Give the Jetson a second static address on `enP8p1s0`, and give the FC and the board static addresses, all in their own subnet (e.g. 10.41.10.0/24). The onboard link then works with the external connector unplugged and doesn't touch the LAN or HaLow routing.
- **Bandwidth:** `sensor_combined` + two `vehicle_imu` at 1 kHz is ~200 kB/s, about 2% of 100 Mbit/s. Avoid big LAN transfers (scp of recordings) in flight, since everything shares the switch.
- **Switch speed doesn't match:** the docs say 10/100, but a 310 MB scp from the Jetson took ~4 s (~600 Mbit/s). Either that transfer didn't go through this switch, or the port is faster than documented. Check with `ethtool enP8p1s0`.
- **Single point of failure:** Ethernet now carries the IMUs, the camera clock (`camera_trigger`) and the velocity output. Keep TELEM2 MAVLink as the fallback and keep the gimbal's setpoint-timeout failsafe.

## Payload bus pins used (PAB V3, 30-pin 0.5 mm FFC)

| Pin | Signal | Use |
|---|---|---|
| 17 / 18 | `ETH_TX_P` / `ETH_TX_N` | Ethernet to the onboard switch |
| 20 / 21 | `ETH_RX_P` / `ETH_RX_N` | Ethernet to the onboard switch |
| 11 / 13 | `FMU_CH7_EXT` / `FMU_CH8_EXT` | Camera triggers A / B (one also into the board's capture input) |
| 10, 14 | GND | Return for each trigger |
| 8 / 9 | `CAN2_P` / `CAN2_N` | Optional DroneCAN `RawIMU` to the FC |
| 15 | `FMU_CAP_EXT` | Optional trigger feedback |
| 2 / 3 | `UART4_TX_EXT` / `UART4_RX_EXT` | Fallback: MAVLink Gimbal v2 (PX4 `TEL4` = `/dev/ttyS3`) |
| 29 | `VDD_5V_PERIPH_nEN` | Optional: let the FC switch the board's logic supply |
| 1, 4, 7, 16, 19, 22, 27, 30 | GND | |

- `FMU_CH7/CH8` also appear on Avionics Primary pins 30/32: leave those unconnected.
- CAN1 (Avionics Primary 35/37) stays with the CAN GPS, so CAN2 belongs to the gimbal.
- Unused: I2C3, USB (`HUB_USB3`), `GPIO01`/`GPIO12` (1.8 V on the carrier page, 3.3 V on ARK's breakout page: check before using).
- ARK's Payload Bus Breakout (150 mm FFC) breaks these out to JST-GH for bench testing; its GPIO connector J7 has CH7, CH8 and CAP but only one GND.

Rest of the FC wiring (Avionics Primary, unchanged): SBUS (pins 1, 2, 4), CAN GPS on CAN1 (35, 37, power 13/15), DShot motors on `FMU_CH1–4` (25, 27, 29, 31).

## Hardware

- **MCU: STM32H743 or H753**, the family of the v6X. PX4's v6X NuttX config already has the H7 Ethernet MAC with a **LAN8742A** PHY (`CONFIG_STM32H7_ETHMAC`, `CONFIG_ETH0_PHY_LAN8742A`, `CONFIG_NET_UDP`), so the network config can be copied. 2 MB flash / 1 MB RAM / 480 MHz leaves room for PX4 plus 3× FOC. FDCAN matches the v6X's `CONFIG_UAVCAN_CANFD=y`. Also needed: 9 center-aligned PWM channels (TIM1/TIM8 + general timers), one timer input capture for the trigger, 2 SPI buses, a UART (fallback), and the timer PX4's HRT uses. **Pin-map in CubeMX first**: RMII takes ~9 pins and competes with timers and SPI.
- **Ethernet PHY:** LAN8742A over RMII (as on the v6X), 50 MHz reference clock. Magnetics, or capacitor coupling over the short FFC run to the switch port: check what the PAB's switch side expects before dropping the magnetics. Keep the pairs at 100 Ω differential and away from the motor bridges.
- **Motor drivers:** 3 integrated 3-phase driver ICs (FETs inside, e.g. DRV8313 or TMC6300). Gimbal motors draw well under 1 A.
- **Motors:** 2804-class gimbal motors are enough for a light camera head. The DFRobot FIT1034 (2804, 220 KV, 12 V, ~0.03 Nm, 5.4–6.5 mm hollow shaft) works, but its AS5600 encoder has a fixed I2C address (0x36): use SPI encoders instead.
- **Encoders:** AS5048A or MT6701 (14-bit, SPI), one shared SPI bus with 3 chip selects.
- **SCH16T:** its own SPI bus with DRDY on an EXTI pin, nSYNC and nRESET. Keep the existing 11-pin pinout (`Ark SCH16T.md`). The cable crosses the gimbal joints: flex or twisted wires with interleaved grounds, SPI at 2–4 MHz, route it away from the motor phase wires.
- **Triggers:** `FMU_CH7/CH8` pass through the board to the cameras: buffer or level-shift to whatever the GenX320 trigger input needs (3.3 V from the FC may not be right), series resistor and ESD on the outgoing cable. Feed one trigger into a timer input capture for PX4's `camera_capture`.
- **CAN:** FDCAN transceiver on CAN2. Cheap to keep even if the optional `RawIMU` path is never used.
- **Power:** 12 V from the battery (motor rated voltage), buck to 5 V, then an LDO for the MCU's 3.3 V so motor ripple doesn't reach the logic.

### Layout (drivers on the same board as the MCU)

Normal practice (STorM32, BaseCam, ODrive, B-G431B-ESC1). Noise is the thing to manage:
- 4-layer board, solid ground plane; motor power section in one area, joined to logic ground at one point near the power input; bulk + ceramic caps at each driver.
- Bridges and phase traces away from the SCH16T connector, Ethernet pairs, CAN/UART, and the crystals.
- PWM ~20–25 kHz, center-aligned; read the encoders and start SCH16T DMA in the quiet middle of the PWM period where possible.
- Twist each motor's three phase wires. The IMU is already off-board on the camera plate.

## Firmware: PX4 on the board

A new PX4 board target (`boards/<vendor>/gimbal/`: NuttX config, `default.px4board`, `init/rc.board_*`), built from the same PX4 version as the FC, so DDS types and MAVLink dialects match.

### Reused from PX4 (checked in `main` 688262ce)

| Need | PX4 piece | Finding |
|---|---|---|
| SCH16T | `src/drivers/imu/murata/sch16t` (`CONFIG_DRIVERS_IMU_MURATA_SCH16T`, enabled in the v6X build) | Exists; also a `zeroone_sch16t` variant |
| Calibration and rotation | `sensors` module → `vehicle_imu` | Applies `CAL_GYRO*` / `CAL_ACC*`. The calibration routines live in `commander`; without it on the board, set the `CAL_*` params by hand or compute them offline *(check)* |
| DDS to the Jetson | `uxrce_dds_client` over UDP, generated `ucdr` serialization | `UXRCE_DDS_AG_IP`, `UXRCE_DDS_PRT`, `UXRCE_DDS_KEY`, `UXRCE_DDS_NS_IDX` exist. Use a namespace (`NS_IDX`, or `-n` on the command line) so the board's `vehicle_imu` / `camera_trigger` don't collide with the FC's. `UXRCE_DDS_SYNCT` syncs to the *agent's* clock: leave it off, the timestamps stay in board HRT |
| Trigger capture | `src/drivers/camera_capture` | Publishes `camera_trigger` (board HRT edge time, `seq`) from a capture input. This is the board's clock map (see "Clock") |
| Gimbal MAVLink, send side | `mavlink` module; streams `GIMBAL_DEVICE_ATTITUDE_STATUS`, `GIMBAL_DEVICE_INFORMATION` | Exist; they forward the `gimbal_device_attitude_status` / `gimbal_device_information` uORB topics |
| uORB types | `msg/GimbalDeviceSetAttitude.msg`, `GimbalDeviceAttitudeStatus.msg`, `GimbalDeviceInformation.msg` | Exist |
| Attitude estimate, maths | `attitude_estimator_q`, `mathlib`, `matrix`, PID libs | Reference or direct use for the stabilizer |
| Optional DroneCAN | `uavcannode` (`RawIMU` publisher, `GlobalTimeSyncSlave`) | See below |
| Infrastructure | uORB, work queues, params, ulog, MAVLink shell, `listener`, `top`, QGC params | |
| Network | v6X NuttX config | H7 ETHMAC + LAN8742A, `CONFIG_NET_UDP` |

### Not in PX4: to write

- **Gimbal device receive side.** PX4 is a gimbal *manager* only: `mavlink_receiver.cpp` handles `GIMBAL_MANAGER_SET_ATTITUDE`, `GIMBAL_MANAGER_SET_MANUAL_CONTROL`, `GIMBAL_DEVICE_INFORMATION`, `GIMBAL_DEVICE_ATTITUDE_STATUS` and `GIMBAL_MANAGER_STATUS`, but **not** incoming `GIMBAL_DEVICE_SET_ATTITUDE`. Add a handler that publishes `gimbal_device_set_attitude` (a small change to the board's PX4 tree), and set the board's MAVLink component ID to 154 (`MAV_COMP_ID_GIMBAL`). The FC side needs no change.
- **Stabilizer module:** subscribes `gimbal_device_set_attitude` and the SCH16T attitude, does attitude error → joint space (encoder angles) → per-axis PID → FOC targets, publishes `gimbal_device_attitude_status` and `gimbal_device_information`. PX4's `gimbal` module isn't used on the board: it's the manager plus RC/servo output, not a device.
- **FOC + encoders**, 3 motors at 10–20 kHz, voltage mode. See below.
- **Board config:** pins, timers, SPI, FDCAN, Ethernet, ROMFS startup.

### FOC under NuttX

- **NuttX's FOC framework can't be used.** PX4's NuttX has `drivers/motor/foc` with an STM32 lower half (`arch/arm/src/stm32/stm32_foc.c`), but it's only for the `stm32` family (F1–F4/G4/L4), not `stm32h7`. It has at most 2 instances (FOC0 on TIM1, FOC1 on TIM8), and it's built around ADC current sensing. 3 voltage-mode gimbal motors on an H7 need custom code (port SimpleFOC's maths).
- **Zero-latency interrupts:** `ARCH_HAVE_HIPRI_INTERRUPT` is selected for Cortex-M7 in PX4's NuttX, so `CONFIG_ARCH_HIPRI_INTERRUPT` is available on the H7. The FOC ISRs run there, above the OS: no NuttX calls from them. They exchange targets and angles with the stabilizer module through shared memory (single-writer, sequence-counted). **No PX4 board enables it** (only `CONFIG_ARCH_RAMVECTORS`, on the i.MX RT boards), so this board would be first. Check its prerequisites (RAM vectors, BASEPRI) and that PX4's own critical sections still behave.
- Timers: 3 motors × 3 PWM = 9 channels on TIM1, TIM8 and one general timer. Check they don't clash with the timer PX4's HRT uses and with `camera_capture`'s input.
- Encoder reads: SPI with DMA, triggered from the FOC timing. The SCH16T keeps its PX4 driver on the other SPI bus.

### Optional DroneCAN node

- `uavcannode` has the `RawIMU` publisher (it stamps with `bus_timestamp_usec(timestamp_sample)`, the synced bus time) and a `GlobalTimeSyncSlave`. The node's HRT isn't adjusted: the synced time is HRT + offset with rate correction (`uavcan_hrt_clock::Clock`), and the FC maps bus time back to its HRT on receive (`sensor_bridge.hpp`, `sample_timestamp`).
- Use `uavcannode`, not the `uavcan` module: the FC is the master. No PX4 board enables both, and `uavcannode`'s Kconfig requires a ROMFS other than `px4fmu_common`, so the board gets its own startup scripts.
- **Every PX4 board with `uavcannode` is STM32 F4 / F7** (ARK CANnode, GPS, flow, …; Freefly's is an F722). The H7 uavcan driver exists and the FCs use it, but a node on an H7 would be new.

### Other PX4 settings on the board

`UXRCE_DDS_CFG` = Ethernet, `UXRCE_DDS_AG_IP` = Jetson, `UXRCE_DDS_KEY` ≠ FC's, `UXRCE_DDS_NS_IDX`; a `MAV_x` instance on Ethernet (UDP) to the FC and on UART4 as the fallback; `camera_capture` on the trigger input. The board's own `dds_topics.yaml` (namespaced `vehicle_imu`, `camera_trigger`, optionally `gimbal_device_attitude_status`) means a custom build for the board as well.

## PX4 side (the FC)

No source changes beyond the custom `dds_topics.yaml` build. Checked in PX4 `main` unless marked:

| Piece | Where | Setting |
|---|---|---|
| uXRCE-DDS over Ethernet | `src/modules/uxrce_dds_client/` | `UXRCE_DDS_CFG` = Ethernet *(value unverified)*, `UXRCE_DDS_AG_IP` = Jetson's onboard IP, `UXRCE_DDS_PRT` 8888, `UXRCE_DDS_KEY` distinct from the board's |
| PX4 Ethernet IP | network config file on the SD card | Static IP in the onboard subnet; default may be 10.41.10.2 *(unverified)* |
| Gimbal manager | `CONFIG_MODULES_GIMBAL=y` (v6X build) | `MNT_MODE_IN` / `MNT_MODE_OUT` = MAVLink gimbal protocol v2, `MNT_MAV_COMPID` 154, `MNT_MAV_SYSID` = vehicle |
| MAVLink on Ethernet (gimbal) | `mavlink` module, UDP mode | `MAV_x_CONFIG` = Ethernet, `MAV_x_MODE` = Gimbal (10) or Custom, `MAV_x_UDP_PRT` / `MAV_x_REMOTE_PRT`. PX4 replies to the last sender (or broadcasts with `MAV_x_BROADCAST`), so the board sends HEARTBEAT first. Check a free `MAV_x` slot. *(unverified)* |
| MAVLink on UART4 (fallback) | `CONFIG_BOARD_SERIAL_TEL4="/dev/ttyS3"` | `MAV_x_CONFIG` = TELEM 4, `MAV_x_MODE` = Gimbal (10) or Custom, `SER_TEL4_BAUD` ≥ 921600 |
| MAVLink on TELEM2 (fallback to the Jetson) | — | `MAV_1_CONFIG` = TELEM 2 again, now that DDS left the port |
| Camera trigger | `CONFIG_DRIVERS_CAMERA_TRIGGER=y` | Outputs 7/8 = Camera Trigger, `TRIG_INTERFACE` GPIO |
| Optional: RawIMU → `sensor_gyro` / `sensor_accel` | `src/drivers/uavcan/sensors/gyro.cpp`, `accel.cpp`; time-sync master in `uavcan_main.cpp` | `UAVCAN_ENABLE` ≥ 2, `UAVCAN_SUB_IMU` (default 1) |

- The uXRCE-DDS topic list is compiled in (`generate_dds_topics.py` at build time), so the custom yaml needs a custom build of `ark_fmu-v6x_default`. It can live outside the PX4 tree as `$EXTERNAL_MODULES_LOCATION/msg/dds_topics.yaml`.
- The client's rate limits don't depend on the transport: the 4 ms poll gate without a subscription interval, and `vehicle_imu`'s uORB queue length 1 (`IMU_to_Jetson.md`).
- **DroneCAN has no gimbal support in PX4** (nothing gimbal- or mount-related in `src/drivers/uavcan`), hence MAVLink for the gimbal. **MAVLink can't carry an external IMU into PX4** (outside HITL).
- Measure PX4's CPU load with Ethernet + DDS running (`top`) against the serial path.

### Optional: SCH16T into PX4 over DroneCAN

Only if EKF2 should also see the SCH16T. The Jetson doesn't need this path.

- The CAN IMU appears as another `sensor_gyro` / `sensor_accel` instance, bus type 3 (UAVCAN) in its device ID, then `vehicle_imu` instance N (`sensors status`).
- The FC applies its own `CAL_GYROn_*` / `CAL_ACCn_*` (including rotation). `uavcannode` sends the `sensor_gyro` / `sensor_accel` point samples uncalibrated, but the integrals come from the board's `vehicle_imu`, which the board's `sensors` module has already calibrated: keep the board's `CAL_*` at identity if the FC calibrates, or check how the FC handles it.
- Set the board's RawIMU rate equal to `IMU_INTEG_RATE` (e.g. both 400 Hz), so `VehicleIMU` integrates N ≈ 1 and doesn't resample.
- 3 internal IMUs + the CAN IMU = 4. Probably the sensors module's limit: not checked in the source.
- The rotation between the SCH16T and the vehicle changes as the gimbal moves, so PX4's IMU consistency check will likely complain. Check whether it blocks arming, and lower the SCH16T's priority / disable it from the check if needed.
- CAN2 bandwidth: RawIMU is ~48 B, ~8 classic CAN frames, ~1 kbit per message at 1 Mbit/s. **~400 Hz ≈ 40% bus load** on classic CAN (CAN-FD would cut this). Estimated from the DSDL, not measured.

## Jetson side

| Direction | Topic | Source | Notes |
|---|---|---|---|
| In | `<board ns>/fmu/out/vehicle_imu` | Board | The SCH16T, ~1 kHz, board HRT, calibrated by the board's `sensors` |
| In | `<board ns>/fmu/out/camera_trigger` | Board | Trigger capture in board HRT: board → FC clock map |
| In | `/fmu/out/sensor_combined`, `/fmu/out/vehicle_imuN` | FC | FC IMUs |
| In | `/fmu/out/camera_trigger` | FC | Trigger times in FC HRT, as in `IMU_to_Jetson.md` |
| In | `/fmu/out/gimbal_device_attitude_status` | FC | `q`, rates, stamped on PX4 arrival. Default yaml has it at 20 Hz: raise to match the board. Or take the board's copy over DDS (board HRT) |
| Out | `/fmu/in/vehicle_command` | → FC | `DO_GIMBAL_MANAGER_CONFIGURE` once, then `DO_GIMBAL_MANAGER_PITCHYAW` |
| Out (optional) | `/fmu/in/gimbal_manager_set_attitude` | → FC | Full quaternion + rate control |
| Out | `/fmu/in/vehicle_visual_odometry` | → FC | VIO velocity at full rate (no 921600 limit any more) |

The Jetson talks to PX4's gimbal manager, never commands the board directly. PX4 sorts out control between the Jetson, RC and QGC, and does ROI and frame conversions.

The VIO doesn't use the gimbal feedback: it builds the camera attitude from the SCH16T itself.

### Latency (estimates)

| Leg | ~Time |
|---|---|
| Board → Jetson, SCH16T over UDP + agent | well under 1 ms (switch) + agent relay (probably sub-ms); doesn't affect alignment, samples carry their own timestamps |
| Board → FC: gimbal status over UDP | < 1 ms on the wire (UART4 fallback: 0.55 ms at 921600) |
| PX4 MAVLink receive thread; **timestamp taken here** (`hrt_absolute_time()`, the gimbal's own time is discarded) | 0.5–3 ms |
| PX4 → board: setpoints go out through the MAVLink send loop (the ~3.1 ms loop that limits HIGHRES_IMU) | 0–3 ms |
| Jetson ↔ PX4 over DDS | ~1–5 ms each way, plus `rate_limit` spacing (not measured on Ethernet) |
| **Jetson command → status round trip** | **~5–20 ms** (Ethernet doesn't shorten PX4's send loop) |

- Gimbal status through the FC is 1–4 ms late with ms jitter. Fine for pointing; the gimbal stabilizes itself at kHz on the board. The board's DDS copy carries board-HRT stamps if that ever matters.

## Clock

The FC's HRT is the master clock. The board's samples are in **board HRT**, and the board's `camera_capture` sees the same trigger pulses the FC generates, so the Jetson maps board HRT → FC HRT exactly as it maps camera time: pair the board's `camera_trigger` with the FC's and fit offset and drift. No CAN time sync is needed for the Jetson path.

| Data | Into FC HRT by | Accuracy |
|---|---|---|
| Camera events | FC trigger pulses → EXT_TRIGGER words, offset/drift fit | ~µs |
| SCH16T (board, over DDS) | Board `camera_capture` vs FC `camera_trigger`, offset/drift fit | ~µs (capture-timer resolution) |
| Gimbal status (via FC) | FC arrival time | 1–4 ms late, ms jitter |

- The board's capture `seq` counts from the board's boot and the FC's from its own: pair by edge timing (intervals), not by `seq`, as for the camera's EXT_TRIGGER words, which have no `seq` at all.
- DroneCAN time sync doesn't give FC HRT directly: it syncs a bus time (the FC's UTC clock: HRT + an offset known only on the FC). It only matters for the optional `RawIMU` path, where the FC does the mapping itself.

## Options considered and dropped

- **FreeRTOS / bare metal on an STM32F407/F427** (revision 2): would have had to rewrite the SCH16T driver, calibration, the DDS serializer and the network glue that PX4 already has, and would lose PX4's tooling. On an F4, PX4 has no Ethernet board support and 1 MB of flash is tight.
- **NuttX's FOC framework:** `stm32` family only, 2 instances, current-sensing based (see "FOC under NuttX").
- **SCH16T → PX4 over DroneCAN → Jetson over DDS** (revision 1): CAN2 limits it to ~400 Hz, the FC adds a hop, and the stream competes for TELEM2. Kept only as the optional EKF2 path.
- **SCH16T over MAVLink UDP to the Jetson** (`HIGHRES_IMU`, reusing `MavlinkDriver` with a UDP transport): no agent hop, but the VIO would have two IMU paths. DDS chosen since the VIO moves to DDS anyway.
- **SCH16T over USB CDC** (payload bus `HUB_USB3`): depends on `HUB_USB3` reaching the Jetson's hub. Fallback only.
- **Raw UDP struct / Cyphal/UDP / micro-ROS:** no sequence/versioning for free, niche tooling, or no gain over PX4's own client.
- **PX4 uXRCE-DDS on TELEM2** (`IMU_to_Jetson.md`): needs 2–3 Mbaud, flow control and a bandwidth budget. Ethernet removes all three; TELEM2 goes back to MAVLink as the fallback.
- **SCH16T on the FC's SPI6** (`IMU_to_Jetson.md`): a SPI run from the FC through the gimbal joints, and the gimbal's stabilization would depend on the FC.
- **ARK CANnode as the gimbal controller**: no motor drivers, 8 PWM outputs where 3 FOC drivers need 9, one I2C bus (AS5600 address clash), SPI connector without DRDY / nSYNC / nRESET.
- **XF C-200T** (complete gimbal, MAVLink, 12–18 V, 200 g payload): self-stabilizing, but no joint angles in its documented protocol and a closed controller.
- **CubeMars GL40 II** (motor with built-in driver, PWM/CAN position mode): ~107 g per motor, oversized for this payload.
- **Gimbal status over DroneCAN**: no faster than UART at this rate, and needs a PX4 bridge.

## Open items

1. **CSI through the gimbal:** the GenX320's MIPI ribbons must cross three moving joints. Check the cable length limit and whether a micro-coax or serializer (GMSL / FPD-Link) option exists. This decides whether the gimbal works at all.
2. H743/H753 pin map: RMII + 9 PWM (TIM1, TIM8, one general timer) + trigger capture + 2 SPI + FDCAN + UART, without clashing with PX4's HRT timer.
3. `CONFIG_ARCH_HIPRI_INTERRUPT` under PX4 on the H7: prerequisites, and FOC ISR jitter with PX4 loaded (no PX4 board uses it yet).
4. The `GIMBAL_DEVICE_SET_ATTITUDE` receive handler on the board, and the board's MAVLink component ID 154.
5. SCH16T calibration without `commander` on the board (hand-set `CAL_*`, offline fit, or include `commander`).
6. Board DDS namespace and the pairing of board and FC `camera_trigger` on the Jetson (by timing, not `seq`).
7. PHY coupling to the PAB switch port over the FFC (magnetics or capacitors), and the switch's real speed (`ethtool enP8p1s0`).
8. Onboard subnet and static IPs for the Jetson (second address on `enP8p1s0`), FC and board.
9. FC Ethernet params (`UXRCE_DDS_CFG` value, `MAV_x_*` UDP, free `MAV_x` slot, the FC's IP config): verify on the v6X. Measure PX4 CPU load and Jetson-side timestamp gaps at 1 kHz over Ethernet vs serial.
10. GenX320 trigger input voltage and level (for the buffer on the board).
11. Only for the optional EKF2 path: `uavcannode` on an H7 (no PX4 board does it), calibration applied twice, the 4-IMU limit, and the IMU consistency check with a moving SCH16T.
12. Velocity frame for EKF2: `IMU_to_Jetson.md` plans `VELOCITY_FRAME_BODY_FRD`, which needs the camera-to-body rotation (gimbal angles). Alternative: send velocity in the VIO's gravity-aligned frame (`VehicleOdometry` FRD earth-fixed frame, arbitrary heading) and let EKF2 align the heading. Check how EKF2 aligns an external-vision frame from velocity only.
13. Rewrite `IMU_to_Jetson.md`'s transport sections for Ethernet.

## Sources

- ARK: [Jetson PAB Carrier V3 pinout](https://docs.arkelectron.com/products/flight-controller/jetson-pabs/ark-jetson-pab-carrier-v3/hardware/pinout), [V3 Autopilot Connections](https://docs.arkelectron.com/products/flight-controller/jetson-pabs/ark-jetson-pab-carrier-v3/using-ark-os/autopilot-connections) (switch topology, `enP8p1s0` ↔ `eth0`), [V3 Connect](https://docs.arkelectron.com/products/flight-controller/jetson-pabs/ark-jetson-pab-carrier-v3/setup/connect), [V1 pinout](https://docs.arkelectron.com/products/flight-controller/jetson-pabs/ark-jetson-pab-carrier/hardware/pinout), [Payload Bus Breakout](https://docs.arkelectron.com/products/accessories/ark-pixhawk-payload-bus-breakout/hardware.md), [CANnode](https://docs.arkelectron.com/products/sensor/ark-cannode/hardware.md).
- PX4 Ethernet setup: https://docs.px4.io/main/en/advanced_config/ethernet_setup (not yet read for this note).
- Pixhawk Payload Bus standard DS-014: [pixhawk.org/standards](https://pixhawk.org/standards/).
- PX4 `main` 688262ce (Dec 11 2026): `src/drivers/imu/murata/sch16t`, `src/drivers/camera_capture`, `src/drivers/uavcannode/` (`UavcanNode.cpp`, `Publishers/RawIMU.hpp`, `Kconfig`), `src/drivers/uavcan/` (`uavcan_main.cpp`, `sensors/sensor_bridge.hpp`, `uavcan_drivers/hrt_clock.hpp`, `uavcan_drivers/stm32h7/`), `src/modules/mavlink/` (`mavlink_receiver.cpp`, `streams/GIMBAL_DEVICE_*.hpp`), `src/modules/gimbal/`, `src/modules/uxrce_dds_client/` (`module.yaml`, `dds_topics.yaml`), `msg/GimbalDevice*.msg`, `boards/ark/fmu-v6x/` (`default.px4board`, `nuttx-config/nsh/defconfig`), and NuttX submodule `drivers/motor/foc`, `arch/arm/src/stm32/stm32_foc.c`, `arch/arm/Kconfig`.
- [XF C-200T manual (Rotorama)](https://www.rotorama.com/assets/docs/c8c159842334b3a00b734193e3b426ef/51561-1/manual-c-200t-en.pdf), [DFRobot FIT1034](https://wiki.dfrobot.com/fit1034/), [CubeMars GL40 II](https://www.cubemars.com/product/gl40-II-kv82-5-gimbal-motor.html).
