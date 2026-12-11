# Gimbal board: STM32F4 on the payload bus (planned)

Plan (Dec 11 2026): the event cameras and the ARK SCH16T sit on a 3-axis brushless gimbal. A custom PCB mounted in the gimbal **base** runs the gimbal and sends the SCH16T's data to PX4. It connects to the FC through the ARK Jetson PAB Carrier **V3**'s Pixhawk Payload Bus.

Supersedes:
- `IMU_to_Jetson.md` "SCH16T on the FC's SPI6": the SCH16T now reaches PX4 over DroneCAN, not SPI6. Everything else in that note (DDS, `vehicle_imu`, camera trigger clock sync) still applies.
- `Ark SCH16T.md` "Wiring to the ARK Jetson PAB Carrier V1" (already superseded by the SPI6 plan).

Status: design only. PX4 details were read from PX4 `main` (Dec 11 2026), not tested on hardware.

## Overview

```
                 ┌──────────── camera plate ────────────┐
                 │ GenX320 ×2        SCH16T             │
                 └──┬──────────────────┬────────────────┘
       CSI ribbons  │   trigger pairs  │ SPI (flex, through the joints)
     (to carrier)   │        ┌─────────┴──────────────────────────┐
                    │        │ gimbal board (base): STM32F4        │
                    │        │ 3× FOC driver + 3× SPI encoders     │◀── 12 V motor power
                    │        └─────────┬──────────────────────────┘
                    │                  │ 30-pin payload bus FFC
                    ▼                  ▼
          Jetson CSI          FC (ARK FMU v6X) on the PAB V3
                                  │ TELEM2, uXRCE-DDS
                                  ▼
                               Jetson (MicroXRCEAgent → VIO)
```

Wires leaving the gimbal: the camera CSI ribbons, the payload bus FFC, and 12 V motor power (the payload bus carries no main power).

## Payload bus pins used (PAB V3, 30-pin 0.5 mm FFC)

| Pin | Signal | Use |
|---|---|---|
| 2 / 3 | `UART4_TX_EXT` / `UART4_RX_EXT` | MAVLink Gimbal v2 (PX4 `TEL4` = `/dev/ttyS3`) |
| 8 / 9 | `CAN2_P` / `CAN2_N` | DroneCAN: SCH16T `RawIMU`, time sync |
| 10, 14 | GND | Return for each trigger |
| 11 / 13 | `FMU_CH7_EXT` / `FMU_CH8_EXT` | Camera triggers A / B |
| 15 | `FMU_CAP_EXT` | Optional trigger feedback |
| 29 | `VDD_5V_PERIPH_nEN` | Optional: let the FC switch the board's logic supply |
| 1, 4, 7, 16, 19, 22, 27, 30 | GND | |

- `FMU_CH7/CH8` also appear on Avionics Primary pins 30/32: leave those unconnected.
- CAN1 (Avionics Primary 35/37) stays with the CAN GPS, so CAN2 belongs to the gimbal.
- Unused: I2C3, Ethernet, USB (`HUB_USB3`), `GPIO01`/`GPIO12` (1.8 V on the carrier page, 3.3 V on ARK's breakout page: check before using). USB is the fallback for a direct board → Jetson link (see Latency).
- ARK's Payload Bus Breakout (150 mm FFC) breaks these out to JST-GH for bench testing; its GPIO connector J7 has CH7, CH8 and CAP but only one GND.

Rest of the FC wiring (Avionics Primary, unchanged): SBUS (pins 1, 2, 4), CAN GPS on CAN1 (35, 37, power 13/15), DShot motors on `FMU_CH1–4` (25, 27, 29, 31).

## Hardware

- **MCU:** STM32F405/F446 class (168–180 MHz, FPU). Needs 9 center-aligned PWM channels (TIM1/TIM8 + general timers), a µs timestamp timer, one input-capture pin, 2 SPI buses, a UART with DMA, bxCAN. Check the pin mapping early.
- **Motor drivers:** 3 integrated 3-phase driver ICs (FETs inside, e.g. DRV8313 or TMC6300). Gimbal motors draw well under 1 A.
- **Motors:** 2804-class gimbal motors are enough for a light camera head. The DFRobot FIT1034 (2804, 220 KV, 12 V, ~0.03 Nm, 5.4–6.5 mm hollow shaft) works, but its AS5600 encoder has a fixed I2C address (0x36): use SPI encoders instead.
- **Encoders:** AS5048A or MT6701 (14-bit, SPI), one shared SPI bus with 3 chip selects.
- **SCH16T:** its own SPI bus with DRDY on an EXTI pin, nSYNC and nRESET. Keep the existing 11-pin pinout (`Ark SCH16T.md`). The cable crosses the gimbal joints: flex or twisted wires with interleaved grounds, SPI at 2–4 MHz, route it away from the motor phase wires.
- **Triggers:** `FMU_CH7/CH8` pass through the board to the cameras: buffer or level-shift to whatever the GenX320 trigger input needs (3.3 V from the FC may not be right), series resistor and ESD on the outgoing cable. Feed one trigger into a timer input capture as well.
- **Power:** 12 V from the battery (motor rated voltage), buck to 5 V, then an LDO for the MCU's 3.3 V so motor ripple doesn't reach the logic.

### Layout (drivers on the same board as the MCU)

Normal practice (STorM32, BaseCam, ODrive, B-G431B-ESC1). Noise is the thing to manage:
- 4-layer board, solid ground plane; motor power section in one area, joined to logic ground at one point near the power input; bulk + ceramic caps at each driver.
- Bridges and phase traces away from the SCH16T connector, CAN/UART, and the crystal.
- PWM ~20–25 kHz, center-aligned; read the encoders and start SCH16T DMA in the quiet middle of the PWM period where possible.
- Twist each motor's three phase wires. The IMU is already off-board on the camera plate.

## Firmware (STM32F4)

```
Priority (high → low)
 ├─ FOC ISR, 10–20 kHz       ×3: encoder → Park/Clarke → SVPWM (voltage mode, no current sensing)
 ├─ SCH16T DRDY EXTI         start SPI DMA, stamp the sample with the local µs timer
 ├─ CAN RX                   time-sync frames and node services into the libcanard queue
 ├─ Control loop, 1–2 kHz    attitude estimate (Mahony / complementary on the SCH16T)
 │                           → attitude error → joint space via encoder angles → per-axis PID → FOC targets
 ├─ Comms
 │   ├─ DroneCAN (libcanard): NodeStatus 1 Hz, GetNodeInfo, dynamic node ID,
 │   │    GlobalTimeSync slave, RawIMU ~400 Hz (Δθ/Δv over the window)
 │   └─ MAVLink (UART4, DMA, external/mavlink common dialect):
 │        HEARTBEAT 1 Hz (MAV_COMP_ID_GIMBAL = 154), GIMBAL_DEVICE_INFORMATION on request,
 │        RX GIMBAL_DEVICE_SET_ATTITUDE, TX GIMBAL_DEVICE_ATTITUDE_STATUS 50–100 Hz
 └─ Failsafe                 setpoint timeout → hold / neutral; encoder fault → motors off; watchdog
```

- `GIMBAL_DEVICE_SET_ATTITUDE`: quaternion `q` and/or angular rates; NaN = not commanded; flags for yaw lock, yaw in vehicle or earth frame, retract, neutral.
- `GIMBAL_DEVICE_ATTITUDE_STATUS` carries `q`, angular velocity, `delta_yaw`, failure flags. No per-joint angles.

## PX4 side

No source changes. Checked in PX4 `main`:

| Piece | Where | Setting |
|---|---|---|
| RawIMU → `sensor_gyro` / `sensor_accel` | `src/drivers/uavcan/sensors/gyro.cpp`, `accel.cpp`; `CONFIG_UAVCAN_SENSOR_ACCEL` default y | `UAVCAN_ENABLE` ≥ 2; `UAVCAN_SUB_IMU` (default 1) |
| Time-sync master | `_time_sync_master` in `src/drivers/uavcan/uavcan_main.cpp` | — |
| Gimbal manager | `CONFIG_MODULES_GIMBAL=y` (v6X build) | `MNT_MODE_IN` / `MNT_MODE_OUT` = MAVLink gimbal protocol v2, `MNT_MAV_COMPID` 154, `MNT_MAV_SYSID` = vehicle |
| MAVLink on UART4 | `CONFIG_BOARD_SERIAL_TEL4="/dev/ttyS3"` | `MAV_x_CONFIG` = TELEM 4, `MAV_x_MODE` = Gimbal (10) or Custom, `SER_TEL4_BAUD` ≥ 921600 |
| Camera trigger | `CONFIG_DRIVERS_CAMERA_TRIGGER=y` | Outputs 7/8 = Camera Trigger, `TRIG_INTERFACE` GPIO |

- The uXRCE-DDS topic list is compiled in (`generate_dds_topics.py` at build time), so the custom yaml needs a custom build of `ark_fmu-v6x_default`. It can live outside the PX4 tree as `$EXTERNAL_MODULES_LOCATION/msg/dds_topics.yaml`.
- The v6X build sets `CONFIG_UAVCAN_CANFD=y`; the F4's bxCAN is classic CAN only. Check CAN2's bitrate and mode.
- **DroneCAN has no gimbal support in PX4** (nothing gimbal- or mount-related in `src/drivers/uavcan`), hence MAVLink for the gimbal. **MAVLink can't carry an external IMU into PX4** (outside HITL), hence DroneCAN for the IMU.

### SCH16T over DroneCAN

- The CAN IMU appears as another `sensor_gyro` / `sensor_accel` instance, bus type 3 (UAVCAN) in its device ID, then `vehicle_imu` instance N. Confirm N and the ID (`sensors status`) and update the yaml.
- The FC applies `CAL_GYROn_*` / `CAL_ACCn_*` (including rotation) to it. The board sends uncalibrated, unrotated data.
- Set the board's RawIMU rate equal to `IMU_INTEG_RATE` (e.g. both 400 Hz), so `VehicleIMU` integrates N ≈ 1 and doesn't resample.
- Use the float32 integrals; RawIMU's `*_latest` fields are float16.
- 3 internal IMUs + the CAN IMU = 4. Probably the sensors module's limit: not checked in the source.
- The rotation between the SCH16T and the vehicle changes as the gimbal moves, so PX4's IMU consistency check (which compares all enabled IMUs with the primary) will likely complain. Check whether it blocks arming, and lower the SCH16T's priority / disable it from the check if needed.

### CAN2 bandwidth

RawIMU is ~48 B: ~8 classic CAN frames, ~1 kbit per message at 1 Mbit/s. **~400 Hz ≈ 40% bus load**; 1 kHz would saturate the bus. Estimated from the DSDL, not measured.

## Jetson side (over DDS on TELEM2)

| Direction | Topic | Notes |
|---|---|---|
| In | `/fmu/out/vehicle_imuN` | The SCH16T, sample time in PX4 time |
| In | `/fmu/out/gimbal_device_attitude_status` | `q`, rates. Default yaml has it at 20 Hz: raise to match the board |
| In | `/fmu/out/camera_trigger` | Clock sync, as in `IMU_to_Jetson.md` |
| Out | `/fmu/in/vehicle_command` | `DO_GIMBAL_MANAGER_CONFIGURE` once, then `DO_GIMBAL_MANAGER_PITCHYAW` |
| Out (optional) | `/fmu/in/gimbal_manager_set_attitude` | Full quaternion + rate control |

The Jetson talks to PX4's gimbal manager, never to the board. PX4 sorts out control between the Jetson, RC and QGC, and does ROI and frame conversions.

The VIO doesn't use the gimbal feedback: it builds the camera attitude from the SCH16T itself.

### Latency (estimates)

| Leg | ~Time |
|---|---|
| Board → FC: ~50 B frame on UART4 | 0.55 ms at 921600 (4.3 ms at 115200) |
| PX4 MAVLink receive thread; **timestamp taken here** (`hrt_absolute_time()`, the gimbal's own time is discarded) | 0.5–3 ms |
| PX4 → board: setpoints go out through the MAVLink send loop (the ~3.1 ms loop that limits HIGHRES_IMU) | 0–3 ms |
| Jetson ↔ PX4 over DDS | 1–5 ms each way, plus `rate_limit` spacing |
| **Jetson command → status round trip** | **~5–20 ms** |

- The status timestamp is 1–4 ms late at 921600, with ms jitter. Fine for pointing; the gimbal stabilizes itself at kHz on the board.
- If the Jetson ever needs a tight visual-servo loop (50+ Hz) or sample-exact gimbal angles: a direct board → Jetson link over the payload bus USB (STM32 USB FS as CDC serial, samples stamped in FC time from the board's synced clock). Check first that `HUB_USB3` reaches the Jetson's hub.

### TELEM2 bandwidth

Adds to the table in `IMU_to_Jetson.md`:

| Stream | Rate | ~kB/s |
|---|---|---|
| SCH16T `vehicle_imu` (CAN-limited) | ~400 Hz | ~32 (instead of ~80 at 1 kHz) |
| `gimbal_device_attitude_status` | 50 Hz | ~4 |

With `sensor_combined` at 1 kHz the total is ~110 kB/s: 2 Mbaud minimum, 3 Mbaud comfortable.

## Clock

The FC is the master clock:

| Data | Into PX4 time by | Accuracy |
|---|---|---|
| Camera events | FC trigger pulses → EXT_TRIGGER words, offset/drift fit | ~µs |
| SCH16T (board) | DroneCAN GlobalTimeSync | Sample time; residual to measure |
| Gimbal status | FC arrival time | 1–4 ms late, ms jitter |
| Board's own check | Input capture of the trigger vs `camera_trigger` timestamps | µs: measures the time-sync residual |

## Options considered and dropped

- **SCH16T on the FC's SPI6** (`IMU_to_Jetson.md`): a SPI run from the FC through the gimbal joints, and the gimbal's stabilization would depend on the FC.
- **Custom PX4 module streaming the SCH16T on UART4**: works, but needs PX4 code; DroneCAN RawIMU already exists.
- **ARK CANnode as the gimbal controller**: no motor drivers, 8 PWM outputs where 3 FOC drivers need 9, one I2C bus (AS5600 address clash), SPI connector without DRDY / nSYNC / nRESET.
- **XF C-200T** (complete gimbal, MAVLink, 12–18 V, 200 g payload): self-stabilizing, but no joint angles in its documented protocol and a closed controller.
- **CubeMars GL40 II** (motor with built-in driver, PWM/CAN position mode): ~107 g per motor, oversized for this payload.
- **Gimbal status over DroneCAN**: no faster than UART at this rate, and needs a PX4 bridge.

## Open items

1. **CSI through the gimbal:** the GenX320's MIPI ribbons must cross three moving joints. Check the cable length limit and whether a micro-coax or serializer (GMSL / FPD-Link) option exists. This decides whether the gimbal works at all.
2. GenX320 trigger input voltage and level (for the buffer on the board).
3. DroneCAN time-sync residual (measure with the trigger capture).
4. CAN2 bitrate and classic vs FD mode on the v6X.
5. The 4-IMU limit and the IMU consistency check with a moving SCH16T.
6. Velocity frame for EKF2: `IMU_to_Jetson.md` plans `VELOCITY_FRAME_BODY_FRD`, which needs the camera-to-body rotation (gimbal angles). Alternative: send velocity in the VIO's gravity-aligned frame (`VehicleOdometry` FRD earth-fixed frame, arbitrary heading) and let EKF2 align the heading. Check how EKF2 aligns an external-vision frame from velocity only.
7. Whether `HUB_USB3` on the payload bus reaches the Jetson (only needed for the direct USB fallback).
8. Final TELEM2 budget for the trimmed yaml.

## Sources

- ARK: [Jetson PAB Carrier V3 pinout](https://docs.arkelectron.com/products/flight-controller/jetson-pabs/ark-jetson-pab-carrier-v3/hardware/pinout), [V1 pinout](https://docs.arkelectron.com/products/flight-controller/jetson-pabs/ark-jetson-pab-carrier/hardware/pinout), [Payload Bus Breakout](https://docs.arkelectron.com/products/accessories/ark-pixhawk-payload-bus-breakout/hardware.md), [CANnode](https://docs.arkelectron.com/products/sensor/ark-cannode/hardware.md).
- Pixhawk Payload Bus standard DS-014: [pixhawk.org/standards](https://pixhawk.org/standards/).
- PX4 `main`: `src/drivers/uavcan/` (sensors, `uavcan_main.cpp`, `Kconfig`), `src/drivers/uavcannode/Publishers/RawIMU.hpp`, `src/modules/mavlink/mavlink_receiver.cpp` (gimbal status handler), `src/modules/uxrce_dds_client/` (`dds_topics.yaml`, `CMakeLists.txt`), `boards/ark/fmu-v6x/default.px4board`, `msg/GimbalDeviceAttitudeStatus.msg`.
- [XF C-200T manual (Rotorama)](https://www.rotorama.com/assets/docs/c8c159842334b3a00b734193e3b426ef/51561-1/manual-c-200t-en.pdf), [DFRobot FIT1034](https://wiki.dfrobot.com/fit1034/), [CubeMars GL40 II](https://www.cubemars.com/product/gl40-II-kv82-5-gimbal-motor.html).
