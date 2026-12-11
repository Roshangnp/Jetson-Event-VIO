# IMU and camera trigger from PX4 to the Jetson over uXRCE-DDS (planned)

Plan: replace MAVLink on TELEM2 (`/dev/ttyTHS1`) with PX4's uXRCE-DDS client, and send to the Jetson:
- `sensor_combined` (best of the ARK FMU v6X's three internal IMUs);
- the `vehicle_imu` of an ARK SCH16T mounted rigidly next to the camera (now on the gimbal, reaching PX4 over DroneCAN: see `gimbal_board.md`);
- `camera_trigger` events.

The FC drives the GenX320's trigger input, so camera time and PX4 time are tied together in hardware.

Why: HIGHRES_IMU over MAVLink tops out at ~320 Hz. PX4's MAVLink loop (1.5 ms minimum sleep plus work, ~3.1 ms) sends only the newest sample, and no baud rate or requested interval changes that. The DDS client wakes on uORB updates and isn't tied to that loop.

Status: not started. Everything below was read from PX4 `main` (commit `50a53ef`, Dec 10 2026), not tested on hardware.

This supersedes the Jetson-side SPI plan in `Ark SCH16T.md`. The sensor details there still apply.

**Update (Dec 11 2026):** the cameras and SCH16T move onto a gimbal, and the SCH16T reaches PX4 through a custom gimbal board over DroneCAN on CAN2 (`gimbal_board.md`), not SPI6. The SPI6 section below is kept for reference. The CAN link limits the SCH16T's `vehicle_imu` to ~400 Hz, and the yaml gains `gimbal_device_attitude_status`.

## Clock sync through the camera trigger

- PX4's `camera_trigger` module (`TRIG_INTERFACE` GPIO or PWM) pulses the GenX320's trigger input and publishes a `camera_trigger` uORB message for each pulse: `timestamp`, `timestamp_utc`, `seq`, `feedback`. A plain timer PWM channel publishes nothing, so the module is required.
- The camera writes an **EXT_TRIGGER (0xA)** word with a camera timestamp for each pulse. Today these fall into the histogram `default:` case.
- Pairing them by `seq` and fitting offset and drift maps every event into PX4 time. IMU samples already carry PX4 timestamps, so transport jitter and agent latency don't affect alignment.
- **10–50 Hz is enough** for offset and drift. 1 kHz would only use link bandwidth, and needs `TRIG_ACT_TIME` well under 1 ms.
- To check: whether the camera board and the `genx320-jetson-build` driver expose the trigger input, and whether EXT_TRIGGER words actually show up in a capture.

## PX4's IMU pipeline (main)

```
IMU chip (on-chip anti-alias filter; ICM-42688-P / IIM-4265x run 8 kHz FIFO)
  │  driver reads the FIFO every 1/IMU_GYRO_RATEMAX (rounded to 125 µs)
  ├─ sensor_gyro_fifo   @ RATEMAX: every raw sample of the batch
  └─ sensor_gyro/accel  @ RATEMAX: trapezoidal average of the batch (PX4Gyroscope::updateFIFO)
        │
        ├─ CONTROL: VehicleAngularVelocity: low-pass (IMU_GYRO_CUTOFF 40 Hz) + notches on every raw sample,
        │           minus EKF2's bias → vehicle_angular_velocity @ RATEMAX → mc_rate_control @ RATEMAX
        │           VehicleAcceleration: low-pass (IMU_ACCEL_CUTOFF 30 Hz), minus EKF2's bias → vehicle_acceleration
        │
        └─ ESTIMATOR: VehicleIMU (one per IMU): integrates N sensor_gyro messages with coning correction,
                      then calibration (offset, scale, thermal) + rotation → vehicle_imu (Δθ, Δv)
                        └─ VotedSensorsUpdate picks the primary → Δ/dt → sensor_combined → EKF2 (single-EKF mode)
```

- **No low-pass on the estimator path, on purpose.** An increment keeps all the motion in its window, integrating 8 kHz samples is the correct anti-aliasing before decimating, and the EKF handles noise with its own model. The controller has no noise model: it needs a quiet D-term and resonance notches, so it accepts the lag. Don't use `vehicle_angular_velocity` / `vehicle_acceleration` for VIO: they're lagged, notch-distorted, and have EKF2's bias already subtracted.
- **`sensor_combined` adds no processing.** It picks an IMU and divides by dt; EKF2 multiplies straight back. In multi-EKF mode (`SENS_IMU_MODE` 0/3, `EKF2_MULTI_IMU` ≥ 2) EKF2 reads `vehicle_imu` directly.
- **Coning correction** (`src/modules/sensors/Integrator.hpp`): rotations don't commute, so out-of-phase oscillation on two axes gives a net rotation about the third that a plain integral misses. PX4 adds `β += ½ (α + Δα_prev/6) × Δα` for each sub-increment. The sub-increments are `sensor_gyro` messages, so the correction needs N ≥ 2 per window. Δv has no sculling correction (negligible over 1 ms). The VIO combines successive increments with the exponential map.
- `vehicle_imu.timestamp_sample` is the last gyro sample in the window, i.e. the window's end. The accel window can end slightly offset from it.

### Rates

`vehicle_imu` integrates N = round(integration interval ÷ `sensor_gyro` interval) messages, with a minimum of 1. For FIFO IMUs its rate is about **min(`IMU_INTEG_RATE`, `IMU_GYRO_RATEMAX`)**. `sensor_combined` is published once per new sample from the primary IMU, at the same rate.

| `IMU_GYRO_RATEMAX` | `IMU_INTEG_RATE` | `vehicle_imu` / `sensor_combined` |
|---|---|---|
| 400 (default) | 200 (default) | 200 Hz |
| 400 | 400 (current setting) | 400 Hz |
| 400 | 1000 | 400 Hz (limited by RATEMAX) |
| 1000 | 1000 | 1 kHz (N = 1, no coning within a window) |
| **2000** | **1000** | **1 kHz (N = 2)**: plan |

- `IMU_INTEG_RATE` max is 1000 (the enum only lists up to 400). Both parameters need a reboot.
- **Side effect:** RATEMAX is also the rate-controller and actuator-output rate, so FC CPU load goes up and the outputs must keep up (DShot is fine, 400 Hz PWM isn't). If 2000 is too heavy, use 1000/1000.
- Check on the FC: `listener vehicle_imu_status` (`gyro_rate_hz`, `gyro_raw_rate_hz`).

### `sensor_combined` caveats

- The sensors module wakes only on `vehicle_imu` **instance 0** and reads the latest sample of the selected IMU. If the primary isn't instance 0, samples go out up to one period late and are occasionally skipped. Check `sensors status`. On the Jetson, compare `gyro_integral_dt` with the gap between consecutive timestamps.
- The selected IMU can switch mid-flight, gyro and accel can come from different chips, and the message has no device ID. Publish `sensor_selection` (only sent on change) and inflate the VIO's bias covariance when it changes.
- Keep `SENS_IMU_MODE` at 1 (ARK default) or 2.
- On the Jetson: Δθ = `gyro_rad` × `gyro_integral_dt`, Δv = `accelerometer_m_s2` × `accelerometer_integral_dt`. `timestamp` is the end of the gyro window; accel time is `timestamp + accelerometer_timestamp_relative`.

## SCH16T on the FC's SPI6 (superseded by `gimbal_board.md`)

The ARK FMU v6X board config (`boards/ark/fmu-v6x/src/spi.cpp`) has SPI6 as an external bus with two chip selects, each with a DRDY line. The board build includes `CONFIG_DRIVERS_IMU_MURATA_SCH16T`. Internal IMUs depend on the hardware revision: ARKV6X000 has IIM-42652 + 2× ICM-42688-P, 001 has 3× IIM-42653, 002 has 3× LSM6DSV32X. `rc.board_defaults` gives the SPI1 IMU priority 100, and the heater regulates on that IMU.

| Param | Value | Why |
|---|---|---|
| `SENS_EN_SCH16T` | 1 (default 0) | `rc.sensors` runs `sch16t -S start` (external SPI). Samples are stamped with the DRDY interrupt time. |
| `SCH16T_GYRO_FILT` | 3–5 (235–370 Hz) or 6 (bypass); **default 2 = 68 Hz** | The default is an on-chip low-pass on the estimator path (several ms of lag). Check in the datasheet whether decimation is enough anti-aliasing with the filter bypassed. |
| `SCH16T_ACC_FILT` | 6 (bypass, default) | |
| `SCH16T_DECIM` | 2 (2950 Hz) | See the rates below; default is 4 (738 Hz) |
| `CAL_GYROn_ROT` / `CAL_ACCn_ROT` | Its mounting orientation | Started without `-R`; an external sensor's rotation comes from its calibration slot, not `SENS_BOARD_ROT`. Set before the accel calibration. |
| `CAL_GYROn_PRIO` / `CAL_ACCn_PRIO` | Leave at 25, or set 1. **Never 0.** | Priority 0 disables the sensor, and `VehicleIMU` then publishes nothing for it. External sensors default to 25, below the internal 50/100, so it's selected only if all internal IMUs fail. |

The SCH16T has no FIFO: one `sensor_gyro` per sample at the decimated rate, so `IMU_GYRO_RATEMAX` doesn't apply. With `IMU_INTEG_RATE` 1000:

| `SCH16T_DECIM` | Raw | `vehicle_imu` |
|---|---|---|
| 4 (default) | 738 Hz | 738 Hz |
| 3 | 1475 Hz | 1475 Hz (N = 1: every sample published) |
| **2** | 2950 Hz | **~983 Hz (N = 3, coning with 3 sub-steps)** |

### Identifying the IMU

Every `vehicle_imu` carries `gyro_device_id` / `accel_device_id`. The instance number is only the driver start order and shifts if an IMU fails to probe. Pick the instance in the yaml, then check the ID on every sample on the Jetson.

Device ID (`src/lib/drivers/device/Device.hpp`): bits 0–2 bus type (1 I2C, 2 SPI, 3 UAVCAN, 4 SIM, 5 SERIAL, 6 MAVLINK), 3–7 bus number, 8–15 address, 16–23 devtype (`src/drivers/drv_sensor.h`). Expect the SCH16T as devtype `0x5B`, SPI, bus 6. Other devtypes: ICM-42688-P `0x26`, IIM-42652 `0x2B`, BMI088 gyro/accel `0x66`/`0x6A`.

```python
def decode(dev_id):
    return dict(bus_type=dev_id & 0x7, bus=(dev_id >> 3) & 0x1F,
                address=(dev_id >> 8) & 0xFF, devtype=(dev_id >> 16) & 0xFF)
```

On the FC: `sensors status`, `listener vehicle_imu -i N`, or the `CAL_GYROn_ID` params. I couldn't confirm the start order from the scripts; the SCH16T is probably instance 3.

## Calibration

Through PX4 / QGC:
- Gyro calibration (offsets).
- Accel calibration (six orientations; all accels at once; the SCH16T must be fixed to the vehicle and its rotation set first).
- Thermal calibration (optional): `SENS_EN_THERMAL` is 1 by the ARK default, and the SCH16T isn't heated.
- `SENS_IMU_AUTOCAL` won't refine the SCH16T: it uses EKF2's bias estimates, and EKF2 doesn't use this IMU. The VIO estimates its bias online.

Outside PX4:
- Camera–IMU extrinsics: rotation (and ideally translation) between the SCH16T and the camera, e.g. gyro vs rotation from event flow. `CAL_*_ROT` is only coarse 90°/45° steps.
- Time offset: handled by the camera trigger.
- Noise model: Allan variance for gyro/accel noise density and bias random walk.

After enabling: PX4's IMU consistency check compares all enabled IMUs with the primary. A wrong rotation, or different vibration on the SCH16T's mount, can block arming ("gyros/accels inconsistent"). Fix the rotation before raising thresholds.

## uXRCE-DDS setup

- PX4 runs the client; the Jetson runs **MicroXRCEAgent** on `/dev/ttyTHS1`, which republishes onto DDS (Fast DDS). ROS 2 isn't required: the VIO can link Fast DDS directly with the `px4_msgs` types, which must match the firmware version. Decision: keep the VIO a single process without ROS 2; an optional ROS 2 node later for visualization only.
- The client takes the whole port: `UXRCE_DDS_CFG` = TELEM2, `MAV_1_CONFIG` = 0. Other params: `SER_TEL2_BAUD`, `UXRCE_DDS_FLCTRL` (RTS/CTS, if wired), `UXRCE_DDS_SYNCT` / `SYNCC` (time sync with the agent), `UXRCE_DDS_DOM_ID`, `UXRCE_DDS_KEY`, `UXRCE_DDS_NS_IDX`, `UXRCE_DDS_PTCFG`.
- Topics are compiled in from `src/modules/uxrce_dds_client/dds_topics.yaml`, so this needs a custom PX4 build.

### `rate_limit` (main)

| In the yaml | Meaning |
|---|---|
| absent | 4 ms gate (`UXRCE_DEFAULT_POLL_INTERVAL_MS`): **at most 250 Hz** |
| `N` | round(1000/N) ms, minimum 1 ms; forwards only the latest sample per wake-up |
| `0` / `unlimited` | no gate; drains the uORB queue on each wake-up |

- Use `unlimited` for 1 kHz data. A 1 ms gate drops samples that arrive slightly early.
- `vehicle_imu` and `sensor_combined` have uORB queue length 1, so the client must wake within 1 ms. Watch for timestamp gaps. `camera_trigger` has queue length 2.
- Publications go out on the best-effort stream, so drops are silent.
- `instance: N` selects a uORB instance and appends N to the topic name.
- The stock yaml publishes `sensor_combined` with no limit (250 Hz cap) plus ~30 other topics (odometry 100 Hz; attitude, local/global position, GNSS 50 Hz; …). `vehicle_imu` and `camera_trigger` aren't in it. Trim it to what the VIO needs.

### Planned yaml

```yaml
publications:
  - topic: /fmu/out/sensor_combined
    type: px4_msgs::msg::SensorCombined
    rate_limit: 100.                     # cross-check / fallback; `unlimited` if the VIO runs on it
  - topic: /fmu/out/sensor_selection
    type: px4_msgs::msg::SensorSelection
  - topic: /fmu/out/vehicle_imu          # becomes /fmu/out/vehicle_imu3
    type: px4_msgs::msg::VehicleImu
    instance: 3                          # the SCH16T (via DroneCAN, bus type 3): confirm, and check gyro_device_id on the Jetson
    rate_limit: unlimited
  - topic: /fmu/out/camera_trigger
    type: px4_msgs::msg::CameraTrigger
    rate_limit: unlimited
  - topic: /fmu/out/timesync_status
    type: px4_msgs::msg::TimesyncStatus
    rate_limit: 10.
  - topic: /fmu/out/vehicle_status
    type: px4_msgs::msg::VehicleStatus
    rate_limit: 5.
  - topic: /fmu/out/gimbal_device_attitude_status   # gimbal_board.md
    type: px4_msgs::msg::GimbalDeviceAttitudeStatus
    rate_limit: 50.
  - topic: /fmu/out/vehicle_command_ack
    type: px4_msgs::msg::VehicleCommandAck
  - topic: /fmu/out/vehicle_odometry     # EKF2 estimate: ground truth during development only
    type: px4_msgs::msg::VehicleOdometry
    rate_limit: 20.
subscriptions:
  - topic: /fmu/in/vehicle_visual_odometry
    type: px4_msgs::msg::VehicleOdometry
  - topic: /fmu/in/vehicle_command
    type: px4_msgs::msg::VehicleCommand
```

### Bandwidth

921600 baud ≈ 92 kB/s; XRCE framing adds ~20 B per message.

| Stream | Payload | ~kB/s |
|---|---|---|
| SCH16T `vehicle_imu` @ ~1 kHz | 60 B | ~80 |
| `sensor_combined` @ 1 kHz | 48 B | ~70 |
| `sensor_combined` @ 100 Hz | 48 B | ~7 |
| `camera_trigger` @ 20 Hz | 21 B | ~1 |
| `vehicle_odometry` @ 20 Hz | ~110 B | ~3 |

Both IMU streams at 1 kHz need **3 Mbaud**; with `sensor_combined` at 100 Hz, 2 Mbaud is comfortable. Test signal integrity on the cable.

## Messages (main)

- `VehicleImu`: `timestamp`, `timestamp_sample`, `accel_device_id`, `gyro_device_id`, `delta_angle[3]` (rad, FRD), `delta_velocity[3]` (m/s, FRD, gravity included), `delta_angle_dt` / `delta_velocity_dt` (`uint32` µs), clipping bits, calibration counts. No EKF bias subtracted.
- `SensorCombined`: `timestamp` (= gyro `timestamp_sample`), `gyro_rad[3]`, `gyro_integral_dt`, `accelerometer_timestamp_relative`, `accelerometer_m_s2[3]`, `accelerometer_integral_dt`, clipping bits, calibration counts.
- `SensorSelection`: `timestamp`, `accel_device_id`, `gyro_device_id`.
- `CameraTrigger`: `timestamp`, `timestamp_utc`, `seq`, `feedback`.
- `VehicleOdometry` (REP 147): EKF2 publishes NED position, quaternion, NED velocity, body angular velocity, variances, and a `reset_counter` whose changes mean state jumps. ~100 Hz from `EKF2::PublishOdometry`.

## Velocity back to PX4

`/fmu/in/vehicle_visual_odometry` (`VehicleOdometry`) goes straight to EKF2:
- `velocity_frame = VELOCITY_FRAME_BODY_FRD`, with `velocity` and `velocity_variance` set (with the camera on a gimbal this needs the camera-to-body rotation: see open item 6 in `gimbal_board.md`);
- `position`, `q` and their variances NaN (marked invalid), so EKF2 fuses velocity only;
- `timestamp_sample` = when the velocity is valid, in PX4 time (from the trigger clock mapping).

PX4 side: `EKF2_EV_CTRL` (velocity bit), `EKF2_EV_DELAY`, `EKF2_EVV_NOISE` (variance floor).

## Repo changes

- `imu_dds` behind the existing `imu` interface (alongside `imu_mavlink`). Consider adding `dt_us` and clipping to the samples so the estimator integrates exact increments and can see gaps.
- EXT_TRIGGER (0xA) decoding in `evt21Decoder` plus a trigger ring next to the histograms; the camera↔PX4 offset/drift fit.
- `MavlinkDriver` / `imu_mavlink` stay in the repo but leave TELEM2.

## To check

- GenX320 trigger input and EXT_TRIGGER words in a capture.
- `camera_trigger` at 10–50 Hz with a short `TRIG_ACT_TIME`.
- FC CPU load at `IMU_GYRO_RATEMAX` 2000 with the SCH16T at 2950 Hz (`top`, perf counters, `sch16t` "DRDY missed").
- The SCH16T's instance number and device ID.
- Timestamp gaps on the Jetson at 1 kHz through the agent.
- Max reliable baud on TELEM2 ↔ `ttyTHS1` (2–3 Mbaud), and whether RTS/CTS are wired.
- Primary IMU is instance 0 (`sensors status`).
