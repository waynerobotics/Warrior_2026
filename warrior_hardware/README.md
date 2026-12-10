# warrior_hardware

Real-robot hardware stack: a ros2_control `SystemInterface` plugin + a single
C++ node that owns every USB connection.

- Steer position → REV SPARK MAX controllers over **USB-SLCAN**.
- Drive velocity → swerve Arduinos as ASCII **`<DRV,…>`** frames over USB-serial.

See [../CLAUDE.md](../CLAUDE.md) for USB auto-connect rules, and
[../CHANGES.md](../CHANGES.md) for the byte-level SLCAN war stories.

## Architecture

```mermaid
flowchart TB
    CMDVEL["/cmd_vel"] --> CTRL[swerve_drive_controller]
    CTRL --> R2C[ros2_control]
    R2C --> BR["SwerveTopicBridge<br/>(warrior_system plugin)"]

    BR -->|"/warrior_swerve_command<br/>(3× SwerveCmd / tick)"| DRV

    subgraph DRV_NODE["warrior_driver (warrior_driver_node) — owns every USB port"]
        DRV[command fan-out]
    end

    DRV -->|"&lt;DRV,name,pct&gt;<br/>USB-serial"| ARD["02/03/04_swerve<br/>Arduino Nano ESP32 → Flipsky ESC"]
    DRV -->|"SLCAN setpoints<br/>USB-CDC, 1 port / controller"| SPK["02/03/04_spark<br/>REV SPARK MAX, position closed-loop"]

    ARD -.->|open-loop echo| DRV
    SPK -.->|"Status 0 / 2 frames"| DRV

    DRV -->|"/warrior_swerve_state"| BR
```

## Packages

| Package | Lang | Role |
|---|---|---|
| [warrior_driver/](warrior_driver/) | C++ | One node (`warrior_driver_node`), one process. Owns USB discovery + reconnect, fans `SwerveCmd` to drive Arduinos and SPARK MAXes, drains feedback, auto-calibrates steer on startup. |
| [warrior_system/](warrior_system/) | C++ | ros2_control `SystemInterface` plugin (`warrior_system/SwerveTopicBridge`). Bridges joint command/state interfaces ↔ `/warrior_swerve_command` & `/warrior_swerve_state`. See its [README](warrior_system/README.md). |

> Dev/debug Python helpers (SLCAN reference) live in
> [warrior_driver/scripts/](warrior_driver/scripts/) — they are run directly
> with `pixi run python`, not installed as ROS executables.

## Topics

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `/warrior_swerve_command` | `warrior_msgs/SwerveCmd` | bridge → driver | One per module per tick. `swerve_id ∈ {front,left,right}`, `steer_position_rad`, `drive_velocity_rad_s`. |
| `/warrior_swerve_state` | `warrior_msgs/SwerveState` | driver → bridge | One per module at update rate. Drive velocity is the **commanded** value echoed back (open-loop, no drive encoder); steer position/velocity come from SPARK MAX Status 2 / Status 1. |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | driver → * | Per-module + per-transport up/down, at `diagnostics_rate_hz` (default 1 Hz). |

Topic names are params (`command_topic` / `state_topic`); see
[warrior_driver.yaml](warrior_driver/config/warrior_driver.yaml).

## Devices

| Logical name | Transport | Discovered by |
|---|---|---|
| `02_swerve`, `03_swerve`, `04_swerve` | USB-serial ASCII | `<WHO>` → `<NAME,…>` handshake |
| `02_spark`, `03_spark`, `04_spark` | USB-SLCAN, **one port per controller** | VID:PID `0x0483:0xa30e` filter, then passive read of low 6 bits of any inbound CAN ID |

Each SPARK MAX is its own SLCAN-over-USB endpoint — no shared CAN bus / external
adapter. Logical-name ↔ CAN-id ↔ Arduino-name mapping lives under
`modules.<name>` (`drive_device_name`, `steer_device_name`, `spark_can_id`) in
[warrior_driver.yaml](warrior_driver/config/warrior_driver.yaml).

## Wire protocol

### Drive Arduinos

ASCII, `\n`-terminated, `<TYPE,...>` framing
([serial_protocol.hpp](warrior_driver/include/warrior_driver/arduino/serial_protocol.hpp)):

| Direction | Frame | Meaning |
|---|---|---|
| host → arduino | `<WHO>` | Identify. Reply `<NAME,XX_swerve>`. |
| host → arduino | `<DRV,XX_swerve,pct>` | Drive cmd, `pct ∈ −100..100`, filtered per `name`. Ack `<ACK,DRV,XX_swerve>`. |
| arduino → host | `<ERR,reason>` | Bad / unsupported frame. |

Watchdog: a swerve with no matching `<DRV,…>` for 500 ms returns to 0 %
(neutral PWM) → drive commands must be sent at ≥ 2 Hz.

### SPARK MAX (SLCAN over USB-CDC)

Per-controller USB port speaking CANable-style SLCAN ASCII
(`T<8-hex-id><1-hex-dlc><N*2-hex-bytes>\r`). Byte-exact helpers in
[sparkmax_frame.hpp](warrior_driver/include/warrior_driver/sparkmax/sparkmax_frame.hpp);
see [../CHANGES.md](../CHANGES.md) for the history behind each.

| Frame | Bytes | Purpose |
|---|---|---|
| **Channel open** | `S8\rO\r` | Adapter cmd (not a CAN frame). Cold SPARK MAX boots with CAN channel CLOSED — every `T…` is dropped until this is sent once at port open. `SLCAN_OPEN_SEQUENCE`. |
| **Mode bitmask** | `T02052C808<bitmask>00000000000000\r` | Enables controllers to follow setpoints. Byte 0 is a **device-id bitmask** `(1 << device_id)`, OR-able — **not** a control-mode enum. `make_mode_frame()`. |
| **Enable** | `T000502C0101\r` | FRC-style enable heartbeat (broadcast). `ENABLE_FRAME`. |
| **Telemetry enable** | id `0x02050400 \| can_id`, dlc 4, `7C 00 FF FF` | One-time: turns on Status 2-6 (position) on a cold controller. `make_enable_telemetry_frame()`. |
| **Position setpoint** | id `0x02050100 \| can_id`, `float32_le(rot) + float32_le(0)` | api_class 0, api_index 4. `encode_arbitration_id()` + `encode_position_payload()`. |

Mode + enable are sent every tx tick (~50 Hz). Status frames decoded as
api_class `0x2E`: **Status 0** = applied output + faults (offset 0..3),
**Status 1** = velocity, **Status 2** = position float32 at payload offset **4**.

## Build & run

```bash
pixi run build
pixi shell
```

Then, inside that shell:

```bash
# Driver alone (owns USB connections; auto-calibrates steer on startup):
ros2 launch warrior_driver warrior_driver.launch.py

# Xbox teleop with the driver separate from the upper layers (2 terminals):
pixi run launch-driver   # = ros2 launch warrior_driver warrior_driver.launch.py
pixi run launch-teleop   # = warrior.real.launch.py (same as main; no driver)

# One-shot Xbox teleop (controller + bridge + driver + joystick):
pixi run launch-real
```

> The one-shot teleop launch **owns** `warrior_driver` — don't also start the
> driver separately. See
> [warrior_bringup/README.md](../warrior_bringup/README.md).

## Steer calibration (once per SPARK MAX power-up)

There is **no** separate calibration node — `warrior_driver_node` calibrates
itself on startup when needed. It gates normal operation until every module's
forward encoder offset is known
([swerve_driver_node.cpp](warrior_driver/src/swerve/swerve_driver_node.cpp) →
`auto_calibrate()`).

Per module, the node:

1. Waits for the SPARK MAX (`spark_can_id`) to connect and stream fresh Status 2.
2. **Reuses the saved offset** if the SPARK's power session matches the saved
   `calib_session` (see below) and `calib.force` is false — no wheel pose
   needed, done. Otherwise it calibrates:
3. Averages `calib.samples` raw encoder readings (default 100; warns if stddev
   > 0.1 rot — wheel moved).
4. Subtracts the module's calibration pose `calib_heading_deg` and stores the
   result as `encoder_pos_forward`, the reading the wheel would have pointing
   straight forward.

When all modules are recorded it writes (unless every module was reused)
[steer_calibration.yaml](warrior_driver/config/steer_calibration.yaml) (path =
`calib.write_path`) and enters normal operation. If a module never connects
within `calib.timeout_s` (default 60 s) it logs FATAL and shuts down.

| Param | Default | Meaning |
|---|---|---|
| `calib.samples` | 100 | Encoder readings averaged per module |
| `calib.timeout_s` | 60 | Hard deadline for all modules to connect |
| `calib.write_path` | (set by launch) | Where the calibration YAML is written |
| `calib.force` | false | Recalibrate even if the power session matches (launch arg `calibrate:=true`) |

### Why once per power-up is enough

The SPARK MAX encoder count zeroes only when the controller resets; while it
stays powered (12 V, or just USB — USB alone keeps the logic alive) it keeps
counting, even with the driver stopped and the wheels turned by hand. So the
offset stays valid across driver restarts.

A SPARK reset always drops and re-enumerates its USB device, and Linux then
assigns a new `devnum`. The driver therefore stores, per module,
`calib_session = "<boot_id>/<usb serial>/<bus>-<devnum>"` and the raw
reading `calib_reading` taken at the calibration pose. On reuse,
`encoder_pos_forward` is recomputed from `calib_reading` with the *current*
`steer_sign` / `calib_heading_deg` / gear, so editing those in
`warrior_driver.yaml` takes effect without recalibrating. On startup a different session (SPARK power cycle,
USB replug, Jetson reboot) or an unreadable one triggers a recalibration of
that module; the log says which (`same power session -> reusing` vs.
`... -> calibrating: wheel must be at X deg NOW`). Zeroing the position from
REV Hardware Client does not change the session — use `calibrate:=true` then.

### Calibration procedure

Each wheel is set to its **calibration pose** `modules.<name>.calib_heading_deg`
(robot frame, CCW positive) instead of straight forward. The defaults square
every wheel to its own module, which is easier to eyeball on the 120° chassis:

```
            ↑            front:   0°  (straight forward)
          [ F ]
         /     \
     ↖ [L]-----[R] ↗     left:  +30°  (forward-left)
                         right: -30°  (forward-right)
```

1. After powering up the SPARK MAXes (or whenever unsure), physically set each
   wheel to its calibration pose before launching. Keep the wheels still
   during calibration.
2. `pixi run launch-driver` (or `pixi run launch-real`). It calibrates,
   writes `steer_calibration.yaml`, then keeps running. Later restarts in the
   same power-up reuse it whatever the wheel angle. To force a new
   calibration: `pixi run launch-driver calibrate:=true`.
3. Check: with no motion command, a zero command should point **all three**
   wheels straight forward.

`steer_calibration.yaml` is auto-loaded after `warrior_driver.yaml` on the next
launch (overriding `encoder_pos_forward`) — **do not hand-edit it**.

### How the offset is used

The driver converts an algorithm steer angle $\theta$ (robot frame, rad) to an
encoder target in motor rotations as

$$\theta_{motor} = s \cdot \theta \cdot \frac{G}{2\pi} + e_{fwd}$$

(then snapped to the equivalent turn nearest the current reading), and at
calibration

$$e_{fwd} = \bar\theta_{motor} - s \cdot h \cdot \frac{G}{2\pi}$$

where $G$ = `steer_motor_rot_per_module_rot`, $s$ = `steer_sign`, $h$ =
`calib_heading_deg` in radians and $\bar\theta_{motor}$ the averaged reading.
See [unit_conversions.hpp](warrior_driver/include/warrior_driver/swerve/unit_conversions.hpp).

**Steer smoothing.** The target is not sent as-is: each 50 Hz tick the
setpoint moves toward it through a first-order low-pass with time constant
`steer_smoothing_tau_s` (default 0.2 s, roughly what gz_ros2_control does to
position commands in simulation), optionally capped at
`max_steer_rate_rad_s`. Without it the SPARK MAX position PID slams into
every new target at near full output. Set either to 0 to disable; raise tau
for gentler turns. The setpoint restarts from the measured position whenever
commands stop or the SPARK reconnects.

## SPARK MAX troubleshooting

Dev tools in [warrior_driver/scripts/](warrior_driver/scripts/) (run with
`pixi run python`):

| Tool | What it does |
|---|---|
| `nudge_sparks.py` | Open every detected SPARK MAX, nudge each +5 rot, print live position / applied output / faults. End-to-end wiring + REV-config check. |
| `sniff_usb.py` | usbmon decoder: every SLCAN byte host↔controller. Compare your traffic against REV Hardware Client. |
| `probe_status2.py` | Replay REV's telemetry-enable bytes; verify Status 2 turns on. |
| `wheel_sweep_test.py` | Bench sweep, all modules through 0–360° at 10 % drive — see [WHEEL_SWEEP_TESTPLAN.md](warrior_driver/WHEEL_SWEEP_TESTPLAN.md). |

A C++ equivalent of `nudge_sparks` ships as the `nudge_sparks_cli` executable.

If a SPARK MAX sends **zero** bytes back even with enable frames blasting at it:
12 V not powered; CAN channel closed (missing `S8\rO\r`); Status 0/2 disabled in
REV; or a bad USB cable. See [../CLAUDE.md](../CLAUDE.md) rules 5, 11, 12.
