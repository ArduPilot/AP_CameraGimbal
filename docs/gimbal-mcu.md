# Replacement firmware for the gimbal MCU

What the firmware has to do, and why. [gimbal_mcu/README.md](../gimbal_mcu/README.md) says what exists, how to
build and test it, and what does not work yet. The first target is the SIYI A8 mini.

## 1. Ownership and boundaries

| Component | Responsibility |
| --- | --- |
| Vehicle running ArduPilot | Gimbal manager, pilot and mission commands, aircraft state |
| Camera Linux processor | AP_CameraGimbal camera application, imaging, video, network routes, existing web interface, logs and camera configuration |
| Gimbal MCU | External UART, MAVLink gimbal device, control arbitration, estimation, stabilization, sensors, actuators, calibration, limits and faults |
| Simulation | Virtual clock, sensors, mechanics, fault injection, traces and replay. Execute the same portable controller as the board. |

Keep public camera behavior compatible with the stock gimbal. Preserve default
SITL and camera-only packaging. Retain necessary platform components and list
them in the release notes. Replacing the camera and gimbal applications does
not require replacing the Linux kernel, ISP, root filesystem or bootloaders.

### One interface for people and scripts

Extend the existing A8 server in `web/mt11-web.cpp` and `web/webroot/`.
Reuse its existing access checks, browser sessions, scripted client support
and request handlers. No additional roles, accounts, login, server or direct
browser-to-MCU connection. Keep client-visible behavior independent of MCU type.

| Existing page | Required behavior |
| --- | --- |
| Status | Show both firmware versions, active mode, control owner, measured pose, health, faults and freshness. Mark unavailable readings stale. |
| Parameters | Show supported settings, units and bounds. Validate and save, then read back confirmed values. Preserve calibration and reject incompatible settings. |
| Live | Retain video, zoom, centre, bounded manual controls and stop. Respect ownership, disconnect expiry and takeover. |

Document how a scripted client uses those same handlers. Return stable field
names and explicit failures. Linux forwards supported operations through the
camera service. The MCU retains final authority over physical limits, faults
and command expiry. Reading or saving settings never arms or moves a drive.

**Acceptance.** Change a setting in the browser and read it back from a
script. Reverse the direction, restart and verify persistence. Reject an invalid
change without altering the last good value. Test overlapping pilot and browser
commands, disconnect during motion, stale data and reconnection. A retry must
never replay a motion request or write a setting twice.

### Source layout

Keep `gimbal_mcu/core/` portable. Put abstract interfaces in `hal/`, reusable
sensor and drive code in `drivers/`, hardware selection and startup in
`boards/<name>/`, protocol adapters in `protocols/`, models in `sim/` and
fixtures in `tests/`, all under `gimbal_mcu/`. Keep Linux and web integration
in the existing `camera_app/` and `web/` trees.

## 2. C++ interface and timing

Use **GNU C++17** with `-fno-exceptions -fno-rtti`. Follow the
[ArduPilot style guide](https://ardupilot.org/dev/docs/style-guide.html).
Use four spaces, lower-case functions and variables with underscores,
capitalized class names separated by underscores and scoped enums. Keep the
core independent of an OS, vendor headers, heap allocation and the C++ standard
library. Keep `gimbal_mcu/core/axis_pid.h`
as the numerical reference. Use Python for host
tests and simulation. Never maintain separate host and board control laws.

| Quantity | Convention |
| --- | --- |
| Angle, rate, acceleration | `angle_rad`, `rate_rads`, `accel_radss` |
| Time and frequency | Monotonic `uint64_t now_us`, `timeout_ms`, `dt_s`, `sample_hz` |
| Frames and axis order | Frame before unit, e.g. `gyro_body_rads`. Roll, pitch, yaw internally. Scalar-first MAVLink quaternions. |
| Degree boundaries | `pitch_deg`, `rate_degs`, `angle_cd` for hundredths. SIYI fields in tenths use explicit raw counts. |
| Mechanical torque | `torque_nm` for N·m, a project convention |

Convert once at the boundary. Test both signs, 900 SIYI angle counts → 90° →
π/2 rad and nearest-count round trips. At π rad/s, an unconstrained 1,000 µs
tick advances by 0.00314159 rad within 1e−7 rad.

### Portable tick contract

Implement a caller-owned `Gimbal::Controller` with explicit initialization,
arm, disarm, fault clear and `step(now_us, sample, command, output)`.
Each instance owns its state. Test two instances interleaved.

| Record | Minimum fields |
| --- | --- |
| Sample | Timestamp, valid axes, angles and rates. Require valid timestamped aircraft attitude before earth-frame control. |
| Command | Source, receipt and expiry timestamps, mode, frame, axis mask, target angles and rates. A null command means no new request. |
| Output | Enabled mask, per-axis drive kind and corresponding torque, angular speed or position, fault bits. Zero position is a valid setpoint. |

1. Begin each tick inhibited. Snapshot complete inputs. Establish time on the first tick without enabling output.
2. Reject stale, future, reversed or non-finite active inputs. Check time ordering before unsigned subtraction. Enforce profile timing bounds. Never integrate across a missed deadline or reboot.
3. Apply travel, speed and acceleration limits before control. Clamp limited yaw and wrap continuous yaw only. Seed from the measured pose only when arming. While a drive is enabled, no mode change, expiry or takeover may move a demand faster than the profile's speed limit, so each continues from the present setpoint.
4. Publish all enabled axes together. A failure on any required axis inhibits every output in that tick. Explicitly disable unused channels in the driver.
5. Keep parsing, storage, logging and blocking operations outside the tick. Track saturation, dropped messages and overruns. Start simulation at 1 ms. Measure real board deadlines separately.

## 3. Drivers and board profiles

Every driver instance carries its own context and a typed operations table. Board code
owns bus arbitration, interrupts, DMA and peripheral setup. The core consumes calibrated
samples and produces setpoints. A driver failure propagates a fault and a timestamp.

| Interface | Minimum operations and semantics |
| --- | --- |
| Clock | Monotonic time and tick scheduling. Tests advance time explicitly. |
| IMU | Initialize, identify, fetch timestamped gyro and acceleration with validity, report health and temperature if available. |
| Joint feedback | Timestamped joint angle, speed, validity and calibration revision. Declare continuous or limited travel. |
| Actuator | Describe supported demand type and limits, inhibit, explicitly enable, apply bounded demand and report faults. |
| Transport | Nonblocking bounded receive and transmit queues, overflow counters and connection status. |
| Storage | Read, stage, verify, commit and restore a versioned record. A read-only implementation must reject writes explicitly. |

Declare axis presence, actuator kind, units, travel, sensor dependencies, orientation,
timing and output bounds per profile. Reject contradictory descriptors at startup.
Board pin assignments and torque scaling remain unknown until independently verified.

| Proposed profile | Purpose | Allowed output |
| --- | --- | --- |
| `sim_a8` | Three axes, A8 transforms, synthetic inertias | Torque into simulation only |
| `sim_two_axis` | Pitch and yaw with position servos, no roll | Simulated position only |

A torque actuator can use the existing axis PID. A velocity actuator needs a bounded
rate demand. A position servo receives a bounded position target. Never reinterpret
torque as position or close a second inner loop over a servo without a validated model.
Current control, commutation and PWM remain drive-specific. Autotune must refuse
unsupported drive types.

### Resource budgets and algorithm selection

Keep three decisions separate. A board describes the processor and available memory.
A mechanism describes joints, sensors and drives. A build selects algorithms that
meet both sets of constraints. The same algorithm can serve several MCU families.
Two boards with the same MCU can have completely different mechanisms.

| Proposed build | Selected control path | Excluded work |
| --- | --- | --- |
| `servo_min` | Limited trajectory and position output for `sim_two_axis` | Torque PID, estimator requiring an IMU, tuner, long trace buffer |
| `pid_min` | Calibrated angle and rate input, bounded torque PID for `sim_a8` | Optional filters, on-device optimization, long trace buffer |
| `pid_filtered` | Same torque path with a specified rate filter and bounded diagnostic ring | Offline search remains on the host |

Use compile-time source selection with a small, typed controller interface.
Keep only the selected state in each axis instance. Avoid a union sized for the
largest algorithm or a global table that forces every implementation to link.
For each implementation declare its ID, version, drive type, input requirements,
numeric format, valid sample periods, state bytes, scratch bytes and gain schema.
Changing algorithm or numeric format invalidates incompatible stored gains.
Start with the existing floating-point PID. Add fixed-point only if measured cost
justifies it, with explicit scaling, overflow tests and float reference vectors.

The board declares executable flash after reserved regions, usable RAM per bank,
stack allowances, clock rate, FPU/ABI, control period and time reserved for
interrupts and other tasks. Specify limits in bytes and microseconds. A host
simulation may use synthetic limits. Missing physical limits mean **unverified**.
No processor name alone establishes timing or memory capacity.

1. Reject unsupported sensor, drive, precision, timing and feature combinations
   during configuration. Publish selected features and rejection reasons in JSON.
   Never silently change gains, algorithms or control frequency.
2. Check the linked ELF and map per memory region. Count code, constants, vectors
   and initialization images in flash. Count live data, BSS, DMA, queues, scratch,
   worst nested stacks and reserved headroom in RAM without double counting.
   An object file alone cannot establish fit.
3. Measure the longest observed tick under sensor, interrupt and link load.
   Check it against the control deadline after subtracting reserved time.
   Report measured maxima and overruns. Host time does not qualify
   physical deadlines. Require target timing and stack evidence before release.
4. Run identical command and fault traces across compatible variants. Require
   equal state transitions, inhibits and limit handling. Compare dynamics against
   per-profile bounds. Check maps for excluded symbols and fail a test fixture
   over budget by one byte or one microsecond. Also test equality at the limit.

Every build keeps command expiry, validity checks, fault handling, explicit inhibit
and output limits. A smaller device may drop diagnostics or optional algorithms.
If mandatory behavior cannot fit, reject that build.

## 4. Operating states

| State | Entry and exit | Drive policy |
| --- | --- | --- |
| BOOT | Reset clears queued commands and controller memory. Enter CHECKS. | Inhibited |
| CHECKS | Validate profile, calibration, timing and samples. Enter READY or FAULT. Wait here while a joint is uncalibrated. | Inhibited |
| READY | Accept diagnostics and explicit arm with fresh inputs. Latch the current pose before enabling control. | Inhibited |
| ACTIVE | Hold, angle, rate or recenter. On disarm clear all setpoints and integrators, and publish one inhibited tick before the next arm. | Only validated axes |
| FAULT | Record cause and inhibit. Require an explicit clear, repeat CHECKS, then require a new arm. | Inhibited |
| UPDATE_PENDING | Enter only after disarm, discard motion requests and preserve diagnostics if update entry fails. Record every fault except a late tick, since flash writes pause the loop. | Inhibited |

An expired rate command must stop integrating immediately. On an expired control
lease, inhibit and require rearming. Link recovery must never replay a queued motion
request. A healthy mode change or expiry keeps the present setpoint and obeys the
speed limit, even if the joint lags behind. After a stop, refuse other motion with the
same receipt time. Any drive failure, also of a drive the profile does not use, latches
and inhibits all axes.
Disarm and fault handling outrank every control source. Use a single active source
lease with explicit takeover, source identity and a local expiry. Reject competing
motion requests while the lease is active. An owner whose target is refused for its frame,
missing attitude or missing heading keeps its lease, so the joints stay held. Such a message never starts
or extends motion. The vehicle takes control with any request, so a refused target from it also ends the
motion of the source it displaces. A refused takeover by anyone else changes nothing. Keep camera operations independent.

## 5. Linux and ArduPilot compatibility

Run the established regression suites after installing
their dependencies. They use existing simulators. Record which controller is
actually selected in every new test.

```sh
make -C camera_app mcu-uart-test
make sitl-test CAMERA=a8
make -f tools/dev.mk ardupilot-mavlink-test
```

### Camera-side references

Use the SIYI MT11 work as camera-side compatibility references for A8.
Keep MT11-specific behavior capability-gated. The references below do not
supply a verified motor controller for the A8.

| Reference | Reuse or test |
| --- | --- |
| [Tridge’s pr-gimbal-mount](https://github.com/tridge/AP_CameraGimbal/blob/cc743af99e30ffe43b0ca381a6b4857ff7d6f185/camera_app/src/backends/mt11/control.cpp#L413-L438) and [stop behavior](https://github.com/tridge/AP_CameraGimbal/blob/cc743af99e30ffe43b0ca381a6b4857ff7d6f185/camera_app/README.md#L355-L371) | Native rate commands and release on loss of control |
| [pr-gimbal-encoders](https://github.com/tridge/AP_CameraGimbal/blob/1f2311ad7b0f99409943603c33aa70ef3b7371af/camera_app/README.md) | Raw joint samples, subscription ownership and GENC logging |
| [pr-gimbal-vehicle-state](https://github.com/tridge/AP_CameraGimbal/blob/3b3cfc0bf4d710203f6f386775e25cf5d17066d0/camera_app/README.md#L282-L302) | Vehicle state forwarding, age limits and direct-link selection |
| [Upstream snapshot](https://github.com/ArduPilot/AP_CameraGimbal/blob/76069f92609cf415f3aca6bf805ab5ba61f4ac32/camera_app/README.md) | Already documents GENC and MAV_GMB_STATE. Check the chosen base before adding code. |

Keep fork-specific behavior in compatibility fixtures until verified on the chosen
base. Preserve the source revision with each fixture. No branch merge is implied.

### Private link and camera routing

Use the [Linux backends](../camera_app/src/backends) and [current simulator](../sitl/gimbal_sim.py)
as compatibility references. Keep the protocol version independent of the control
profile. The following are settings for fixtures, never instructions to open ports.

| Property | [A8](../include/apcam/target_a8.h) | [MT11](../include/apcam/target_mt11.h) |
| --- | --- | --- |
| Private UART, 230400 8N1 | `/dev/ttyS1`, v2 | `/dev/ttyAMA3`, v3 |
| Linux → MCU IDs | `2C → 2E` | `34 → 2E` |
| Native rate command, hex | `6B/06` | `11/9A` in mount branch |
| Joint limits, degrees | Pitch −90…25, yaw −135…135 | Pitch −90…30, continuous yaw |

1. Replay A8 startup `6B/14`, `15`, `17`, telemetry request `6B/0D`,
   attitude `6B/50`, preset `6B/07` and SIYI tunnel `6B/16`.
   Exercise SDK `07` rate, `08` center, `0D` pose and `0E` absolute yaw then pitch
   in tenths of degrees. Validate both orientations against independent wire examples
   using the [shared transform definitions](../include/apcam/gimbal_transform.h).
2. Preserve the [serial routing contract](../camera_app/README.md). The MCU owns the
   external 115200 port. Deliver camera MAVLink bytes to Linux via `6B/3F` and
   return replies via `6B/35` with `0A` acknowledgement. Bound reassembly, pace
   fragments and prevent telemetry interleaving within one fragmented packet.
   Test duplicate delivery, truncated frames, wrong destination, bad checksum,
   full queues and recovery with a valid packet. Execute delegated camera requests once.
3. Replay the mount branch's two native zero-rate sends at startup and on release,
   including a failed send and retry. Test ROI expiry at 150 ms, operator takeover,
   disconnect and one second of UniGCS inactivity. A public stop alone may leave a
   private command active. Drop both native stops and verify local lease expiry.
4. For the MT11 encoder capability, request `25 03 06` at 50 Hz and decode the first
   three signed little-endian 16-bit values of `26` as yaw, pitch and roll in tenths
   of degrees. Log joint angles in degrees as `GENC` separately from stabilized pose.
   While streaming, poll `0D` for pose. Test subscriber refresh every second,
   expiry after three seconds and no unsolicited raw delivery. Keep this capability
   off on A8 until demonstrated.
5. Select exactly one aircraft-state source. Disable Linux `MAV_GMB_STATE` when
   the MCU receives direct flight-controller state. For the Linux path test a
   20 Hz ceiling, `AUTOPILOT_STATE_FOR_GIMBAL_DEVICE` preference, `ATTITUDE` fallback
   after 250 ms, and `22` with body rates younger than 300 ms. Send `3E` position
   and NED velocity only for `GLOBAL_POSITION_INT` younger than 1.5 s. Test each
   boundary before, at and after expiry. Never extrapolate stale aircraft state.

### ArduPilot SITL acceptance

Use [MAVLink Gimbal Protocol v2](https://mavlink.io/en/services/gimbal_v2.html)
and its [device message definitions](https://mavlink.io/en/messages/common.html#GIMBAL_DEVICE_SET_ATTITUDE).
Start the test vehicle with MAVLink 2, `MNT1_TYPE=6` and `CAM1_TYPE=6`.
Assert a single gimbal device heartbeat at 1 Hz, discovery via
`GIMBAL_DEVICE_INFORMATION`, correct capability flags and independent camera
discovery. Verify reconnect after Linux restart without stale motion.

Exercise `GIMBAL_DEVICE_SET_ATTITUDE` with a unit quaternion and ignored rates,
then an ignored quaternion and finite angular rates. Handle retract before examining
ignored fields. Decode protocol NaN sentinels at the adapter boundary. Reject
unsupported combinations explicitly. Check actual `GIMBAL_DEVICE_ATTITUDE_STATUS`
against measured motion, yaw frame flags and injected faults. Rotate the simulated
vehicle under a fixed earth-frame request to distinguish lock from follow.
Require a separate test for unavailable earth-frame estimation. Run a camera
operation during motion and verify one response with no controller stall.

## 6. Mechanical simulation and offline PID tuning

Keep [MechanicalA8](../gimbal_mcu/simulation.py) as a protocol and plant adapter.
Move trajectory and control into the portable C++ tick so host and MCU execute one
controller. The plant advances from actual output. Disabled torque produces free
decay. Model servo response separately. Keep ground truth inaccessible to the
controller except through simulated sensors. Use a virtual clock for all timeouts.

The current model integrates independent joints every millisecond with inertia,
viscous damping and a disturbance. First add sensor bias, quantization, transport
delay, jitter, dropouts and hard stops. Then add coupled axes, gravity imbalance,
base motion, friction and actuator lag. Compare free decay and constant-torque
cases against analytical solutions before using the plant for gain selection.
Check convergence with half the integration step at the same control frequency.

**Offline acceptance for the synthetic torque profiles**

- Keep the current 18 candidates per axis, one-second +10° trial and 0.003 N·m
  disturbance over [500, 540) ms. Minimize integrated absolute error in rad·s.
  Reject non-finite results, overshoot above 15% or final error above 0.5°.
- Require improvement over baseline on the nominal case and a −8° step at
  125% inertia. Reserve +6° at 90% inertia for an independent regression test.
  Freeze holdout scenarios before searching. Report all failures, including an
  invalid baseline. Never accept a candidate solely because a baseline failed.
- Add saturation duration, peak rate, settling time and control effort to reports.
  Set per-profile thresholds before enabling new plant effects. Repeat with
  independent deterministic seeds. Reject unstable, limit-violating or regressing
  candidates. Preserve previous gains when no valid improvement exists.
- Save proposed gains with algorithm and plant versions, units, sample period,
  profile hash and scores. No automatic parameter write or physical excitation.
  Real hardware tuning requires a separate procedure and measured limits.

## 7. Installation

**One card cannot install both processors on a stock A8.** The card installs the
camera application. The gimbal MCU needs one USB step.

### Why the card cannot reach the gimbal MCU

The original loader 0.2.1 and stock application 0.4.9 were run in an emulator. The camera link is UART5 at 230400 8N1.

| Question | Result |
| --- | --- |
| Loader serial ports | With update requests waiting in all seven USART receive registers, it read none. It never accessed a USART or DMA register, left the UART5 clock and its pin clocks off, and enabled only interrupt 19, which is USB. |
| Same request over USB | Accepted at once. |
| Stock application, request on UART5 | Ignored for all 256 source addresses. An ordinary camera command on the same path reached its handler. |
| Stock application, request over USB | Cleared the ready word and reset into the loader. |

**The replacement application must refuse an update request from UART5.** The
loader cannot be served from the camera, so the request would leave the gimbal
in the loader until someone connects USB. Accept it over USB only, with motors
disarmed.

The boot guard has the same limit. After repeated failed starts it returns to
the loader, and recovery from there needs USB. The camera cannot do it.

An updater inside the replacement application could take later images over
UART5 after the first USB install. It is not designed, built or tested.

### Install order

1. **Check the package on the computer.** Verify both images against the
   SHA-256 values in the manifest. Check the board identity, both current
   versions and the whole MCU image before changing either processor.
2. **Camera from microSD.** Copy `SIYI_4K_MINI_UpgradeSD.bin` to the card and
   restart, as in `packaging/a8/README.md`. The camera application already
   supports stock gimbal firmware 0.4.9, so this state is usable.
3. **Gimbal MCU over USB.** Disarm, connect USB with external power on, send the
   image, restart and read back the running version.

To restore the vendor pair, reverse the order: the gimbal MCU first, then the
camera. Keep the vendor MCU image with the package. The factory loader has no
command to read flash, so the installer cannot copy the old image off a stock unit.

| Interrupted at | State left | Recovery |
| --- | --- | --- |
| Before the camera write | Both processors unchanged | Restart the install |
| During the camera write | No camera application. Gimbal MCU unchanged | Repeat the microSD install |
| After the camera, before USB | New camera with stock gimbal firmware | Usable. Continue with USB |
| During the MCU transfer | Gimbal MCU stays in the loader and does not stabilize | Repeat the USB step |
| During the MCU commit | Loader, or the complete new image | Repeat the USB step if it is in the loader |
| New MCU image fails to start | Loader, if the boot guard runs | USB. If the guard never runs, SWD |

### Rules for the USB updater

* **Stack pointer** — The loader reads 16 bytes above the image's initial stack
  pointer. If that is outside RAM, every boot faults and only SWD recovers the
  unit. Reject values above 0x200107F0, the highest a vendor image uses.
* **Length** — The loader does not limit the number of blocks. An overlong
  transfer erased settings at 0x0807D800. The updater must bound the block count,
  block length and destination itself.
* **Saved pages** — 0x0807D800 to 0x0807F7FF must not change.
* **Ready page** — Other words in the page at 0x0807F800 survive a normal update.
  The boot guard must not count an older image's marks against a new one. A power
  cut during the commit can erase them.
* **Attempts** — Stop after three unanswered tries. Never repeat a rejected image.

* **Finished images** — The loader does not clear its ready word when a new transfer
  starts. Overwriting a finished image before the unit restarts can leave a broken
  image marked ready, and then only SWD recovers it. The updater must prove that the
  loader has just started before it sends the first block. The loader never reports
  its ready word. It answers an empty finish request (length 0, sum 0) only if a
  transfer was begun since it started, but a refused begin hides a finished one.
  So `a8_update.py` also demands that the same run saw the loader start.
* **Receive buffer** — 160 bytes without a start byte or a framing error block the
  loader's receiver until its power is cycled.
* **Identity** — The loader and stock firmware answer command 0x0A with the
  application version, loader version and a unit number. The loader reports version 0
  and the same unit number on every unit, so it cannot show which unit it is.

`gimbal_mcu/tools/a8_update.py` is the updater. It has installed our firmware and gone back to
stock on one real gimbal, also from the loader after crashes.
`make -f tools/dev.mk gimbal-mcu-bench-package` builds a first package with locked motors, and
[first-bench-test.md](../gimbal_mcu/docs/first-bench-test.md) says how to use it.
Owner steps are in [install.md](../gimbal_mcu/docs/install.md). To test it, run:

```sh
A8_MCU_IMAGE=/path/to/full-512KiB.bin A8_MCU_IMAGE_0412=/path/to/gimbal-v0.4.12.bin \
  make -f tools/dev.mk gimbal-mcu-updater-test
```

### Still to confirm on hardware

* Whether the camera keeps power, and what its link does, while the MCU is in the
  loader. In simulation the loader leaves the UART5 pins unconfigured.
* Flash behavior on real power loss, and the physical RAM size.
* Closed loop motor control and stabilizing.
