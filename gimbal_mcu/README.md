# Gimbal MCU firmware

Replacement firmware for the motor controller of a camera gimbal. It stabilises the camera, drives the three motors
and talks to the camera and the autopilot. The first target is the SIYI A8 mini (Nations N32G4FR, Cortex-M4F,
144 MHz). The camera's own computer runs separate software in [`camera_app/`](../camera_app).

**It has run on one real A8 mini, and a test image has turned all three motors there. It has not stabilised a real camera
yet.** The rest was tested in
simulation and by running the built image in an emulator. The default A8 image cannot drive the motors.

Seen on that gimbal on 2 January 2027:

* Installing over USB, going back to stock 0.4.12 over USB, also from the loader after crashes, and installing again.
* The motion sensor, all three encoders, supply and current inputs give plausible readings. Each encoder moves with its joint
  and counts the same way as the gyro. The camera's messages arrive.
* The first image crashed about 18 times within some minutes, and its boot guard handed over to the loader as intended. One
  crash record shows an interrupt that jumped to the code behind a sleep instruction. Without that instruction the next
  image ran for more than 8 minutes until it was replaced.
* With the motor test image, yaw, roll and pitch turn from a web page, open loop like a stepper motor, see
  [first motor test](docs/first-motor-test.md). In a 2 V test yaw followed an 11 degree swing by about 9 degrees, and a
  rising field raises its encoder count. Single current readings jump by up to some 180 codes while the timers run.

## Layout

| Folder | Contents |
| --- | --- |
| [core/](core) | Portable C++17: attitude estimate, stabilising, pointing, limits and protections. No hardware access |
| [protocols/](protocols) | MAVLink gimbal device, SIYI SDK and the private camera link |
| [boards/siyi_a8/](boards/siyi_a8/README.md) | The A8 port: drivers, motor output, boot guard, USB, settings. Start with its README |
| [boards/](boards) | Also synthetic boards for simulation |
| [tools/](tools) | Installer, status reader and package builder for the A8 |
| [sim/](sim) | Mechanical models, and [Renode](sim/renode/README.md) |
| [tests/](tests), [review/](review) | Host tests. Tests that need the A8 image are in `boards/siyi_a8/tests` |
| [docs/](docs) | [Sensor test from RAM](docs/ram-probe.md), which comes first, [writing flash by ST-Link and restoring SIYI's firmware](docs/swd-restore.md), simulation only, [installing](docs/install.md), [first bench test](docs/first-bench-test.md) |

The design is in the [specification](../docs/gimbal-mcu.md). Motor settings and limits come from the stock
firmware. The [board README](boards/siyi_a8/README.md#where-the-limits-and-gains-come-from) says which do not.

## Build and test

Run from the repository root, with `make -f tools/dev.mk TARGET`. Tests and images need Arm GCC 10: set
`GIMBAL_ARM_PREFIX` if it is not in `/opt/gcc-arm-none-eabi-10-2020-q4-major/bin/arm-none-eabi-`.

| Target | Checks | Also needs |
| --- | --- | --- |
| `gimbal-mcu-core-test` | Controller rules, and that broken versions fail | |
| `gimbal-mcu-profiles-test` | Board profiles, memory and resource limits | |
| `gimbal-mcu-closed-loop-test` | Controller with simulated mechanics | |
| `gimbal-mcu-plant-test` | The simulated gimbal against formulas, energy and momentum | MuJoCo |
| `gimbal-mcu-stabiliser-test` | Estimator and stabiliser on simulated gimbals with sensor and motor faults | MuJoCo |
| `gimbal-mcu-protocol-test` | Links against reference encoders, and fuzzing | |
| `gimbal-mcu-review-test`, `gimbal-mcu-links-review-test` | Defects that reviews found | |
| `gimbal-mcu-port` | Builds the A8 image, motors locked | |
| `gimbal-mcu-ram-probe`, `-ram-probe-test`, `-ram-probe-tool-test` | The sensor test that runs from RAM, and its PC tool | Unicorn for the first test |
| `gimbal-mcu-flash-writer`, `-flash-writer-test`, `-swd-flash-test` | The program in RAM that writes flash pages, and its PC tool | Unicorn. The tool's test needs the stock image |
| `gimbal-mcu-port-test` | The A8 image in an emulator, its motor output against stock, and broken versions | Unicorn, stock image, MuJoCo |
| `gimbal-mcu-usbdev-test` | USB and the boot guard with the original loader | Unicorn, stock image |
| `gimbal-mcu-ui-test` | The USB control page, its server and who is refused | Unicorn, stock image, MuJoCo, Playwright |
| `gimbal-mcu-renode-test` | The controller and its interrupts on an emulated Cortex-M4, run by hand | Renode |
| `gimbal-mcu-updater-test`, `gimbal-mcu-install-test` | The installer, with cable pulls and power cuts | Unicorn, stock image |

`gimbal_mcu/tests/run_all.py` runs all of these, in parallel or as independent shards:

```sh
python3 gimbal_mcu/tests/run_all.py --list
python3 gimbal_mcu/tests/run_all.py --shard 1/8 --jobs 4 --results shard1.json
python3 gimbal_mcu/tests/run_all.py --merge shard*.json
```

`--ci` is the short set that GitHub runs for each change, in some ten minutes: each rule once, without SIYI's image. Everything
takes a day of processor time, mostly broken versions that a test must notice and trials of every moment of a fault. Start
it by hand (`everything` in the workflow) after a change to the tests or the protections.
A long case has parts, such as `port/off-wins@2of8`. `--merge` fails unless the parts made every trial once.
A case that this machine cannot run is reported as skipped, with the reason. After adding a case, run it with
`--update-cases`.

* MuJoCo 4.2.0, in the git-ignored `build/`: `python3 -m venv build/mujoco && build/mujoco/bin/pip install -r gimbal_mcu/sim/requirements.txt`.
  Set `GIMBAL_MUJOCO` if it is elsewhere. Without it, what needs it is reported as `skipped` with exit status 2. That is not a pass.
* Unicorn: `pip install unicorn==2.1.4`, and set `GIMBAL_MCU_PYTHON` to that Python.
* Stock image: SIYI's firmware is copyrighted and not in this repository. Set `A8_MCU_IMAGE` to the 512 KiB flash content
  that you read from your own gimbal by ST-Link, and `A8_VENDOR_0412` to the gimbal image of SIYI's update 0.4.12. Without
  them the tests that need them are skipped.
* `A8_JOBS` sets the number of parallel cases. The A8 suites take more than 20 minutes. Single cases run by name:
  `$GIMBAL_MCU_PYTHON -B gimbal_mcu/boards/siyi_a8/tests/suite.py off-wins`.
* `python3 -B -m gimbal_mcu.tests.mutate [FILE ...] --per-file 50 --shard 1/20 --json OUT` breaks the C++ source in one
  place at a time and lists the changes that no host test notices. The same `--seed` gives the same changes.
  `--list` shows them, and `--only IDS.json` repeats some.
* Exit status 2 with `BLOCKED` means that a part can only be tested on hardware. It is not a pass.

## Control page over USB

**Never run on hardware.** `gimbal_mcu/tools/a8_ui.py` shows what our firmware does, in the browser. It needs only
Python. It serves one page on this computer, which needs no network.

```sh
python3 gimbal_mcu/tools/a8_ui.py --simulate     # a simulated gimbal. No hardware is touched
python3 gimbal_mcu/tools/a8_ui.py                # the gimbal on USB. --port PATH if there are several
python3 gimbal_mcu/tools/a8_ui.py status         # also watch and record: the same as JSON
```

- It first asks what runs. SIYI's firmware gets only the version question, then the page refuses to go on. The
  same holds for anything that does not say that it is ours.
- So far it only reads. Control over USB, and the angles of the camera, need requests that the firmware does not have yet.
- Missing or old readings are shown as such, never as a number.
- Recordings go to `~/a8-recordings`, one JSON object per line. They hold data of one unit: keep them private.
- `--simulate` runs the built image in the emulator, so it needs what `gimbal-mcu-port-test` needs. It runs at about
  1/20 of real time, and the page says how fast. `--simulate motors` runs the image that may drive its motors.
- One program at a time can use the port. Close the page's program before you use the commands.

## Processor load

Counted in an emulator while stabilising with the motors on. The lower number has no flash waits, the higher one has
all of them and no cache.

| | Average | Slowest 250 us tick |
| --- | --- | --- |
| This firmware, all interrupts | 27 to 33 % | 34 to 43 % |
| Stock 0.4.9, control task, system tick and waiting for the sensor bus | 47 to 65 % | over 100 %, every 20 ms |

Serial, USB and other background work is in neither. None of this has been measured on the board.

## Known problems

* The motor test image has no software limit on current, supply or travel. It is for a bench supply that limits the current.
* One start froze in the sensor set-up, with the image that crashed. The cause is not known, and it has not been seen since.
* The sensor test that runs from RAM gets no answer from any sensor on the real board, though the installed image does.
* If the motion sensor resets in flight, the motors go off.
* Mounted upside down and controlled over SIYI's protocol, ArduPilot publishes a wrong camera direction. Use MAVLink there.
* All parameters of the simulated gimbal are invented.
* The encoder-aided attitude estimator, an algorithm by Pieter van Goor, is included but not connected to the motor control.
* The last full test run was on an earlier state, `447dd39`: 844 of 860 cases passed. The faults it found are fixed, and the
  cases near later changes were run again, but not the whole set.
* Mutation testing of the core and links: 1,031 of 1,334 broken versions were noticed at first. Tests were added for 28
  of the others, and the rest are not sorted yet. The board code has not had this.

## Not known without hardware

* Motor direction, strength, resistance and safe current
* The motor driver's type and dead time. The MCU adds none, and neither does stock
* Real timing of flash, interrupts and USB

## Controller

[core/controller.h](core/controller.h) is the public interface. The caller owns each
`Gimbal::Controller`, calls `init`, steps it until READY, calls `arm`, then supplies one
sample and at most one command per tick. Rules worth knowing before changing it

- Any failed check on a present axis inhibits all axes in that tick and latches.
  `clear_fault` returns to the checks. Arming is a separate request.
- A command describes the whole motion. Axes it does not select hold.
- Motion stops at the command's own expiry. The lease lasts longer, and its expiry
  inhibits. `KEEP_ALIVE` extends the lease but never the motion.
- A command received before the arm, or older than the last accepted one, is refused.

One algorithm is compiled in: `pid_min` for torque, `pid_voltage` for a signed motor
voltage or `servo_min` for position servos. Both PIDs call [core/axis_pid.h](core/axis_pid.h),
which stays the numerical reference, but each refuses the other's gains. Board profiles
under `boards/` hold every hardware number. All except `siyi_a8` are synthetic.

## Runaway and stall protection

[core/monitor.h](core/monitor.h) compares each joint with the demand it was given. Torque
and voltage profiles without these thresholds are rejected. Each fault inhibits all axes.

| Fault | Meaning |
| --- | --- |
| `OPPOSED` | Our own demand drives the joint the wrong way, e.g. a reversed motor |
| `SENSOR_MISMATCH` | Measured speed contradicts the change in measured angle |
| `OVERSPEED` | Measured speed is beyond the profile's limit |
| `STALLED`, `TRACKING` | Something held the joint away from its target for a minute at reduced demand |
| `OVERLOAD` | High demand for about three minutes, to protect the motor from heat |

A joint that moves against its demand may also be pushed by wind or a hand. To tell the
two apart, the monitor turns the demand around for a few milliseconds. A wrongly driven
joint brakes and comes back, and the fault latches. A pushed joint speeds up, and normal
control returns.

While drives are enabled, no demand moves faster than the profile's speed limit. A mode
change or an expired command therefore continues from the present setpoint, even if the
joint lags behind it.

Arming needs `Sample::calibrated_axes` for every fitted joint. Without it the controller
waits in CHECKS and names the joints in `Output::uncalibrated_axes`.

`Pointing` also refuses to arm, and names the joint in `Pointing_Status::implausible_axes`, when

* an encoder has read only 0 or only 4095 since power-up. A camera that really rests there arms after a small push by hand;
* a joint lies more than 10 degrees beyond the stop that stock assumes (roll 25, pitch -131 and 44, yaw 166 degrees).
  A limp camera on its stops is inside that, so it starts, and comes in slowly.

The profile's `rate_max_rads` and `accel_max_radss` bound every commanded move of a target: angles, speeds
and the neutral pose. A stop acts at once. Following the vehicle and levelling are not commands.

A joint that is held or kept far from its target is degraded, not faulted. It keeps trying
at reduced demand, with its setpoint close to the joint, and goes back at normal speed once
it is free. No new arm is needed. `Output::degraded_axes` and `degraded_reason` report it.
Full demand remains available to brake a joint that moves faster than the speed limit.

An optional start-up check limits demand after each arm until the joint follows a demand
or holds its pose. Holding still is weak evidence, so the other checks stay on afterwards.

What the stabiliser promises without the vehicle's attitude, and what it cannot do (simulated;
"stock" is stock's law in the same run):

| Run | Camera here | Stock |
| --- | --- | --- |
| 120 s turn at 17 degrees of bank | 0.2 degrees off, degraded after 2 s | 19 degrees off, reported good |
| 90 s turn at 45 degrees of bank, 0.3 deg/s gyro bias | 27 degrees off, degraded, right 3 s later | 27 degrees off, 3.6 degrees 3 s later |
| 10 s at 0.3 g along a line | 0.16 degrees off, 0.02 with the vehicle's attitude | 9.5 degrees off |
| Power-up during 0.3 g | 17 degrees off, degraded until the force is 1 g | 17 degrees off, reported good |

The second and fourth are physical limits. A bias that appears in the turn cannot be seen, and an
accelerometer alone cannot tell acceleration from tilt. Send the vehicle's attitude to avoid both.
A degraded horizon sets health `DEGRADED` in `6B/60` and `MAV_STATE_CRITICAL` in the heartbeat.

`Profile::timing` decides what a late tick means, and a board's watchdogs should follow it.
`BENCH`, the default, makes each one a fault. `FLIGHT` counts up to 5 ms, lowers the drives after
a longer pause until ticks were good for 20 ms, and faults beyond 50 ms or when more than 100 ms were
lost to pauses. Lost time is forgiven at 1 % of real time.

### Protections

Stock's, with its values:

* at most 5 V on a motor while it stabilises, and 2 V while it levels or centres, also for a trial of the motor or to
  brake. `Pointing::ceiling()` is applied last;
* above 4.5 V on one axis, or 10 V in all, for 0.25 s: 2 V;
* 60 s without settling, or 10 s at a joint's stop: neutral pose at 2 V. Not while we wait at a limit for the vehicle to turn back;
* sustained load, by [motor_load.h](core/motor_load.h): neutral pose after 114 s above 1.9 V, motors off after 174 s.
  `BENCH` halves these to 57 s and 87 s, and above 3 V for 10 s it lowers that drive to 2 V until the load is gone.
  The time belongs to the motor: arming, faults and a new init do not clear it, only rest does, as long as the load was.
  `Pointing::motor_load()` and `restore_motor_load()` let a board keep it over a warm reset. After a power-up
  a motor counts as half way to its neutral pose.
  The numbers belong to the board ([motor_load.h](boards/siyi_a8/hardware/motor_load.h)). It is the only such rule.

Ours, for clear faults that stock misses. In `FLIGHT` nothing else switches the motors off:

* a dead or frozen IMU or encoder, an encoder whose count jumps, and a driver fault;
* a joint without calibration;
* a motor that runs the wrong way. Travel and speed limits only count here, until a motor has followed its demand;
* a control loop or a sample that stops for more than 50 ms.

Evidence for a fault has to last, and starts again when it ends or control pauses ([lasting.h](core/lasting.h)).

In `FLIGHT` an uncertain horizon is only reported. `BENCH` also stops for travel, speed, a saturated
or implausible IMU, gravity that disagrees with the vehicle, and any late tick.

A gyro that stays at its highest value: in `FLIGHT` the encoders alone take the camera to neutral, and it is reported
as degraded with `AXIS_INVALID`. A joint that then stays still for 0.5 s under at least 1 V switches the motors off,
since its encoder may be dead. Motors that are off do not start. On the `BENCH` they stop.

A load above about 1.1 V in the first 10 s can look like a motor that runs the wrong way, since the
first drive is limited to 1.5 V. Balance the camera before the first start.

A board must let the voltages fade when the control loop stops. The last voltage otherwise stays on
during a pause, and throws a light joint.

A camera whose attitude was lost stays where it is, and eases back to its target when the attitude returns.

Know the limits. The bounds in [test_protection.py](tests/test_protection.py) hold for the
synthetic loads and gains, and count motion before inhibit only. A free joint coasts on.
A reversed joint resting on its stop within the stall error trips only once it is asked to
move further. A steady force above the degraded limit moves the joint to its stop. A throw
beyond the overspeed limit still latches. A disconnected motor looks like a held joint.

Earth-fixed targets need the stabiliser, which [pointing.h](core/pointing.h) joins to the controller. Without it
they are refused.

## Simulation

[MechanicalA8](simulation.py) reuses the [SITL gimbal](../sitl/gimbal_sim.py)
for A8 private UART framing, SIYI commands and mounting transforms. Targets, limits,
timeouts and torque come from the C++ controller. The host advances independent roll,
pitch and yaw joints in 1 ms steps. The controller sees only simulated sensors, which
can add bias, quantization, delay, jitter and dropouts.

The offline tuner searches a small grid per axis and scores integrated absolute
angle error. It rejects excessive overshoot and final error. It keeps the baseline
unless a candidate improves both the nominal response and a reversed step with
25% more inertia. Tests check a third load independently.

All gains and mechanical parameters of this simulation are synthetic. The model omits axis coupling,
gravity imbalance, base motion, dry friction and motor electronics. The test targets
have no motor output or flashing path. The default SITL simulator and camera release
packages are unchanged.

The stabiliser's tests use another gimbal, [sim/gimbal_plant.h](sim/gimbal_plant.h). MuJoCo solves its coupled bodies, weight,
friction, stops and cable; our layer adds the motor winding, delays, the base's motion and sensor errors.
[sim/MUJOCO.md](sim/MUJOCO.md) says why, with accuracy and speed. Its parameters are named numbers in one file per
board, now [boards/siyi_a8/plant.txt](boards/siyi_a8/plant.txt), all invented until a recording is fitted. Cable, current and
voltage limits, IMU offset, encoder error and noise densities are off at 0.

## Protocol layer

`protocols/link.h` is the whole interface: bytes in, normalised motion requests and
paced bytes out, for the camera link and the external connector. `protocols/adapter.h`
and `protocols/core_settings.h` are the only files that know the controller's records. The layer checks the form of a
request and its address, never arming, ownership or limits.

```sh
make -f tools/dev.mk gimbal-mcu-protocol-test                      # about a minute
FUZZ_ROUNDS=2000 gimbal_mcu/tests/run_protocol_tests.sh            # quick
make -f tools/dev.mk gimbal-mcu-links-review-test                  # cases of the independent review
```

Expected bytes come from `sitl/gimbal_sim.py`, pymavlink, the SIYI manual and one A8
capture. Regenerate them with `tests/make_protocol_vectors.py`.

- A request lives 500 ms for rates and 5 s for angles, then expires. Rates must be repeated.
- Control: any vehicle request, a stop included, takes it at once. The camera link (camera, web,
  tracking) may take it, or start the motors, only 5 s after the vehicle's last request, and never from a
  diagnostic session.
  An autopilot that streams targets, even zero rates, keeps it. Polls and replies only keep the motors
  powered. A camera stop cannot end a vehicle's move, because the camera program sends stops by itself.
  `6B/63` releases the motors whoever is in control: call `take_disarm()` before each controller step.
- SDK `08` uses the native preset numbers. Lock and follow can be selected once stabilised. Joint
  control always answers FPV. Replies state the mode in use.
- Upside down, prefer ArduPilot's MAVLink mount (`MNT1_TYPE 6`) to its SIYI one (`MNT1_TYPE 8`):
  - The SIYI driver publishes a wrong direction. Its `send_target_angles()` turns our `0D` reply over for an
    upside-down gimbal, and its `get_attitude_quaternion()` does not. Stock firmware's `0D` code knows no
    mounting either, so we keep the reply.
  - It does not learn the travel. Set `MNT1_PITCH_MIN -25` and `MNT1_PITCH_MAX 90`, or it stops at 20 degrees up.
- ArduPilot's SIYI driver takes the gimbal for upright until it has the configuration, `0A`. It asks for that only
  once it has a version of the camera, so not while the camera starts. Stock firmware leaves `0A` to the camera
  too. Ours sends it unasked when it hangs upside down: before the first pose, and after 2 s without one. It also
  puts the mounting that it measured into the camera's own answers.
- A fixed heading needs the vehicle's attitude at 16 Hz or more. The camera asks the autopilot for 50 Hz on our
  link, unless at least 40 Hz arrive already. Below 16 Hz the target is refused, and the pilot gets a message.
- Travel is told as the sender sees it: pitch -90 to +25 degrees, or -25 to +90 upside down. A target beyond it
  goes to the end, with a limit flag in `GIMBAL_DEVICE_ATTITUDE_STATUS` and a message to the pilot.
- MAVLink stays silent for 3 s after the first autopilot heartbeat, to hear other vehicles. An autopilot
  that addresses this gimbal wins over one that does not. Only that autopilot (component 1) may steer.
  Where several vehicles are in radio range, configure the system ID.
- SDK `01` gives the camera's own version, or zero until it is known. ArduPilot is not healthy before
  that, nor with a camera build that has no version number.
- Like stock, SDK `41` and `80` and `6B/1F` get no answer. SDK `25` is refused, as nothing is streamed.
  Stock answers `6B/14` with 0. Its meaning is unknown, so it is left unanswered here.
- Roll, pitch or yaw lock makes a request earth-frame, which the controller may refuse.
- No serial request can enter the loader, which listens on USB only.
- The heartbeat's `custom_mode` carries the controller's fault bits.
- `6B/60`, `61` and `62` follow `include/apcam/gimbal_mcu_link.h`. Only the speed and acceleration
  limits can be written, downwards from the profile. Writes are refused while armed, in fault or updating.
- A 16-bit checksum accepts about one damaged frame in 65,536. Nothing above it can tell.
