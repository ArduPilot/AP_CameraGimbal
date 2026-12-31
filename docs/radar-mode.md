# Radar survey pattern

The **radar** survey pattern sweeps the camera in yaw from one limit of its travel to the other and
back, continuously, at a fixed pitch (level with the horizon unless you choose another), which the pilot can move. It is available
on every camera with a Mode menu: MT11, A8, ZR10, C11, C13, the RPi/CADDX camera and the native ZT30.
The Z1 Mini has no Mode menu, and the ZT30 RAM build cannot command gimbal rates. Radar is a value
of the `SURV_PATTERN` setting, so it is started like [Survey mode](survey-mode.md) and shares its
gimbal ownership handling, but it needs none of survey's position, terrain or thermal camera
(the C13 has no ground survey: only the radar pattern works there; other patterns are refused). It has been flown on the C13 and run on the MT11 simulator; the other targets are only built.

## Starting and stopping

Set the survey pattern to **radar** (web *Survey* tab, `SURV_PATTERN` 8 or `[survey] pattern = radar`),
save, then press **Start / resume survey** or select **Survey** in the camera Mode menu
(`CAM_MODE` 2; MAVLink `MAV_CMD_SET_CAMERA_MODE` with `param2=2`). Radar uses the same gimbal manager ownership as Survey: the camera
claims primary control of the gimbal through the flight controller and waits, with
the status *waiting for gimbal ownership*, until it is granted. The sweep starts to
the left (towards the yaw minimum), then alternates right, left, right.

On the MT11 and A8 the claim is not sent over the stock gimbal controller UART. If that is the only link to the
flight controller, radar keeps waiting; connect the flight controller to the camera over Ethernet as well.

## Starting on arming

`SURV_AUTOSTART` (`[survey] autostart = true`, *Start survey when armed* on the Survey tab) starts
Survey as soon as the flight controller arms, and stops it again on disarm. It works with every pattern,
so with the radar pattern the gimbal begins sweeping on arming. Only the arming edge acts: pressing
*Stop survey* while armed is not undone, and a survey you started yourself is not stopped by disarming.
It still needs the gimbal handover from the flight controller (and, for ground patterns, position targeting
and terrain). Recording is separate: set `REC_AUTOSTART` to `while_armed` to record while armed.

Radar stops, and the gimbal stops moving, when:

- Photo or Video is selected, or *Stop survey* is pressed,
- another controller takes the gimbal (*survey paused: gimbal takeover*),
- manual control (web, SIYI or UniGCS) or an ROI command is used while radar still waits for the gimbal. Once
  radar has the gimbal these are ignored, as is image tracking: stop the survey first,
- the ownership grant times out, or `[survey]` settings other than the radar pitch are saved (including changing the pattern),
- the camera app closes.

It does not need position targeting, terrain or position and attitude telemetry, but it does need the flight
controller's `GIMBAL_MANAGER_STATUS`, and pauses after 3 s without it (*survey paused: ownership timeout*). It
takes no survey images; it only moves the gimbal. An `IMAGE_START_CAPTURE` from the autopilot is an ordinary single capture, so camera triggers still work. The gimbal stops while a photo is taken, then the sweep resumes.
It also stops while a recording is closed or a changed setting is saved.

## Rate and limits

| Parameter | INI key | Default | Meaning |
| --- | --- | --- | --- |
| RADAR_RATE | `[survey] radar_rate` | 0 | Yaw rate in deg/s. 0 uses the gimbal maximum (`APCAM_GIMBAL_RATE_MAX`); larger values are limited to it |
| RADAR_PITCH | `[survey] radar_pitch` | 0 | Pitch in degrees from the horizon, negative down. Values outside the gimbal's pitch limits are refused |
| RADAR_PITCH_SRC | `[survey] radar_pitch_source` | 0 (`set`) | Pitch at the start of a sweep: 0 `RADAR_PITCH`, 1 (`current`) the pitch the gimbal already has |
| RADAR_PITCH_CH | `[survey] radar_pitch_ch` | 0 | RC channel (1–18) of a stick that moves the pitch during the sweep. 0 for none |
| RADAR_PITCH_RT | `[survey] radar_pitch_rate` | 20 | Pitch rate in deg/s at full stick, limited to the gimbal maximum |

The sweep also reverses if the yaw stops advancing for 1.5 s, because a real stop can sit short of the
nominal limit (the C13's right side halts at about 86° of the nominal 90°). The sweep reverses before each yaw limit, by 3° or the distance travelled in 0.3 s if that is more (`APCAM_GIMBAL_YAW_MIN` / `APCAM_GIMBAL_YAW_MAX`
of the target), so the camera never drives into a stop. Backends that slow the gimbal
near the end of travel, such as the C13, slow the sweep over the last few degrees.
Gimbals with continuous yaw (MT11, ZT30) sweep through the front and turn back before the rear seam.
The commanded rate is never below 6°/s (or the gimbal maximum if lower), because gimbals ignore rates inside their dead zone.

Pitch is held relative to the horizon, because the gimbal's pitch feedback is already stabilized: the sweep
does not tilt when the aircraft pitches.

## Choosing the pitch

- **A fixed pitch:** set `RADAR_PITCH`. It can be changed during a sweep without pausing it.
- **The current pitch:** set `RADAR_PITCH_SRC` to 1, point the camera, then start the sweep. It is read when the camera
  takes control of the gimbal, so with `SURV_AUTOSTART` it is the pitch at that moment, shortly after arming.
- **The pilot's stick, during the sweep:** set `RADAR_PITCH_CH` to the RC channel of a self-centring stick. The pitch moves
  while the stick is held and stays where it is when released. Yaw keeps sweeping. This works with either start pitch.

The camera reads the stick from the `RC_CHANNELS` message, which it asks the flight controller for with `SYS_STATUS`. Above 1500 µs always
tilts up; reverse the channel in the transmitter if needed, as `RCx_REVERSED` does not change this message. If the
messages stop, the channel has no signal, or `SYS_STATUS` reports the RC receiver as unhealthy (ArduPilot's RC failsafe),
the pitch is held.

The channel can be the one assigned to the mount pitch in ArduPilot (`RCx_OPTION` 213), as long as the flight
controller leaves the camera in control when that stick moves, as ArduPilot master does. Builds of the
`pr-mavlink-camera2` branch take the gimbal back instead, which pauses the sweep; with those, use a channel that
has no mount option.

The status file used by Survey reports `"mode":2` with `"pattern":8` and a `state` of *radar sweeping left* or
*radar sweeping right*. `sitl/test_radar.py` exercises the pattern against the MT11 simulator.
