# Radar survey pattern

The **radar** survey pattern sweeps the camera in yaw from one limit of its travel to the other and
back, continuously, with the pitch held level with the horizon. It is available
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
- the ownership grant times out, or `[survey]` settings are saved (including changing the pattern),
- the camera app closes.

It does not need position targeting, terrain or flight-controller telemetry, and
takes no survey images; it only moves the gimbal. An `IMAGE_START_CAPTURE` from the autopilot is an ordinary single capture, so camera triggers still work. The gimbal stops while a photo is taken, then the sweep resumes.

## Rate and limits

| Parameter | INI key | Default | Meaning |
| --- | --- | --- | --- |
| RADAR_RATE | `[survey] radar_rate` | 0 | Yaw rate in deg/s. 0 uses the gimbal maximum (`APCAM_GIMBAL_RATE_MAX`); larger values are limited to it |

The sweep also reverses if the yaw stops advancing for 1.5 s, because a real stop can sit short of the
nominal limit (the C13's right side halts at about 86° of the nominal 90°). The sweep reverses before each yaw limit, by 3° or the distance travelled in 0.3 s if that is more (`APCAM_GIMBAL_YAW_MIN` / `APCAM_GIMBAL_YAW_MAX`
of the target), so the camera never drives into a stop. Backends that slow the gimbal
near the end of travel, such as the C13, slow the sweep over the last few degrees.
Gimbals with continuous yaw (MT11, ZT30) sweep through the front and turn back before the rear seam.
The commanded rate is never below 6°/s (or the gimbal maximum if lower), because gimbals ignore rates inside their dead zone.

Pitch is commanded to 0°, level with the horizon: the gimbal's pitch feedback is already stabilized,
so the sweep stays level when the aircraft pitches.

The status file used by Survey reports `"mode":2` with `"pattern":8` and a `state` of *radar sweeping left* or
*radar sweeping right*. `sitl/test_radar.py` exercises the pattern against the MT11 simulator.
