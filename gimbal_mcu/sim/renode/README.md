# The controller and its interrupts in Renode

Renode runs a small image with the real `Gimbal::Controller` on an emulated Cortex-M4, with its own interrupt
controller and virtual clock. It checks what the other tests only imitate: boot and warm reset over unknown RAM,
a thousand system ticks, the age of a sample to the microsecond, a tick that comes late, and that the image never
writes a motor output. Broken images must be noticed.

```sh
python3 -m venv build/gimbal_mcu/robot && build/gimbal_mcu/robot/bin/pip install robotframework==7.5.1
make -f tools/dev.mk gimbal-mcu-renode-test
```

Renode (tested with 1.16.1) is looked up in `RENODE`, PATH and the ArduPilot cache. Without it the result is `blocked`.
Run it after a change to the controller's timing, arming or start. It is not part of the tests for each pull request.

* The board is invented: all devices and addresses are synthetic, and it is not the A8's image. That one is tested in
  `boards/siyi_a8/tests`.
* Renode's time says nothing about speed on the real processor.
* Each run leaves its report, build commands, logs and traces in `build/gimbal_mcu/<time>/renode`.
