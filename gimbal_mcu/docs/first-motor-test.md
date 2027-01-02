# First motor test

One motor at a time, weak and brief, started over USB. It needs its own image, `motor-test`. It has
run on one real gimbal. The camera stays limp except during a test, which ends by itself within 2.4 seconds,
and during [live control](#live-control).

## Build and install it

It needs Arm GCC 10. Run this from the repository root. `STOCK_FILE` is SIYI's gimbal firmware, which the installer wants as the way back.

```sh
make -f gimbal_mcu/boards/siyi_a8/build.mk OUT=build/siyi_a8/motor-test DEFINES=-DSIYI_A8_MOTOR_TEST=1
python3 gimbal_mcu/tools/a8_package.py make build/siyi_a8/motor-test/app.bin build/a8-motor-test
python3 gimbal_mcu/tools/a8_update.py install build/a8-motor-test --stock STOCK_FILE --allow-motor-test --write
```

Then do the restart that the installer asks for. To go back: `a8_update.py restore STOCK_FILE --write`. The
[install guide](install.md) explains what can go wrong. Run the commands below in `gimbal_mcu/`.

## Nudge one joint

Supply 12 V, current limit 1 A. Hold the base. Leave the joint free and near the middle of its travel:
roll within 9 degrees of centre. Wait 10 seconds after power-up.

```sh
python3 tools/a8_motor_test.py wake --out wake-PRIVATE.json
python3 tools/a8_motor_test.py nudge yaw --volts 0.3 --out yaw-03-PRIVATE.json
```

1. `wake`: nine equal phases, then PA9 high for 1.5 s. Expect `COMPLETE`, no motion, and small current changes.
   A joint may feel stiffer. If it does not, PA9 may have the other polarity.
2. `nudge`: the field turns 1/8 electrical turn out and back, 11.25 degrees at the joint. Expect the count to rise
   and come back. If nothing moves, raise `--volts` in steps of 0.2, up to 2.0. Then roll and pitch.

`--volts` is the amplitude of one phase against the star point. Between two phases it is up to 1.73 times that.
The firmware scales it with the measured supply.

**Ctrl-C** stops a test. **Cut the power** if anything gets warm, smells, buzzes after a test has ended, moves by
itself, or if the supply reaches its current limit. After `STOPPED`, read the reason before the next try.

The gimbal stops by itself after 0.3 s without USB and at the end of the 2 s test. This first version has **no stop** for
current, supply, wrong or too much movement, or travel limits. It relies on the current limit of the bench supply: 12 V, 1 A.

## Live control

```sh
python3 tools/a8_jog.py page                                          # http://127.0.0.1:8767
python3 tools/a8_jog.py turn yaw --to 60 0 --out yaw-PRIVATE.json     # by itself, with more voltage if it gets stuck
```

Hold an arrow to turn a joint. It holds its place when you let go. Space switches all motors off, and so do 60 s without
a press and 0.3 s without the program. The field waits for a joint that is held, 15 degrees ahead of it at most. There
are no travel limits. On one real gimbal all three joints turned this way.
