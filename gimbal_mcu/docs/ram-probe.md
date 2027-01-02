# First hardware test: sensors only, from RAM

A small program reads the gimbal's sensors for ten seconds. It runs from the MCU's RAM and writes no flash.
**Cutting the power removes it and brings SIYI's firmware back.** It has no motor code.

**(S)** marks what only a simulation has shown. Nothing here has run on a gimbal.

## You need

* An ST-Link V2 or V3, and the flash backup of this unit.
* OpenOCD 0.12.0 or newer: `sudo apt install openocd` on Ubuntu 24.04, `brew install openocd` on a Mac. OpenOCD has
  no N32G4 target. The tool brings its own settings, without a flash bank, so OpenOCD has no flash to write.
* The camera held by foam, free of loose wires, with room to move. A 12 V supply with a current limit.

## Wiring

Do this with the gimbal's power and USB off. Pads of J2, counted from the square one:

| Pad | Mark | To the ST-Link |
| --- | --- | --- |
| 1 | DIO | SWDIO |
| 2 | CLK | SWCLK |
| 3 | V | Nothing, or the *sense input* of a genuine ST-Link (VAPP, TVCC). **Never a 3.3 V output**, as many small probes have |
| 4 | R | NRST |
| 5 | GND | GND |

* Nobody has measured yet that R is the reset. With the power off, check that it connects to pin 7 of the MCU.
* By default, `run` needs the reset wire. Step 5 has a way without it. It holds the MCU in reset while it connects, so that SIYI's motor code never starts
  and neither does its watchdog, which nothing can stop. On some small probes the RST pin does not do this.
* The gimbal's own supply powers everything. The probe powers nothing.

## Steps

From the repository root:

1. **Build, and read the commands.** Nothing connects. Each one is in a fixed list in the tool, and none can write,
   erase or unlock flash or option bytes.

   ```sh
   make -f tools/dev.mk gimbal-mcu-ram-probe
   python3 gimbal_mcu/tools/a8_ram_probe.py check
   ```

2. **Connect** the ST-Link to the computer, then switch the gimbal on. SIYI's firmware starts as usual.

3. **Compare the flash.** This only reads, needs no reset wire and leaves SIYI's firmware running. Expect `The flash
   matches the backup`. A changed setting shows as a few addresses from `0x0807d800` on. Stop if others differ.

   ```sh
   python3 gimbal_mcu/tools/a8_ram_probe.py compare BACKUP --connect
   ```

4. **Check the reset wire.** This halts nothing. The MCU restarts once, and with it SIYI's motors.

   ```sh
   python3 gimbal_mcu/tools/a8_ram_probe.py wire --connect
   ```

   `run` repeats this check first, and stops before it halts anything if the wire does not work.

5. **Run the test.** Support the camera: **it goes limp at once.** Keep it still.

   ```sh
   python3 gimbal_mcu/tools/a8_ram_probe.py run --connect
   ```

   Expect a count to 100, a table with `All checks passed` **(S)**, and a file with `PRIVATE` in its name. Do not
   publish that file: it holds the zero positions stored in this unit's encoders. Then the tool resets the MCU,
   and **SIYI's motors come on**.

   If the probe's RST pin does nothing, as on many small ones, add `--no-reset-wire`. The MCU is then told to
   restart and to stop before its first instruction. If it does not stop there, the tool restarts it and ends.

6. **Run it again** with each joint turned by hand meanwhile. `moved` should grow for that joint only. Then
   `rotation` and `acceleration` may say `PROBLEM`.

7. **Compare again**, as in step 3.

## Cut the power if

* a motor moves, hums or warms up while the camera should be limp, or the current rises above what SIYI's firmware used;
* the tool says so, or hangs for more than a minute.

It is always safe to cut the power: nothing is being written.

## If it stops

| Message | Meaning |
| --- | --- |
| The reset wire does not work | The test did not start. Cut the power, check the wire |
| Read protection is on | Stop. **Never remove it: that erases the chip** |
| The option bytes start the watchdog | The test cannot run without resets. The backup does not hold the option bytes, so only this check tells |
| Not the A8's MCU | Wrong wiring or another board |
| Causes of resets: memory protection (MMU) | Code in RAM did what this MCU allows only to code in flash, as writing the address of the interrupt table. A fault in the test, not in the board |
| Did not start, vanished, connection lost | Cut the power, wait five seconds, try once more |
| No motion sensor | The encoder angles are then missing as well: our driver trusts no reading without that sensor's identity **(S)** |

## The motor drivers during the test

PA9 (`DRV_GPIO_NSLEEP`), the nine motor pins and the heater pin stay floating inputs, as a reset leaves them. SIYI's loader
leaves them so too, at every start and while it waits for an update. Its application then drives PA9 high.
This comes from running SIYI's code in an emulator, not from a measurement.

**Unknown:** the driver part, whether the board pulls PA9 up or down, and what the drivers do with floating inputs.
Driving PA9 low might be safer if low means sleep, as the name suggests. Nobody has measured that, and the wrong level
would wake the drivers, so the program leaves the pin alone. Measure PA9 during this test: the level, and whether
a 100 kOhm resistor to ground changes it.
