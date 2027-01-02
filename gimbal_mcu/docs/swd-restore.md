# Writing the gimbal MCU's flash through an ST-Link

`tools/a8_swd_flash.py` proves that we can write this flash, and puts SIYI's firmware back from a backup.

**It has never run on hardware.** All of it has only been tested in simulation. It does not install our firmware.

OpenOCD has no flash driver for this MCU, and none is used. A small program in the MCU's RAM writes one page per
request. It refuses a wrong address, length or checksum, the loader's pages without a special permission, another
chip, read protection and a wrong clock. It unlocks the flash for one page only and checks that page. It knows no
mass erase and never touches the option bytes. It has no motor, heater or pin code: **the camera hangs limp.**

## You need

* The ST-Link and the wires of [the sensor test](ram-probe.md), which must have passed first. The reset wire is not used.
* The 512 KiB backup **of this same gimbal**. Another one's holds the wrong calibration. Keep a second copy elsewhere.
* A steady 12 V supply and a computer that will not go to sleep. Support the camera.

## Steps

From the repository root:

1. **Build, and read what would be sent.** Nothing connects.

   ```sh
   make -f tools/dev.mk gimbal-mcu-flash-writer
   python3 gimbal_mcu/tools/a8_swd_flash.py check BACKUP
   ```

2. **Test one unused page.** About a minute.

   ```sh
   python3 gimbal_mcu/tools/a8_swd_flash.py test-page --connect BACKUP
   ```

   It compares the whole flash with the backup and stops if they differ, except in SIYI's settings pages
   (`0x0807D800` to `0x0807F7FF`). It picks a page that is zero in the backup and that nothing there refers to. It
   erases the page, writes a pattern, erases it again and writes the old content. Then it compares the whole flash
   once more. Expect `TEST PASSED`. **SIYI's motors then come on.**

3. **Restore**, only when the flash has to be repaired.

   ```sh
   python3 gimbal_mcu/tools/a8_swd_flash.py restore --connect BACKUP
   ```

   It writes only the pages that differ, settings too, and compares everything at the end. Expect `RESTORED`.
   If the loader (below `0x08003800`) differs, it refuses. First make sure that this is the right backup. Only if the
   loader really is damaged, add `--restore-loader`.

`--json` prints one JSON object on stdout. Exit codes: 0 done and compared; 1 refused or stopped by you, flash not
changed; 2 failed, flash not changed; 3 the flash is changed or unknown, so run `restore`.

## When to cut the power

* **Not while pages are written**, from `DO NOT CUT THE POWER`, or from `The flash matches the backup` in the page test,
  until the final comparison starts.
* **At any other time it is safe**, also after the tool stopped with an error. If the connection was lost, wait ten
  seconds first: the MCU finishes its page alone.
* **If something gets hot, smells or moves, cut it at once.** A damaged page can be repaired.

If the power goes during a page write, that page is left half erased or half written. No other page changes. Connect
again and run `restore`. In a restore, the word that lets SIYI's loader start the firmware is erased first and written
last, so until then the loader should wait, with the motors off. After a cut in the page test, SIYI's firmware starts as
usual, as it does not use that page. With `--restore-loader` a cut can leave no working loader. Then
only the ST-Link can repair it, again with `restore --restore-loader`.

A page cut at the very end of its erase or write can read right and still be weak. `restore` cannot see that.

## What can go wrong

| Message | Do this |
| --- | --- |
| The flash differs from the backup outside SIYI's settings pages | Nothing was written. Wrong backup, or another firmware version |
| Only the test page differs | An earlier test was cut. Run `restore`, then the test again |
| Read protection is on | Stop. **Never remove it: that erases the chip** |
| The flash program vanished, or does not run any more | The MCU was reset. Look at the causes shown and at the supply, then run `restore` |
| The connection was lost | Wait ten seconds, check the wires, run `restore` |
| The page could not be written | Run `restore` once more. If the same page fails again, it is worn out or write protected |
| The lock bit does not work as expected | This chip differs from the maker's library. Do not go on |

Ctrl-C is safe. The tool stops after the current page, and the page test first puts its page back.

## What only hardware can show

* Whether the MCU's memory protection lets code in RAM write flash. If not, expect a reset with the cause `memory
  protection (MMU)` at the first erase, on the unused page.
* The lock bit. SIYI's code never sets it. It is taken from the chip maker's library and checked before each use.
* Real erase and write times, and what a page cut in the middle reads.
* Whether the ST-Link can still stop an MCU whose loader is erased.
* That nothing reads the test page. The tool looks for addresses, jumps and calls in the backup. It cannot see an
  address that the firmware computes.
