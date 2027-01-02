#!/usr/bin/env python3
"""Writes the flash of a SIYI A8 mini's gimbal MCU through an ST-Link. ONLY RUN IN SIMULATION SO FAR.

    a8_swd_flash.py check [BACKUP]                  print what would be sent. Connects to nothing
    a8_swd_flash.py test-page --connect BACKUP      prove on one unused page that writing works, then put it back
    a8_swd_flash.py restore --connect BACKUP        make the flash equal to the backup

Without --connect nothing is opened. Read docs/swd-restore.md first. Needs OpenOCD 0.12 or newer, nothing else.
OpenOCD never touches the flash controller: every command passes allowed() of a8_ram_probe.py, which lets this tool
write RAM only. A small program in RAM, boards/siyi_a8/flash_writer, writes one page per request and checks each.

Exit codes: 0 done and compared. 1 refused, or stopped by you, with the flash as it was. 2 failed, with the flash as
it was. 3 the flash is not as it should be, or not known: run restore.
"""
import argparse
import contextlib
import hashlib
import json
import re
import signal
import struct
import sys
import time
import zlib
from pathlib import Path

import a8_ram_probe as probe
from a8_ram_probe import APB1_CLOCKS, APB2_CLOCKS, CHIP_ID, CPUID, DHCSR, FLASH, FLASH_SIZE, OPTIONS, RAM, Stop

IMAGE = probe.ROOT / "build/siyi_a8_flash_writer/flash_writer.bin"
PAGE = 2048
APP = FLASH + 0x3800                                # the loader is below
SETTINGS = range(FLASH + 0x7D800, FLASH + 0x7F800)  # SIYI's four pages of calibration and settings
STATE, READY_WORD = FLASH + 0x7F800, 0x55AA55AA     # without this word the loader does not start the firmware
BLANK = b"\xff" * PAGE

# As in boards/siyi_a8/flash_writer/flash_writer.cpp
BLOCK, MAGIC, VERSION = RAM + 0x200, 0x57463841, 1
NAMES = "magic version bytes state heartbeat completed result failed_at flash_status go address length permission checksum".split()
HEAD = struct.Struct(f"<{len(NAMES)}I")
GO_AT, ADDRESS_AT, DATA_AT = (BLOCK + 4 * NAMES.index("go"), BLOCK + 4 * NAMES.index("address"), BLOCK + HEAD.size)
GO, LOADER_TOO = 0x21574F4E, 0x4C4F4144
LOADED, READY, BUSY = range(3)
RESULTS = ("nothing", "written", "already right", "bad length", "bad address", "loader page refused", "bad checksum", "wrong chip",
           "read protection is on", "not on the internal oscillator", "the lock bit does not work as expected", "flash stays busy",
           "the page does not erase", "a word does not take its value", "the page reads back wrong", "flash did not lock again")
WRITTEN, SAME, BAD_CHECKSUM, REFUSALS = 1, 2, 6, range(3, 11)     # a refusal comes before any erase
TRIES = 2       # for a page that does not verify

RESTORE = ("The gimbal stays limp, its motors off. Nothing is being written now, so you may cut its power. To repair the "
           "flash, run: a8_swd_flash.py restore --connect BACKUP")
LOST = ("A page that was being written is finished by the program in the MCU, without this computer. Keep the gimbal's "
        "power on for ten more seconds.")


class Refused(Stop):
    """Ends the run before anything was changed, for a reason that is not a fault."""


class Interrupt:
    """Ctrl-C only sets a mark, which is looked at where stopping is safe."""
    def __init__(self):
        self.wanted = False

    def __call__(self, *_):
        self.wanted = True
        print("\nStopping at the next safe place. Leave the power on", flush=True)

    def check(self):
        if self.wanted:
            raise Refused("Stopped by you")


def pages(image):
    return [(FLASH + at, image[at:at + PAGE]) for at in range(0, len(image), PAGE)]


def load_backup(path):
    path = Path(path)
    try:
        backup = path.read_bytes()
        listed = [f for f in (path.with_name(path.name + ".sha256"), path.with_suffix(".sha256")) if f.is_file()]
        sums = [f.read_text().split()[:1] for f in listed]
    except (OSError, UnicodeDecodeError) as error:
        raise Refused(f"The backup cannot be read: {error}")
    if len(backup) != FLASH_SIZE:
        raise Refused(f"The backup must have {FLASH_SIZE} bytes, this file has {len(backup)}")
    if sums and sums[0] != [hashlib.sha256(backup).hexdigest()]:
        raise Refused(f"The backup does not match its checksum file {listed[0].name}")
    for start, end in ((FLASH, APP), (APP, STATE)):
        stack, code = struct.unpack_from("<2I", backup, start - FLASH)
        if not 0x20000000 < stack <= 0x20024000 or stack % 4 or not code & 1 or not start <= code < end:
            raise Refused(f"This is not a backup of an A8's whole flash: no program starts at {start:#x}")
    if struct.unpack_from("<I", backup, STATE - FLASH)[0] != READY_WORD:
        raise Refused("This backup was made during an update: its ready word is missing. SIYI's firmware would not start")
    return backup


def references(backup):
    """Every address in flash that some place in the backup may mean, as {page: places}. Looks at every byte offset for
    a full address, and for one counted from 0, where the flash appears as well; at every pair of halfwords for a
    jump, a call, or the upper half of an address. Most are chance: it is only used to keep away from them."""
    found, size = {}, len(backup)

    def note(target, place):
        found.setdefault(target // PAGE * PAGE, []).append(place)
    for offset in range(4):
        for i, (value,) in enumerate(struct.iter_unpack("<I", backup[offset:size - (size - offset) % 4])):
            value -= FLASH if value >= FLASH else 0
            if PAGE <= value < size:
                note(value, offset + 4 * i)
    half = struct.unpack(f"<{size // 2}H", backup)
    for i, (first, second) in enumerate(zip(half, half[1:])):
        if first & 0xFBF0 == 0xF2C0 and not second & 0x8000:      # movt
            upper = (first & 15) << 12 | (first >> 10 & 1) << 11 | (second >> 12 & 7) << 8 | second & 255
            if 0x800 <= upper < 0x808:
                for at in range((upper - 0x800) << 16, (upper - 0x7FF) << 16, PAGE):
                    note(at, 2 * i)
        elif first & 0xF800 == 0xF000 and second & 0x9000 == 0x9000:     # bl, b.w
            sign = first >> 10 & 1
            upper = (1 ^ second >> 13 & 1 ^ sign) << 23 | (1 ^ second >> 11 & 1 ^ sign) << 22
            target = 2 * i + 4 + (upper | (first & 0x3FF) << 12 | (second & 0x7FF) << 1) - (sign << 24)
            if 0 <= target < size:
                note(target, 2 * i)
    return found


def unused_page(backup):
    """The page for the test: in the longest run of zero-filled pages, as near its middle as possible, with two such
    pages on each side, and nothing in the image that may refer to it."""
    zero = [not any(data) for _, data in pages(backup)]
    runs, start = [], None
    for i, empty in enumerate([*zero, False]):
        if empty and start is None:
            start = i
        elif not empty and start is not None:
            runs.append((i - start, start))
            start = None
    length, start = max(runs, default=(0, 0))
    found = references(backup) if length >= 5 else {}
    for i in sorted(range(start + 2, start + length - 2), key=lambda i: abs(2 * i - 2 * start - length)):
        if APP <= FLASH + i * PAGE < SETTINGS[0] and i * PAGE not in found:
            return FLASH + i * PAGE, (FLASH + start * PAGE, FLASH + (start + length) * PAGE)
    raise Refused("This backup has no page that is surely unused, so there is nothing to test on")


def pattern(page):
    """Differs in every word, has both values of every bit, and depends on the address."""
    return struct.pack("<512I", *((page + 4 * i) * 0x9E3779B1 & 0xFFFFFFFF for i in range(512)))


def plan(flash, backup, loader):
    """The writes that turn flash into backup, as (address, data).

    The ready word goes first and comes back last, so after a cut anywhere between, SIYI's loader waits instead of
    starting half a firmware. For the loader, its first page with the vectors has the same part."""
    different = [(at, new) for (at, old), (_, new) in zip(pages(flash), pages(backup)) if old != new]
    low = [at for at, _ in different if at < APP]
    if low and not loader:
        raise Refused(f"The loader differs from the backup at {', '.join(map(hex, low))}. Is this the backup of this gimbal? "
                      "If it is, and the loader is damaged, add --restore-loader")
    if not different:
        return []
    gates = ([FLASH] if low else []) + [STATE]
    now = dict(pages(flash))
    closed = [(at, BLANK) for at in reversed(gates) if now[at] != BLANK] if [at for at, _ in different] != [STATE] else []
    opened = [(at, data) for at, data in pages(backup) if at in gates]
    return closed + [(at, data) for at, data in different if at not in gates] + opened


def request_checksum(address, data, permission):
    return zlib.crc32(struct.pack("<3I", address, len(data), permission) + data)


def request_commands(address, data, permission=0):
    """The data, then the request, then the word that starts it."""
    def write(at, raw):
        return probe.checked(f"write_memory 0x{at:08x} 32 {{{' '.join(f'0x{w:x}' for w in struct.unpack(f'<{len(raw) // 4}I', raw))}}}")
    yield from (write(DATA_AT + at, data[at:at + 4 * probe.CHUNK]) for at in range(0, len(data), 4 * probe.CHUNK))
    yield write(ADDRESS_AT, struct.pack("<4I", address, len(data), permission, request_checksum(address, data, permission)))
    yield write(GO_AT, struct.pack("<I", GO))


def read_image(path):
    try:
        image = Path(path).read_bytes()
    except OSError:
        raise Refused(f"No flash program at {path}. Build it: make -f tools/dev.mk gimbal-mcu-flash-writer")
    good = len(image) % 4 == 0 and DATA_AT + PAGE - RAM <= len(image) <= 0x4000
    good = good and struct.unpack_from("<4I", image, BLOCK - RAM) == (MAGIC, VERSION, HEAD.size + PAGE, LOADED)
    if not good or not DATA_AT + PAGE <= probe.entry(image) < RAM + len(image):
        raise Refused(f"{path} is not the flash program of this version")
    return image


class Session:
    """The MCU, held before its first instruction, later with the flash program running."""
    def __init__(self, options, interrupt):
        self.interrupt, self.image = interrupt, read_image(options.image)
        self.changed = False        # from the first request on, until the whole flash was compared
        self.held = False
        self.written = []
        self.link = probe.Link(options.openocd, probe.NO_RESET)

    def start(self):
        probe.identify(self.link)
        # A lost connection may have left the program at work. A reset now would tear its page.
        for _ in range(100):
            head = struct.unpack("<4I", self.link.read(BLOCK, 16))
            if head != (MAGIC, VERSION, HEAD.size + PAGE, BUSY):
                break
            time.sleep(0.05)
        self.held = True
        probe.halt_at_reset(self.link, probe.NO_CATCH.replace("test", "flash program"))
        probe.identify(self.link)

    def read_flash(self, why):
        print(f"{why}: reading 512 KiB, about 15 seconds", flush=True)
        flash = b""
        for at in range(0, FLASH_SIZE, 16 * PAGE):
            self.interrupt.check()
            flash += self.link.read(FLASH + at, 16 * PAGE)
        return flash

    def head(self):
        head = dict(zip(NAMES, HEAD.unpack(self.link.read(BLOCK, HEAD.size))))
        if (head["magic"], head["version"], head["bytes"]) != (MAGIC, VERSION, HEAD.size + PAGE):
            raise Stop("The flash program vanished from RAM: the MCU was reset, perhaps by a power dip")
        return head

    def alive(self):
        """RAM may keep the program's words after a reset, so only a running count proves that it runs."""
        before = self.head()
        for _ in range(20):
            now = self.head()
            if now["heartbeat"] != before["heartbeat"] and now["state"] == READY:
                return now
            time.sleep(0.02)
        probe.show_causes(self.link, "until now")
        raise Stop("The flash program does not run any more: the MCU was reset or hangs")

    def load(self):
        probe.load(self.link, self.image)
        probe.show_causes(self.link, "before the start")
        self.link.send(f"resume 0x{probe.entry(self.image):08x}")
        self.alive()

    def request(self, address, data, permission):
        """One page. Returns the program's answer."""
        for _ in range(3):      # a damaged request is refused by its checksum and changes nothing
            before, was_changed = self.alive()["completed"], self.changed
            self.changed = True
            for command in request_commands(address, data, permission):
                self.link.send(command)
            end = time.monotonic() + 15
            while (head := self.head())["completed"] == before:
                if time.monotonic() > end:
                    raise Stop(f"No answer from the flash program about the page at {address:#x}")
                time.sleep(0.01)
            if head["result"] in REFUSALS:
                self.changed = was_changed
            if head["result"] != BAD_CHECKSUM:
                break
        return head

    def write(self, address, data, loader=False):
        if address < APP and not loader:
            raise AssertionError("a loader page")
        for _ in range(TRIES):
            head = self.request(address, data, LOADER_TOO if address < APP else 0)
            if head["result"] in (WRITTEN, SAME):
                break
        else:
            result = RESULTS[head["result"]] if head["result"] < len(RESULTS) else head["result"]
            raise Stop(f"The page at {address:#x} could not be written: {result}. First bad word at {head['failed_at']:#x}, flash "
                       f"status {head['flash_status']:#x}. If this repeats, that page is worn out or write protected")
        # Read over SWD as well, not only by the program.
        if self.link.read(address, PAGE) != data:
            raise Stop(f"The page at {address:#x} reads back wrong over SWD")
        self.written.append(address)

    def close(self):
        """SIYI's firmware starts only if the flash is as it was or as it should be."""
        try:
            if self.held and not self.changed:
                print("Resetting the MCU. SIYI's firmware starts and THE MOTORS COME ON")
                try:
                    self.link.send("reset run")
                    if self.link.word(DHCSR) >> 17 & 1:
                        raise Stop("it is still halted")
                except Stop as error:
                    print(f"The reset failed ({error}). Cut the gimbal's power and switch it on again. The flash is good")
        finally:
            self.link.close()


def show_ranges(different):
    for start, last in different[:20]:
        print(f"differs {start:#010x} to {last:#010x}")
    if len(different) > 20:
        print(f"and {len(different) - 20} more places")


def final_compare(session, expected):
    flash = session.read_flash("Final comparison")
    different = probe.ranges(flash, expected)
    show_ranges(different)
    if different:
        raise Stop("The flash is not as it should be")
    session.changed = False


def test_page(session, backup, report):
    page, run = unused_page(backup)
    report.update(page=page)
    print(f"Test page {page:#010x}. The backup is zero from {run[0]:#010x} to {run[1]:#010x}, and nothing in it refers to this page")
    session.start()
    before = session.read_flash("Comparing with the backup")
    different = probe.ranges(before, backup)
    show_ranges(different)
    if any(start not in SETTINGS or last not in SETTINGS for start, last in different):
        if all(page <= start and last < page + PAGE for start, last in different):
            raise Refused("Only the test page differs: an earlier test was cut. Run restore, then this test again")
        raise Refused("The flash differs from the backup outside SIYI's settings pages. Nothing was written")
    print("The flash matches the backup" + (", except for settings" if different else ""))
    session.load()
    session.interrupt.check()
    original = before[page - FLASH:page - FLASH + PAGE]
    # No stop between these: the page is put back first. All four take a second.
    for text, data in (("Erased, reads FF", BLANK), ("Pattern written and read back", pattern(page)), ("Erased again", BLANK),
                       ("Original content written", original)):
        session.write(page, data)
        print(text, flush=True)
    final_compare(session, before)
    print("TEST PASSED. One page was erased and written, and all 512 KiB are as they were before")


def restore(session, backup, loader, report):
    session.start()
    flash = session.read_flash("Comparing with the backup")
    steps = plan(flash, backup, loader)
    report.update(pages_to_write=len({at for at, _ in steps}))
    if not steps:
        print("The flash already equals the backup. Nothing was written")
        return
    show_ranges(probe.ranges(flash, backup))
    session.load()
    print(f"{len(steps)} page writes. DO NOT CUT THE POWER", flush=True)
    for i, (address, data) in enumerate(steps):
        session.interrupt.check()
        session.write(address, data, loader)
        print(f"{i + 1:3} of {len(steps)}: {address:#010x} {'erased' if data == BLANK else 'written'}", flush=True)
    final_compare(session, backup)
    print("RESTORED. The flash equals the backup")


def connected(options, backup, report):
    interrupt = Interrupt()
    old = {s: signal.signal(s, interrupt) for s in (signal.SIGINT, signal.SIGTERM)}
    session = None
    try:
        session = Session(options, interrupt)
        if options.action == "test-page":
            test_page(session, backup, report)
        else:
            restore(session, backup, options.restore_loader, report)
        return 0
    except Stop as error:
        changed = session is not None and session.changed
        if changed:
            print(f"STOPPED: {error}\n{'' if isinstance(error, Refused) else LOST + chr(10)}{RESTORE}")
        else:
            print(f"STOPPED: {error}\nThe flash was not changed")
        report.update(error=str(error))
        return 3 if changed else 1 if isinstance(error, Refused) else 2
    finally:
        if session:
            report.update(pages_written=sorted(set(session.written)), flash_changed=session.changed)
            session.close()
        for number, handler in old.items():
            signal.signal(number, handler)


def check(options, backup):
    image = read_image(options.image)
    line = " ".join(f"'{p}'" if re.search(r"\s", p) else p for p in probe.command_line(options.openocd, probe.NO_RESET, 6666))
    print(f"Dry run. Nothing is opened. The port 6666 stands for a free one.\n\n{line}")

    def read(*addresses):
        for address in addresses:
            print("  " + probe.checked(f"read_memory 0x{address:08x} 32 1"))

    def read_all():
        print("  " + probe.checked(f"read_memory 0x{FLASH:08x} 32 {probe.CHUNK}") + f"    and so on to {FLASH + FLASH_SIZE:#x}")
    read(CPUID, CHIP_ID, OPTIONS)
    print("  reset halt")
    read(DHCSR)
    print("  reg pc")
    read(FLASH + 4, APB1_CLOCKS, APB2_CLOCKS, CPUID, CHIP_ID, OPTIONS)
    read_all()
    for command in probe.load_commands(image):
        print(f"  {command[:60]} ...    the flash program")
    print(f"  read_memory 0x{RAM:08x} 32 {probe.CHUNK}    and so on, {len(image)} bytes")
    read(probe.RESET_CAUSES)
    print("  " + probe.checked(f"resume 0x{probe.entry(image):08x}"))
    page = unused_page(backup)[0] if backup else None
    print(f"\nFor each page{f', here the test page {page:#x} with its pattern' if page else ', here 0x08060000 as an example'}:")
    print(f"  read_memory 0x{BLOCK:08x} 32 {len(NAMES)}    the program's state, twice")
    for command in request_commands(page or 0x08060000, pattern(page or 0x08060000)):
        print(f"  {command[:100]}{' ...' if len(command) > 100 else ''}")
    print(f"  read_memory 0x{BLOCK:08x} 32 {len(NAMES)}    until the page is done\n  read_memory 0x{page or 0x08060000:08x} 32 {probe.CHUNK}    "
          "and so on, the page\n\nAt the end:")
    read_all()
    print("  reset run    only if the flash is as it should be")
    read(DHCSR)
    print("  shutdown")
    return 0


def main(arguments=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", choices=("check", "test-page", "restore"))
    parser.add_argument("backup", nargs="?", help="the 512 KiB flash backup of this unit")
    parser.add_argument("--connect", action="store_true", help="really use the ST-Link")
    parser.add_argument("--restore-loader", action="store_true", help="for restore: also write the loader, if it differs")
    parser.add_argument("--json", action="store_true", help="one JSON object on stdout, the messages on stderr")
    parser.add_argument("--image", default=IMAGE, help="the program, flash_writer.bin")
    parser.add_argument("--openocd", default="openocd")
    options = parser.parse_intermixed_args(arguments)
    report = dict(action=options.action, connected=options.connect)
    with contextlib.redirect_stdout(sys.stderr) if options.json else contextlib.nullcontext():
        try:
            if options.action == "check" and options.connect or options.restore_loader and options.action != "restore":
                raise Refused("check never connects, and --restore-loader is for restore only")
            if options.action != "check" and not options.backup:
                raise Refused(f"{options.action} needs the backup file")
            backup = load_backup(options.backup) if options.backup else None
            code = connected(options, backup, report) if options.connect else check(options, backup)
        except Stop as error:
            print(f"STOPPED: {error}\nNothing was sent")
            report.update(error=str(error))
            code = 1
    if options.json:
        print(json.dumps(dict(report, exit_code=code)))
    return code


if __name__ == "__main__":
    sys.exit(main())
