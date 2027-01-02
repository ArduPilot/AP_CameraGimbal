"""The flash writer as built, in the board model, and tools/a8_swd_flash.py against a pretended OpenOCD around it.

    swd_flash.py program    the program alone: refusals, power cuts at every flash operation, worn pages, defects
    swd_flash.py refusals   the tool with the program: what it refuses, with the flash unchanged
    swd_flash.py work       both actions, worn pages, Ctrl-C
    swd_flash.py cuts 1of8  power cuts, resets and lost connections at every step of both actions, a part of them

All but the first need the stock image (A8_MCU_IMAGE).

Opens no USB and starts no real OpenOCD. Says what the code does, not what the chip does.
"""
import contextlib
import io
import json
import os
import random
import re
import signal
import socket
import struct
import subprocess
import sys
import tempfile
from multiprocessing import Pool
from pathlib import Path
from unittest import mock

if sys.argv[1:] == ["--fake", "--version"]:
    sys.exit(print("Open On-Chip Debugger 0.12.0"))

from unicorn import UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE, UcError  # noqa: E402
from unicorn.arm_const import UC_ARM_REG_MSP, UC_ARM_REG_PC  # noqa: E402

from machine import ARM, FF, FLASH, Machine, PowerCut  # noqa: E402

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "gimbal_mcu/tools"))
import a8_ram_probe as probe  # noqa: E402
import a8_swd_flash as tool  # noqa: E402

WRITER = ROOT / "gimbal_mcu/boards/siyi_a8/flash_writer"
PAGE, STATE, APP = tool.PAGE, tool.STATE, tool.APP
KEY, STATUS, CONTROL, ADDRESS = 0x40022004, 0x4002200C, 0x40022010, 0x40022014
NORMAL = {0xE000ED00: 0x410FC241, 0xE0042000: 0x00A84500, 0x4002201C: 0x03FFFFFC, 0x4002101C: 0, 0x40021018: 0}


def need(good, why):
    if not good:
        raise AssertionError(why)


def build(folder, source=None):
    made = subprocess.run(["make", "-f", str(WRITER / "build.mk"), f"OUT={folder}", f"ARM_PREFIX={ARM}",
                           *([f"WRITER={source}"] if source else [])], cwd=ROOT, capture_output=True, text=True)
    need(made.returncode == 0, made.stderr[-2000:])
    return folder / "flash_writer.bin"


class Board(Machine):
    """The model with a flash that can be locked and busy, that wears out, and that lets every page be written. What
    may be written is judged by comparing the whole flash afterwards, and by the list of operations."""
    def __init__(self, flash, words=None, bad=(), dead=(), cut=None):
        super().__init__(flash, {"delay_us": 0x20007FF0})
        self.words, self.bad, self.dead = {**NORMAL, **(words or {})}, set(bad), set(dead)
        self.ops = []           # (kind, address)
        self.reset(power_loss=True)
        self.cut = cut

    def _wfi(self):
        self._wfi_cache = []
        return []

    def reset(self, **how):
        super().reset(**how)
        self.control, self.busy, self.status, self.jammed = self.words.get(CONTROL, 0x80), 0, 0, False
        for address, value in self.words.items():
            self.w32(address, value)
        self.uc.hook_add(UC_HOOK_MEM_READ, self._flash_read, begin=FLASH, end=FLASH + 0x7FFFF)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._elsewhere, begin=0, end=FLASH - 1)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._elsewhere, begin=FLASH + 0x80000, end=0x1FFFFFFF)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._elsewhere, begin=0x20006000, end=0x3FFFFFFF)

    def problem(self, text):
        self.violations.append(f"{text} at {self.uc.reg_read(UC_ARM_REG_PC):#x}")

    def _elsewhere(self, u, access, a, size, value, _):
        self.problem(f"write to {a:#x}")

    def _flash_read(self, u, access, a, size, value, _):
        if self.busy:
            self.problem("reads flash while it is busy")

    def _read(self, u, access, a, size, value, _):
        self._settle()
        if a == STATUS:
            self.w32(a, self.status | (self.busy > 0))
            self.busy = max(0, self.busy - 1)
        elif a == CONTROL:
            self.w32(a, self.control)

    def _write(self, u, access, a, size, value, _):
        self._settle()
        value &= FF
        if a not in (KEY, STATUS, CONTROL, ADDRESS) or size != 4:
            return self.problem(f"write {value:#x} to {a:#x}")
        if self.busy:
            self.problem("a flash register changed while flash is busy")
        if a == KEY:
            expected = (0x45670123, 0xCDEF89AB)[min(self.unlocked, 1)]
            self.jammed |= not self.control & 0x80 or value != expected
            self.unlocked += 1
            if self.unlocked == 2 and not self.jammed:
                self.control = 0
        elif a == STATUS:
            self.status &= ~value
        elif a == CONTROL and not self.control & 0x80:
            if value not in (0, 1, 2, 0x42, 0x80):
                self.problem(f"flash control {value:#x}")
            self.control = value
            if value & 0x80:
                self.unlocked = 0
            elif value & 0x42 == 0x42:
                self._erase()

    def _erase(self):
        page = self.r32(ADDRESS)
        self.ops.append(("erase", page))
        if page % PAGE or not FLASH <= page < FLASH + 0x80000:
            return self.problem(f"erase of {page:#x}")
        mode = self._operation("erase")
        if mode != "before" and page not in self.dead:
            old = bytes(self.uc.mem_read(page, PAGE))
            self.uc.mem_write(page, bytes(b | self.random.getrandbits(8) for b in old) if mode == "torn" else b"\xff" * PAGE)
        self.busy, self.status = 5, 0x20
        if mode:
            self.uc.emu_stop()

    def _flash_write(self, u, access, a, size, value, _):
        old, value = self.r32(a & ~3), value & FF
        self.ops.append(("program", a))
        if size != 4 or a & 3 or self.control != 1 or self.busy:
            self.problem(f"bad flash store to {a:#x}")
        if old != FF:
            self.problem(f"programmed twice: {a:#x}")
        mode = self._operation("program")
        new = old if mode == "before" or a in self.bad else old & value
        self.store = (a, new | (old & self.random.getrandbits(32) if mode == "torn" else 0))
        self.busy, self.status = 3, 0x20
        if mode:
            u.emu_stop()

    # The debugger's side
    def start(self, image):
        self.uc.mem_write(probe.RAM, image)
        self.uc.reg_write(UC_ARM_REG_MSP, 0x200026C0)
        self.uc.reg_write(UC_ARM_REG_PC, probe.entry(image) | 1)

    def step(self, count=20000):
        try:
            self.uc.emu_start(self.uc.reg_read(UC_ARM_REG_PC) | 1, 0xFFFFFFFE, count=count)
        except UcError as error:
            self.problem(f"fault {error}")
        self._settle()
        if self.cutting:
            raise PowerCut

    def head(self):
        return dict(zip(tool.NAMES, tool.HEAD.unpack(self.uc.mem_read(tool.BLOCK, tool.HEAD.size))))

    def finish(self):
        """Until the request is done, or the power goes."""
        for _ in range(3000):
            self.step()
            need(not self.violations, self.violations[:2])
            head = self.head()
            if head["state"] == tool.READY and head["go"] != tool.GO:
                return head
        raise AssertionError("the program never ends")

    def ask(self, address, data, permission=0, length=None, checksum=None, go=tool.GO):
        length = len(data) if length is None else length
        good = tool.zlib.crc32(struct.pack("<3I", address, length, permission) + data)
        self.uc.mem_write(tool.DATA_AT, data)
        self.uc.mem_write(tool.ADDRESS_AT, struct.pack("<4I", address, length, permission, good if checksum is None else checksum))
        self.w32(tool.GO_AT, go)
        return self.finish()["result"]

    def content(self):
        return bytes(self.uc.mem_read(FLASH, 0x80000))


def changed_pages(before, after):
    return {a for (a, x), (_, y) in zip(tool.pages(before), tool.pages(after)) if x != y}


# ---- The program alone

def some_flash():
    return random.Random(5).randbytes(0x80000)


def some_page(seed):
    return random.Random(seed).randbytes(PAGE - 64) + b"\xff" * 64


def refusals(image):
    flash, data = some_flash(), some_page(1)
    R = tool.RESULTS.index
    board = Board(flash)
    board.start(image)
    board.step()
    for length in (0, 4, PAGE - 4, PAGE + 4, 2 * PAGE, FF):
        need(board.ask(0x08010000, data, length=length) == R("bad length"), f"length {length}")
    for address in (0x08010004, 0x08010400, 0x08010001, 0x08080000, 0x0807F804, 0x07FFF800, 0, 0x10000, 0x1FFFF800, 0x20000000, 0x40022000, 0xFFFFF800):
        for permission in (0, tool.LOADER_TOO):
            need(board.ask(address, data, permission) == R("bad address"), f"address {address:#x}")
    for address in range(FLASH, APP, PAGE):
        need(board.ask(address, data) == R("loader page refused"), f"loader {address:#x}")
    need(board.ask(0x08010000, data, 1) == R("loader page refused"), "an unknown permission")
    need(board.ask(0x08010000, data, checksum=5) == R("bad checksum"), "checksum")
    good = tool.request_checksum(0x08010000, data, 0)
    need(board.ask(0x08010800, data, checksum=good) == R("bad checksum"), "the address is in the checksum")
    need(board.ask(0x08010000, data[:-1] + b"\xfe", checksum=good) == R("bad checksum"), "the data is in the checksum")
    for go in (0, 1, tool.GO ^ 1, tool.MAGIC):
        before = board.head()["completed"]
        board.ask(0x08010000, data, go=go)
        need(board.head()["completed"] == before, "started without the magic word")
    need(board.ask(0x08010000, flash[0x10000:0x10800]) == R("already right"), "same content")
    need(not board.ops and not board.unlocked and not board.violations and board.content() == flash, (board.ops[:2], board.violations[:2]))
    for name, words in {"wrong chip": {0xE0042000: 0x10036410}, "read protection is on": {0x4002201C: 0x03FFFFFE},
                        "not on the internal oscillator": {0x40021004: 0x0A}, "the lock bit does not work as expected": {CONTROL: 0}}.items():
        board = Board(flash, words)
        board.start(image)
        board.step()
        need(board.ask(0x08010000, data) == R(name) and not board.ops and not board.unlocked, name)


def good_writes(image):
    flash, board = some_flash(), Board(some_flash())
    board.start(image)
    board.step()
    expected = bytearray(flash)
    for seed, (address, permission) in enumerate(((APP, 0), (0x08042000, 0), (STATE, 0), (FLASH, tool.LOADER_TOO), (0x08042000, 0))):
        data = some_page(seed) if seed < 4 else tool.BLANK
        board.ops.clear()
        need(board.ask(address, data, permission) == tool.WRITTEN, f"write {address:#x}")
        expected[address - FLASH:address - FLASH + PAGE] = data
        need(board.content() == expected and board.control == 0x80, "another page changed, or flash stays unlocked")
        need(board.ops[0] == ("erase", address) and all(k == "program" and address <= a < address + PAGE for k, a in board.ops[1:]), board.ops[:3])
        need(seed == 4 or board.ops[-1][1] == address, "the first word is not last")
    need(not board.violations, board.violations[:3])


def worn(image):
    flash, page, data = some_flash(), 0x08020000, some_page(3)
    for faults, name, place in ((dict(dead=[page]), "the page does not erase", None), (dict(bad=[page + 0x40]), "a word does not take its value", page + 0x40)):
        board = Board(flash, **faults)
        board.start(image)
        board.step()
        need(board.ask(page, data) == tool.RESULTS.index(name), name)
        need(place is None or board.head()["failed_at"] == place, "where it failed")
        need(board.control == 0x80 and changed_pages(flash, board.content()) <= {page} and not board.violations, name)


def cuts(image, operations=range(1, 498)):
    """Power off at an operation: nothing but the page differs, and the same request then repairs it."""
    flash, page, data = some_flash(), 0x08030000, some_page(4)
    expected = flash[:0x30000] + data + flash[0x30000 + PAGE:]
    for operation in operations:
        for mode in ("before", "torn", "after") if operation < 4 else ("torn",):
            board = Board(flash, cut=(operation, mode))
            board.start(image)
            try:
                board.step()
                board.ask(page, data)
                raise AssertionError(f"no cut at {operation}")
            except PowerCut:
                pass
            board.cut = None
            board.reset(power_loss=True)
            need(changed_pages(flash, board.content()) <= {page} and board.control == 0x80, f"cut {operation} {mode}")
            board.start(image)
            board.step()
            need(board.ask(page, data) in (tool.WRITTEN, tool.SAME) and board.content() == expected and not board.violations, f"repair {operation}")
    return len(operations)


DEFECTS = {
    "no check of the range": ("request.address > FLASH_END - PAGE_BYTES", "false"),
    "no check of the alignment": ("request.address % PAGE_BYTES != 0 ||", ""),
    "no check of the length": ("request.length != PAGE_BYTES", "false"),
    "loader not guarded": ("request.address < APP_BASE && request.permission != LOADER_TOO", "false"),
    "no checksum": ("checksum(request, block.data) != request.checksum", "false"),
    "read protection ignored": ("(reg32(FLASH_OPTIONS) & PROTECTED) != 0", "false"),
    "mass erase": ("FLASH_PAGE_ERASE | FLASH_START", "4U | FLASH_START"),
    "option byte key": ("reg32(FLASH_KEY) = 0x45670123;", "reg32(0x40022008) = 0x45670123; reg32(FLASH_KEY) = 0x45670123;"),
    "not locked again": ("reg32(FLASH_CTRL) = FLASH_LOCK;", ""),
    "does not wait": ("(reg32(FLASH_STS) & FLASH_BUSY) == 0", "true"),
    "erase not checked": ("reg32(page + 4 * i) != BLANK", "false"),
    "words not checked": ("reg32(page + 4 * i) != value", "false"),
    "next page erased": ("reg32(FLASH_ADD) = page;", "reg32(FLASH_ADD) = page + PAGE_BYTES;"),
    "forwards": ("uint32_t i = PAGE_WORDS; i-- > 0;", "uint32_t i = 0; i < PAGE_WORDS; i++"),
    "starts without the magic word": ("block.go != GO", "block.go == 0"),
    "interrupt table moved": ("block.state = READY;\n    for", "reg32(SCB_VTOR) = 0x20000000; block.state = READY;\n    for"),
    "a pin written": ("block.state = READY;\n    for", "reg32(0x40010810) = 1U << 9; block.state = READY;\n    for"),
}
CHECKS = (refusals, good_writes, worn)


def defect(arguments):
    name, folder = arguments
    good = (WRITER / "flash_writer.cpp").read_text().replace('"../', '"')
    old, new = DEFECTS[name]
    need(good.count(old) == 1, f"no place for the defect: {name}")
    place = Path(folder) / f"defect-{list(DEFECTS).index(name)}"
    place.mkdir()
    (place / "defect.cpp").write_text(good.replace(old, new))
    try:
        image = build(place, place / "defect.cpp").read_bytes()
    except AssertionError as error:     # a check that is now unused stops the build, if it is only that
        need("unused" in str(error), error)
        raise AssertionError(f"{name}: the defect does not build")
    for check in CHECKS:
        try:
            check(image)
        except AssertionError as error:
            return f"ok  noticed: {name} ({str(error)[:70]})"
    raise AssertionError(f"not noticed: {name}")


def do(job):
    return job[0](*job[1:])


def program_tests(pool, folder):
    image = build(folder).read_bytes()
    for check in CHECKS:
        check(image)
        print(f"ok  {check.__name__.replace('_', ' ')}", flush=True)
    done = sum(pool.imap_unordered(do, [(cuts, image, range(i, 498, 12)) for i in range(1, 13)]))
    print(f"ok  power cut at each of {done} flash operations of a page", flush=True)
    for line in pool.imap(defect, [(name, str(folder)) for name in DEFECTS]):
        print(line, flush=True)


# ---- The pretended OpenOCD. FAKE names a folder with the flash, and the fault.

def fake():
    place = Path(os.environ["FAKE"])
    setup = json.loads((place / "setup").read_text())
    kind = setup.get("kind")
    log = open(place / "log", "a")
    commands = sys.argv[3::2]
    log.write("".join(c + "\n" for c in commands))
    log.flush()
    board = Board((place / "flash").read_bytes(), {int(k): v for k, v in setup.get("words", {}).items()}, setup.get("bad", ()), setup.get("dead", ()),
                  setup.get("cut"))
    state = dict(halted=False, running=False, powered=True, just_reset=0, answers=0)

    if setup.get("busy"):       # the program still works for a tool that lost its connection
        board.uc.mem_write(tool.BLOCK, struct.pack("<4I", tool.MAGIC, tool.VERSION, tool.HEAD.size + PAGE, tool.BUSY))

    def save():
        (place / "flash").write_bytes(board.content())
        (place / "record").write_text(json.dumps(dict(ops=board.ops, violations=board.violations, halted=state["halted"])))

    def leave():
        """The probe is gone. The MCU goes on alone."""
        if state["running"]:
            board.cut, board.cutting = None, False
            board.finish()
        save()
        os._exit(1)

    def run():
        if not state["running"]:
            return
        try:
            board.step()
        except PowerCut:
            if kind == "lost":
                leave()
            state.update(running=False, powered=kind != "power")
            board.cut, ram = None, bytes(board.uc.mem_read(0x20000000, 0x8000))
            board.reset(power_loss=kind == "power")
            if kind == "reset":
                board.uc.mem_write(0x20000000, ram)     # RAM outlives a reset, so the old words are still there

    def answer(c):
        if not state["powered"]:
            return "Failed to read memory"
        if c == "reset halt":
            board.reset()
            state.update(halted=kind != "no catch", running=False, just_reset=2)
        elif c == "reset run":
            state.update(halted=False, running=False)
        elif c == "reg pc":
            return f"pc (/32): 0x{board.r32(FLASH + 4) & ~1:08x}"
        elif c.startswith("resume"):
            board.uc.reg_write(UC_ARM_REG_PC, int(c.split()[1], 16) | 1)
            state.update(halted=False, running=True)
        elif c.startswith("write_memory"):
            at, words = int(c.split()[1], 16), [int(w, 16) for w in re.findall(r"0x[0-9a-f]+", c.split("{")[1])]
            state["answers"] += at == tool.DATA_AT
            if kind == "bad transfer" and at == tool.DATA_AT and state["answers"] == 2:
                words[7] ^= 4
            board.uc.mem_write(at, struct.pack(f"<{len(words)}I", *words))
        elif c.startswith("read_memory"):
            at, count = int(c.split()[1], 16), int(c.split()[3])
            if state["just_reset"] and at == 0xE000EDF0:
                state["just_reset"] -= 1
                return "Failed to read memory"
            if at == tool.BLOCK and setup.get("busy"):
                setup["busy"] -= 1
            elif at == tool.BLOCK and not state["running"]:
                board.w32(tool.BLOCK + 12, tool.READY)
            run()
            if not state["powered"]:
                return "Failed to read memory"
            if at == 0xE000EDF0:
                return hex(0x00030003 if state["halted"] else 0x00010001)
            return " ".join(map(hex, struct.unpack(f"<{count}I", board.uc.mem_read(at, 4 * count))))
        return ""

    server = socket.create_server(("127.0.0.1", int(commands[0].split()[1])))
    client, buffer, number = server.accept()[0], b"", 0
    while True:
        part = client.recv(65536)
        if not part:
            leave()
        buffer += part
        while b"\x1a" in buffer:
            command, buffer = buffer.split(b"\x1a", 1)
            command, number = command.decode(), number + 1
            log.write(command + "\n")
            log.flush()
            if number == setup.get("lost at"):
                leave()
            reply = answer(command)
            if command == "shutdown":
                save()
            client.sendall(reply.encode() + b"\x1a")
            if command == "shutdown":
                os._exit(0)


# ---- The tool

class Bench:
    def __init__(self, image, backup):
        self.place = tempfile.TemporaryDirectory()
        self.folder, self.image, self.backup = Path(self.place.name), image, backup
        (self.folder / "backup").write_bytes(backup)
        (self.folder / "openocd").write_text(f'#!/bin/sh\nexec "{sys.executable}" -B "{Path(__file__).resolve()}" --fake "$@"\n')
        (self.folder / "openocd").chmod(0o700)
        self.flash = backup

    def go(self, *arguments, backup=None, **setup):
        for name in ("log", "record"):
            (self.folder / name).unlink(missing_ok=True)
        (self.folder / "flash").write_bytes(self.flash)
        (self.folder / "setup").write_text(json.dumps(setup))
        if backup is not None:
            (self.folder / "backup").write_bytes(backup)
        with mock.patch.dict(os.environ, FAKE=str(self.folder)), contextlib.redirect_stdout(io.StringIO()) as out:
            code = tool.main([arguments[0], "--connect", str(self.folder / "backup"), *arguments[1:], "--openocd", str(self.folder / "openocd"), "--image", str(self.image)])
        (self.folder / "backup").write_bytes(self.backup)
        self.text, self.before, self.flash = out.getvalue(), self.flash, (self.folder / "flash").read_bytes()
        self.log = (self.folder / "log").read_text().splitlines() if (self.folder / "log").exists() else []
        record = json.loads((self.folder / "record").read_text()) if (self.folder / "record").exists() else dict(ops=[], violations=[])
        self.ops = record["ops"]
        need(not record["violations"], record["violations"][:3])
        for command in self.log:
            need(probe.allowed(command), command)
        touched = {a // PAGE * PAGE for _, a in self.ops}
        need(changed_pages(self.before, self.flash) <= touched, "a page changed without an operation")
        self.touched = touched
        return code


def damaged(backup, loader=False):
    """A flash with a few wrong pages, and its ready word."""
    flash = bytearray(backup)
    for i, page in enumerate((APP, 0x08010000, tool.unused_page(backup)[0], 0x0807E000) + ((FLASH, 0x08001000) if loader else ())):
        flash[page - FLASH:page - FLASH + PAGE] = some_page(20 + i)
    return bytes(flash)


def steps_to_cut(ops, modes=("before", "torn", "after")):
    """For each page write: its erase in every way, and its first, middle and last word."""
    starts = [i for i, (kind, _) in enumerate(ops) if kind == "erase"] + [len(ops)]
    for start, end in zip(starts, starts[1:]):
        yield from ((start + 1, mode) for mode in modes)
        yield from ((i + 1, "torn") for i in sorted({start + 1, (start + end) // 2, end - 1}) if start < i < end)


def safe(flash, backup, loader=False):
    """SIYI's loader starts the firmware only when all of it is there."""
    wrong = changed_pages(flash, backup)
    ready = struct.unpack_from("<I", flash, STATE - FLASH)[0] == tool.READY_WORD
    low = {p for p in wrong if p < APP}
    need(loader or not low, "the loader changed")
    need(not low or flash[:8] != backup[:8], "a broken loader can start")
    return not wrong or not ready


def cut_test_page(image, backup, kind, cut):
    bench, page = Bench(image, backup), tool.unused_page(backup)[0]
    code = bench.go("test-page", kind=kind, cut=cut)
    need(code == 3 and "restore" in bench.text and "reset run" not in bench.log, (kind, cut, code, bench.text[-400:]))
    need(bench.touched == {page}, bench.touched)
    if bench.flash != backup and cut[0] < 4:
        need(bench.go("test-page") == 1 and "Only the test page differs" in bench.text and not bench.ops, bench.text)
    need(bench.go("restore") == 0 and bench.flash == backup, bench.text)
    return 1


def cut_restore(image, backup, kind, cut, loader=False):
    bench, more = Bench(image, backup), ["--restore-loader"] if loader else []
    bench.flash = start = damaged(backup, loader)
    code = bench.go("restore", *more, kind=kind, cut=cut)
    need(code == 3 and "restore" in bench.text and "reset run" not in bench.log, (kind, cut, code, bench.text[-400:]))
    need(bench.touched <= changed_pages(start, backup) | {STATE}, bench.touched)
    need(bench.flash == start or cut[0] == 1 or safe(bench.flash, backup, loader), f"{kind} {cut}: half a firmware could start")
    need(bench.go("restore", *more) == 0 and bench.flash == backup, bench.text)
    return 1


def lost_at(image, backup, action, number):
    """The USB cable pulled at any command: a page in work is finished, and restore repairs the rest."""
    bench = Bench(image, backup)
    if action == "restore":
        bench.flash = damaged(backup)
    start = bench.flash
    code = bench.go(action, **{"lost at": number})
    need(code in (2, 3) and (code == 3 or bench.flash == start), (action, number, code, bench.text[-300:]))
    need(action == "test-page" or bench.flash == start or safe(bench.flash, backup), "half a firmware could start")
    need(bench.go("restore") == 0 and bench.flash == backup, bench.text)
    return 1


def operations(steps):
    """What the program does for these page writes. work() compares it with what it really did."""
    return [op for address, data in steps for op in [["erase", address]] + [["program", address + at] for at in range(PAGE - 4, -4, -4)
            if data[at:at + 4] != b"\xff" * 4]]


def test_page_steps(backup):
    page = tool.unused_page(backup)[0]
    return [(page, data) for data in (tool.BLANK, tool.pattern(page), tool.BLANK, backup[page - FLASH:page - FLASH + PAGE])]


def refusals_of_the_tool(image, backup):
    page, (first, last) = tool.unused_page(backup)
    need(not any(backup[page - FLASH - 2 * PAGE:page - FLASH + 3 * PAGE]) and first + 2 * PAGE <= page <= last - 3 * PAGE, "the test page")
    for raw in (struct.pack("<I", page + 12), struct.pack("<I", page - FLASH), struct.pack("<2H", 0xF6C0 | (page >> 16 & 0x7FF) >> 12, (page >> 16 & 0x700) << 4 | (page >> 16 & 0xFF))):
        for at in (0x5001, 0x5002):
            if at & 1 and raw[1] & 0xF0 == 0xF0:
                continue
            other = backup[:at] + raw + backup[at + len(raw):]
            need(tool.unused_page(other)[0] != page, f"a reference to the test page was not seen: {raw.hex()} at {at:#x}")
    bench = Bench(image, backup)
    for at in (0x10, 0x3900, 0x50000, 0x7D7FF, 0x7F800, 0x7FFFF):
        bench.flash = backup[:at] + bytes([backup[at] ^ 1]) + backup[at + 1:]
        need(bench.go("test-page") == 1 and not bench.ops and "reset run" in bench.log, (hex(at), bench.text))
    bench.flash = backup
    for name, code, words, setup in (("wrong chip", 2, "not the A8's MCU", dict(words={0xE0042000: 0x10036410})),
                                     ("protected", 2, "NEVER remove", dict(words={0x4002201C: 0x03FFFFFE})),
                                     ("no catch", 2, "did not stop", dict(kind="no catch")),
                                     ("unknown lock", 2, "lock bit", dict(words={CONTROL: 0}))):
        for action in ("test-page", "restore"):
            bench.flash = backup if action == "test-page" else damaged(backup)
            need(bench.go(action, **setup) == code and words in bench.text and not bench.ops and "not changed" in bench.text, (name, bench.text))

    for bad, why in ((backup[:-1], "bytes"), (b"\xff" * 0x80000, "no program starts"), (backup[0x3800:] + bytes(0x3800), "no program starts"),
                     (backup[:0x7F800] + b"\xff" * PAGE, "ready word")):
        for action in ("test-page", "restore"):
            need(bench.go(action, backup=bad) == 1 and why in bench.text and not bench.log, bench.text)
    (bench.folder / "backup.sha256").write_text("00" * 32 + "  backup\n")
    need(bench.go("restore") == 1 and "checksum file" in bench.text and not bench.log, bench.text)
    (bench.folder / "backup.sha256").unlink()
    bench.flash = start = damaged(backup, loader=True)
    need(bench.go("restore") == 1 and bench.flash == start and "--restore-loader" in bench.text, bench.text)
    for command in ("flash erase_sector 0 0 1", "flash write_image x", "program x", "stm32f1x mass_erase 0", "halt", "write_memory 0x40022010 32 {0x80}",
                    "write_memory 0x40022004 32 {0x45670123}", "write_memory 0x08061000 32 {0x0}", "read_memory 0x40022010 32 1", "mww 0x40022004 1",
                    "write_memory 0x1ffff800 32 {0x0}", "write_memory 0x20007ffc 32 {0x0 0x0}", "reset halt; halt"):
        need(not probe.allowed(command), command)
    with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()):
        need(tool.main(["restore", str(bench.folder / "backup"), "--json", "--image", str(image)]) == 0, "dry run")
    need(json.loads(out.getvalue()) == dict(action="restore", connected=False, exit_code=0), out.getvalue())


def work(image, backup):
    bench, page = Bench(image, backup), tool.unused_page(backup)[0]
    need(bench.go("test-page") == 0 and bench.flash == backup and bench.touched == {page}, bench.text)
    need(bench.ops == operations(test_page_steps(backup)) and "TEST PASSED" in bench.text, "its steps")
    need(bench.log.index("reset halt") < bench.log.index("reset run") and bench.log[-1] == "shutdown", "its end")
    need(bench.go("test-page", kind="bad transfer") == 0 and bench.flash == backup, bench.text)
    need(bench.go("test-page", busy=3) == 0 and bench.log[:bench.log.index("reset halt")].count(f"read_memory 0x{tool.BLOCK:08x} 32 4") == 4,
         "resets the MCU while the program writes a page")
    bench.flash = kept = backup[:0x7E010] + bytes(8) + backup[0x7E018:]        # other settings than in the backup stay
    need(bench.go("test-page") == 0 and bench.flash == kept, bench.text)

    bench.flash = damaged(backup)
    need(bench.go("restore") == 0 and bench.flash == backup and "RESTORED" in bench.text and "reset run" in bench.log, bench.text)
    need(bench.ops[0] == ["erase", STATE] and bench.ops[-1] == ["program", STATE], "the ready word is not first and last")
    need(bench.ops == operations(tool.plan(damaged(backup), backup, False)), "its steps")
    need(bench.go("restore") == 0 and not bench.ops, "writes although nothing differs")
    bench.flash = damaged(backup, loader=True)
    need(bench.go("restore", "--restore-loader") == 0 and bench.flash == backup, bench.text)
    need(bench.ops == operations(tool.plan(damaged(backup, True), backup, True)), "its steps")

    bench.flash = backup
    for setup in (dict(bad=[page + 8]), dict(dead=[page])):
        need(bench.go("test-page", **setup) == 3 and "worn" in bench.text and bench.touched == {page}, bench.text)
        bench.flash = backup
    bench.flash = damaged(backup)
    need(bench.go("restore", bad=[0x08010008]) == 3 and "0x8010008" in bench.text and safe(bench.flash, backup), bench.text)
    need(bench.go("restore") == 0 and bench.flash == backup, bench.text)

    # Ctrl-C while a page is written
    write = tool.Session.write
    for action, number in (("test-page", 1), ("test-page", 3), ("restore", 1), ("restore", 3)):
        count = []

        def interrupted(self, *arguments):
            count.append(1)
            if len(count) == number:
                os.kill(os.getpid(), signal.SIGINT)
            write(self, *arguments)
        bench.flash = backup if action == "test-page" else damaged(backup)
        with mock.patch.object(tool.Session, "write", interrupted):
            need(bench.go(action) == 3 and "Stopped by you" in bench.text, bench.text)
        need(bench.flash == backup if action == "test-page" else len(count) == number and safe(bench.flash, backup), f"Ctrl-C in {action}")
        need(bench.go("restore") == 0 and bench.flash == backup, bench.text)


def cut_jobs(image, backup):
    page_ops = operations(test_page_steps(backup))
    restore_ops, loader_ops = (operations(tool.plan(damaged(backup, loader), backup, loader)) for loader in (False, True))
    for cut in steps_to_cut(page_ops):
        yield cut_test_page, image, backup, "power", cut
    for cut in steps_to_cut(restore_ops):
        yield cut_restore, image, backup, "power", cut
    for cut in steps_to_cut(loader_ops, ("torn",)):
        yield cut_restore, image, backup, "power", cut, True
    for cut in list(steps_to_cut(page_ops, ("torn",)))[::2]:
        yield cut_test_page, image, backup, "reset", cut
    for kind in ("reset", "lost"):
        for cut in list(steps_to_cut(restore_ops, ("torn",)))[::3]:
            yield cut_restore, image, backup, kind, cut
    for action, numbers in (("test-page", (13, 20, 300, 545, 552, 560, 575, 590)), ("restore", (21, 400, 550, 560, 570, 580, 620))):
        for number in numbers:
            yield lost_at, image, backup, action, number


def main(action, part="1of1"):
    with tempfile.TemporaryDirectory() as name, Pool(int(os.environ.get("A8_JOBS", "3"))) as pool:
        if action == "program":
            return program_tests(pool, Path(name))
        backup, image = Path(os.environ.get("A8_DUMP") or os.environ["A8_MCU_IMAGE"]).read_bytes(), build(Path(name))
        if action == "cuts":
            number, parts = map(int, part.split("of"))
            jobs = list(cut_jobs(image, backup))[number - 1::parts]
            print(f"ok  {sum(pool.imap_unordered(do, jobs))} cuts of power, resets and lost connections, each then repaired by restore")
        else:
            dict(refusals=refusals_of_the_tool, work=work)[action](image, backup)
            print(f"ok  {action}")


if __name__ == "__main__":
    fake() if sys.argv[1] == "--fake" else main(*sys.argv[1:])
