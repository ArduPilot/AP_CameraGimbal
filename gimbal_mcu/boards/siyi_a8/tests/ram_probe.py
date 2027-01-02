"""The RAM sensor test, run as built from RAM in the board model. Says what the code does, not the board."""
import os
import re
import subprocess
import sys
import tempfile
from multiprocessing import Pool
from pathlib import Path

from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_MSP, UC_ARM_REG_PC

from machine import ARM, GPIO, SPI, TICK, Machine, symbols

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "gimbal_mcu/tools"))
import a8_ram_probe as tool  # noqa: E402

PROBE = ROOT / "gimbal_mcu/boards/siyi_a8/ram_probe"
# Every register the program may write. GPIO has its own rules below. What is missing here fails the test:
# timers, all of GPIOA, flash, option bytes, watchdogs, backup, power, bit-band, and the address of the
# interrupt table: on the real MCU that write from RAM caused an MMU reset.
WRITABLE = {0x40021000, 0x40021004, 0x40021014, 0x40021018, 0x4002101C, 0x4002102C,     # clocks
            0x40010004,                                                                 # debug pin mapping
            0x40003800, 0x40003804, 0x4000380C,                                         # SPI2
            0x40020004, *range(0x40020044, 0x40020054, 4), *range(0x40020058, 0x40020068, 4),    # its DMA
            *(bank + r for bank in (0x40020800, 0x40020C00) for r in (0, 4, 8, 0x0C, 0x10, 0x2C, 0x34)),
            0xE000E010, 0xE000E014, 0xE000E018, 0xE000E100, 0xE000E200, 0xE000E280, 0xE000E40E,     # tick, interrupts
            0xE000ED04, 0xE000ED0C, 0xE000ED20, 0xE000ED88}
OWN_PINS = {"B": (2, 3, 4, 5, 13, 15), "C": (10,)}
OUTPUTS = {"B": 0x0038, "C": 0x0400}
# Address constants that must not be in the program: TIM2 to TIM7, watchdogs, backup, power, GPIOA,
# TIM1 and TIM8, flash controller, flash, option bytes, bit-band.
FORBIDDEN = ((0x40000000, 0x40001800), (0x40002C00, 0x40003400), (0x40006C00, 0x40007400), (0x40010800, 0x40010C00),
             (0x40012C00, 0x40013800), (0x40022000, 0x40022400), (0x08000000, 0x08080000), (0x1FFF0000, 0x20000000),
             (0x42000000, 0x44000000))
# Two clock settings and the motion sensor's setup values, which are numbers and not addresses.
NUMBERS = {0x08052500, 0x08052502, 0x420F0080}
SPLIT_BASE = 0x40003000     # the compiler reaches SPI2 at 0x40003800 from here. Below 0x400 is the watchdog
FORBIDDEN_NAMES = re.compile("motor|heater|flash|watchdog|commut|pwm|usb|uart|loader", re.I)


def need(good, why):
    if not good:
        raise AssertionError(why)


def build(folder, source=None):
    made = subprocess.run(["make", "-f", str(PROBE / "build.mk"), f"OUT={folder}", f"ARM_PREFIX={ARM}",
                           *([f"PROBE={source}"] if source else [])], cwd=ROOT, capture_output=True, text=True)
    need(made.returncode == 0, made.stderr[-2000:])
    return folder / "ram_probe.elf", tool.read_image(folder / "ram_probe.bin")


def elf_problems(elf):
    """Names and address constants of hardware that this program must not know."""
    names = subprocess.run([ARM + "nm", "-C", str(elf)], capture_output=True, text=True, check=True).stdout
    found = [line for line in names.splitlines() if FORBIDDEN_NAMES.search(line)]
    code = subprocess.run([ARM + "objdump", "-d", "--no-show-raw-insn", str(elf)], capture_output=True, text=True, check=True).stdout
    values, held = [], {}     # held: the constant in a register, followed down the listing of one function
    literals = {match[1]: int(match[2], 16) for match in re.finditer(r"^\s*([0-9a-f]+):\s+\.word\s+0x([0-9a-f]{8})", code, re.M)}
    for line in code.splitlines():
        text = line.split(";")[0]
        if line.endswith(">:"):
            held.clear()
        for base, offset in re.findall(r"\[(\w+)(?:, #(-?\d+))?\]", text):
            if base in held:
                values.append((held[base] + int(offset or 0), line))
        filled = re.search(r"\t(?!str|cmp|cmn|tst|b|cb|push|vstr)\w+(?:\.w)?\s+(\w+), (.*)", text)
        read = filled[2] if filled else text
        for base in [r for r, v in held.items() if v == SPLIT_BASE]:
            if len(re.findall(rf"\b{base}\b", read)) != len(re.findall(rf"\[{base}, #\d+\]", read)):
                values.append((SPLIT_BASE, line))      # used for more than one register of a known offset
        if not filled:
            continue
        target, value = filled[1], None
        if match := re.search(r"\[pc, .*\((\w+) <", line):
            value = literals.get(match[1])
        elif match := re.match(r"#(\d+)\s*$", read):
            value = int(match[1]) << 16 | held.get(target, 0) if "\tmovt" in text else int(match[1])
        elif match := re.match(r"(\w+), #(\d+)\s*$", read):
            value = held[match[1]] + int(match[2]) if "\tadd" in text and match[1] in held else None
        held.pop(target, None)
        if value is not None:
            held[target] = value
            if value != SPLIT_BASE:
                values.append((value, line))
    values += [(v, f"{a}: {v:#x}") for a, v in literals.items() if v != SPLIT_BASE]
    return found + [line.strip() for v, line in values if v not in NUMBERS and any(a <= v < b for a, b in FORBIDDEN)]


class Probe(Machine):
    """The model after a reset in which no other code has run. The flash is not readable."""
    def __init__(self, elf, image, **faults):
        names = symbols(elf)
        names.update({n: names[n] & ~1 for n in ("delay_us", "probe_pause")})
        super().__init__(bytes(0x80000), names)
        self.problems, self.written = [], set()
        for name, value in faults.items():
            setattr(self, name, value)
        self.reset(power_loss=True)
        self.watchdog_at = 1e15     # none runs after a reset by the wire, and the program starts none
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._watch, begin=0, end=0x1FFFFFFF)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._watch, begin=0x20008000 + 0x4000, end=0xFFFFFFFF)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._clear_pending, begin=0xE000E280, end=0xE000ED04)
        for kind in (UC_HOOK_MEM_READ, UC_HOOK_CODE):
            self.uc.hook_add(kind, lambda *_: self.problems.append("uses the flash"), begin=0x08000000, end=0x0807FFFF)
        self.uc.mem_write(tool.RAM, image)
        self.uc.reg_write(UC_ARM_REG_MSP, 0x20001000)       # whatever SIYI's vector says
        self.uc.reg_write(UC_ARM_REG_PC, tool.entry(image) | 1)

    def _wfi(self):
        self._wfi_cache = [self.names["probe_pause"]]
        return self._wfi_cache

    def _watch(self, u, access, a, size, value, _):
        value &= (1 << 8 * size) - 1
        self.written.add(a)
        port, offset = next(((p, a - base) for p, base in GPIO.items() if base <= a < base + 0x400), (None, 0))
        if port in OWN_PINS and offset in (0, 4):
            foreign = [n for n in range(2 * offset, 2 * offset + 8) if n not in OWN_PINS[port] and value >> 4 * (n % 8) & 15 != 4]
            good = not foreign
        elif port in OWN_PINS and offset == 0x10:
            good = not (value | value >> 16) & 0xFFFF & ~OUTPUTS[port]
        else:
            good = a in WRITABLE and port is None
        good = good and not (a == 0x4002101C and value & 0x1800003F)    # clocks of TIM2 to TIM7, backup and power
        good = good and not (a == 0x40021018 and value & 0x2800)        # of TIM1 and TIM8
        good = good and not (a == 0xE000ED0C and value & 7)             # a reset
        good = good and not (a == 0xE000ED04 and value != 1 << 25)      # only clears the tick
        good = good and not (a == 0x40010004 and value != 0x02000000)   # SWD stays on
        if not good:
            self.problems.append(f"write {value:#x} to {a:#x} at {u.reg_read(UC_ARM_REG_PC):#x}")

    # The program polls what is pending, with the interrupts masked.
    def _read(self, u, access, a, size, value, _):
        super()._read(u, access, a, size, value, _)
        if a == 0xE000E200:
            self.w32(a, (SPI in self.pending) << 14)

    def _clear_pending(self, u, access, a, size, value, _):
        if a == 0xE000ED04 and value & 1 << 25:
            self.pending.discard(TICK)
        elif a == 0xE000E280 and value & 1 << 14:
            self.pending.discard(SPI)
            if self.dma_done:
                self.pending.add(SPI)   # the channel still asks

    def _enter(self, number):
        self.problems.append(f"interrupt or fault {number} at {self.uc.reg_read(UC_ARM_REG_PC):#x}")
        super()._enter(number)

    def state(self):
        return self.r32(tool.BLOCK + 12)

    def finish(self, seconds=20):
        self.run(seconds, until=lambda m: m.state() == tool.DONE or m.problems)
        need(not self.problems and not self.violations, (self.problems[:3], self.violations[:3]))
        need(self.reset_cause is None, f"reset: {self.reset_cause}")
        need(self.motors() == "released" and self.pin("A", 9) == (4, 0) and self.pin("B", 6) == (4, 0), "a motor or heater pin moved")
        result = tool.decode(bytes(self.uc.mem_read(tool.BLOCK, tool.BLOCK_SIZE)))
        return result, {name for name, _, good, _ in tool.judge(result) if not good}


class Silent(int):
    """An encoder that leaves the data line high."""
    def __lshift__(self, _):
        return 0xFFFF


def one_silent(i):
    encoders = [1000, 1200, 1400]
    encoders[i] = Silent(0)
    registers = [[(37 * r + 11 * e + 5) & 0xFF for r in range(32)] for e in range(3)]
    registers[i] = [0xFF] * 32
    return dict(encoders=encoders, encoder_registers=registers)


NO_MOTION = {"motion sensor", "motion readings"}
ENCODERS = {f"{j} encoder" for j in tool.JOINTS}
REGISTERS = {f"{j} registers" for j in tool.JOINTS}
# A missing motion sensor also costs the encoder angles: the driver trusts no round without its identity.
CASES = {"normal": ({}, set()),
         "no motion sensor": (dict(imu={}), NO_MOTION | {"sensor bus"} | ENCODERS),
         "motion sensor repeats itself": (dict(imu_noise=False), {"motion readings"}),
         **{f"no {j} encoder": (one_silent(i), {f"{j} encoder", f"{j} registers"}) for i, j in enumerate(tool.JOINTS)},
         "no encoder": (dict(encoders=[]), ENCODERS | REGISTERS),
         "bus transfers hang": (dict(spi_hang=True), {"sensor bus", "motion readings"} | ENCODERS),
         "no supply reading": (dict(adc_hang=True), {"supply"}),
         "no crystal": (dict(crystal=False), {"crystal", "supply"})}
DEFECTS = {"PA9": "reg32(0x40010810) = 1U << 9;", "motor timer": "reg16(0x40000034) = 0;", "heater": "reg32(0x40000834) = 0;",
           "flash key": "reg32(0x40022004) = 0x45670123;", "watchdog": "reg32(0x40003000) = 0xCCCC;",
           "backup": "reg32(0x40006C04) = 1;", "interrupt table": "reg32(0xE000ED08) = 0x20000000;"}


def one_case(arguments):
    name, elf, image = arguments
    faults, expected = CASES[name]
    machine = Probe(elf, image, **faults)
    result, bad = machine.finish()
    need(result["state"] == tool.DONE and bad == expected, f"{name}: {bad} instead of {expected}")
    end = result["sample"][-1]["time_us"] / 1e6     # the model jumps ahead once the program idles
    machine.time = 20e6
    machine.written.clear()
    machine.run(3)
    need(not machine.written and machine.state() == tool.DONE, f"{name}: active after its end")
    if name == "normal":
        sample = result["sample"][-1]
        need(list(sample["encoder"]) == [1000, 1200, 1400] and abs(sample["temperature_degc"] - 30) < 1, sample)
        need(result["encoder_registers"]["roll"][3] == (37 * 3 + 11 + 5) & 0xFF, "encoder registers")
        need(0.5 < end < 12 and result["rounds_started"] == 1000, f"took {end} s")
    return f"ok  {name}: ended after {end:.1f} s, reported {sorted(bad) or 'no problem'}"


def main():
    with tempfile.TemporaryDirectory() as folder:
        folder = Path(folder)
        elf, image = build(folder / "good")
        need(not elf_problems(elf), elf_problems(elf))
        print("ok  the ELF names no motor, heater, flash or watchdog hardware")
        with Pool(int(os.environ.get("A8_JOBS", "3"))) as pool:
            for line in pool.imap(one_case, [(name, elf, image) for name in CASES]):
                print(line, flush=True)
        good = (PROBE / "ram_probe.cpp").read_text().replace('"../', '"')
        place = "block.heartbeat = block.heartbeat + 1;"
        for name, statement in DEFECTS.items():
            source = folder / "defect.cpp"
            need(good.count(place) == 1, "no place for the defect")
            source.write_text(good.replace(place, place + statement))
            elf, image = build(folder / name.replace(" ", "-"), source)
            need(elf_problems(elf) or name == "interrupt table", f"{name}: not seen in the ELF")
            machine = Probe(elf, image)
            machine.run(2, until=lambda m: m.problems)
            need(machine.problems, f"{name}: write not seen")
        print(f"ok  both checks notice each of {len(DEFECTS)} forbidden writes")


if __name__ == "__main__":
    main()
