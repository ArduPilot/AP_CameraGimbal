"""Systematic mutation test: break one thing in the C++ source and see whether a host test notices.

python3 -B -m gimbal_mcu.tests.mutate [FILE ...] [--shard I/N] [--per-file N] [--seed S] [--json OUT]

FILE is relative to gimbal_mcu/, by default core/, protocols/,
hal/actuator_group.cpp. The same seed gives the same mutants.
Each result has one verdict:
  noticed    a test failed
  timeout    a test ran ten times longer than normal, which counts as noticed
  no-build   the mutant does not compile, so it says nothing about the tests
  same-code  the compiler produces the same program, so the mutant cannot matter
  survived   no test noticed
Exit status 0 means that the run finished, 2 that the unchanged source fails a test.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
import json
import os
from pathlib import Path
import queue
import random
import re
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from gimbal_mcu.sim import mujoco_build  # noqa: E402
BOARD = {"min": "sim_a8", "servo": "sim_two_axis", "voltage": "sim_a8_voltage"}
ALGORITHM = {"min": "pid_min", "servo": "servo_min", "voltage": "pid_voltage"}
CONTROLLER = ("controller", "profile", "trajectory", "monitor")
STABILISER = ("kinematics", "imu", "estimator", "sensor_guard", "vehicle_aid", "stabiliser", "pointing")
AXES = ("ROLL", "PITCH", "YAW")

# ---- Mutants

NUMBER = re.compile(r"(?<![\w.])(0x[0-9a-fA-F]+|\d+\.\d+(?:e[-+]?\d+)?f?|\d+)([uUlL]*)(?![\w.'])")
COMPARISON = {"<": ("<=", ">"), "<=": ("<", ">"), ">": (">=", "<"), ">=": (">", "<"), "==": ("!=",), "!=": ("==",)}
DECLARATION = re.compile(r"\s*(return|const|constexpr|static|using|typedef|extern|struct|class|enum|union|friend|template|case|"
                         r"break|goto|(?:unsigned |signed )?(?:float|double|bool|char|int|auto|u?int\d+_t|size_t)\b)")


def blank(text):
    """Comments and literals replaced by spaces, so that positions stay the same."""
    pattern = r"//[^\n]*|/\*.*?\*/|\"(?:\\.|[^\"\\\n])*\"|'(?:\\.|[^'\\\n])+'"
    return re.sub(pattern, lambda m: re.sub(r"[^\n]", " ", m[0]), text, flags=re.S)


def arguments(code, start):
    """Spans of the arguments of a call whose text begins after the parenthesis at start, or none."""
    depth, spans, begin = 0, [], start
    for i in range(start, len(code)):
        if code[i] in "([{":
            depth += 1
        elif code[i] in ")]}":
            if not depth:
                return [*spans, (begin, i)] if spans else []
            depth -= 1
        elif code[i] == "," and not depth:
            spans.append((begin, i))
            begin = i + 1
    return []


def operand(code, start):
    """End of the operand of a logical or bitwise operator that begins at start."""
    depth = 0
    for i in range(start, len(code)):
        if code[i] in "([{":
            depth += 1
        elif code[i] in ")]}":
            if not depth:
                return i
            depth -= 1
        elif not depth and (code[i] in ";,?|" or code.startswith("&&", i) or code.startswith(" :", i)):
            return i - (code[i - 1] == " ")
    return len(code)


def before(code, end):
    """Start of the operand that ends at end."""
    depth = 0
    for i in range(end - 1, -1, -1):
        if code[i] in ")]}":
            depth += 1
        elif code[i] in "([{":
            if not depth:
                return i + 1
            depth -= 1
        elif not depth and (code[i] in ";,?|" or code.startswith("&&", i) or code.startswith("= ", i) or code.startswith(": ", i)
                            or code.startswith("return ", i)):
            skip = 7 if code[i] == "r" else 2
            return i + skip + (code[i:i + 2] in ("||", "&&"))
    return len(code) - len(code.lstrip())


def edits(code):
    """(start, end, new text, operator) for one line of code."""
    def each(pattern):
        return re.finditer(pattern, code)
    for m in each(r" (<=|>=|==|!=|<|>) "):
        for new in COMPARISON[m[1]]:
            yield *m.span(1), new, "comparison"
    for m in each(r" ([-+*/]) "):
        yield *m.span(1), {"-": "+", "+": "-", "*": "/", "/": "*"}[m[1]], "sign" if m[1] in "+-" else "units"
    for m in each(r" ([-+*/])= "):
        yield *m.span(1), {"-": "+", "+": "-", "*": "/", "/": "*"}[m[1]], "sign"
    for m in each(r"(?:(?<=[(\[{])|(?<=return )|(?<=[=,?:<>*/] ))-(?=[\w(])"):
        yield *m.span(), "", "sign"
    for m in each(r"\s(&&|\|\|)\s"):
        yield *m.span(1), "||" if m[1] == "&&" else "&&", "condition"
    # One operand has no say: a missing check, or a lost flag.
    for m in each(r" (&&|\|\||\|) "):
        begin, end = before(code, m.start()), operand(code, m.end())
        neutral = {"&&": "true", "||": "false", "|": "0"}[m[1]]
        yield m.end(), end, neutral, "operand"
        if code[begin:m.start()].strip():
            yield begin, m.start(), neutral, "operand"
            if m[1] == "|":
                yield begin, end, f"({code[begin:m.start()]} ? {code[begin:m.start()]} : {code[m.end():end]})", "operand"
    # One axis or element is wrong while the others are right.
    for m in each(r"\[i\] = ([^;{}]+);"):
        for axis in range(3):
            yield *m.span(1), f"(i == {axis} ? -({m[1]}) : ({m[1]}))", "one axis"
            yield *m.span(1), f"(i == {axis} ? 0 : ({m[1]}))", "one axis"
    for m in each(r"\bput_\w+\("):
        spans = arguments(code, m.end())
        if spans:
            a, b = spans[-1][0] + 1, spans[-1][1]
            yield a, b, "0", "field"
            if re.search(r"\bi\b", code[m.end():b]):
                for element in range(4):
                    yield a, b, f"(i == {element} ? 0 : ({code[a:b]}))", "field"
    # The wrong bytes of a message, and a number that no longer wraps.
    for m in each(r"(?<=[(, ])(payload|data|out|body)(?=[,)])|\bField::[A-Z]\w+"):
        yield *m.span(), f"{m[0]} + 4", "field"
    narrow = r"\bu?int(8|16|32)_t\b(?=[ >]\s*\(?\w* ?=?)"
    if " = " in code and re.search(narrow, code):
        yield 0, len(code), re.sub(narrow, "int64_t", code), "width"
    for m in each(r"!(?=[\w(])"):
        yield *m.span(), "", "condition"
    for m in each(r"\b(true|false)\b"):
        yield *m.span(1), "false" if m[1] == "true" else "true", "condition"
    for m in each(r"\b(?:if|while) \("):
        depth, end = 1, m.end()
        while end < len(code) and depth:
            depth += {"(": 1, ")": -1}.get(code[end], 0)
            end += 1
        if not depth:
            yield m.end(), end - 1, f"!({code[m.end():end - 1]})", "condition"
    for m in NUMBER.finditer(code):
        text, suffix = m[1], m[2]
        real = "." in text
        value = float(text.rstrip("f")) if real else int(text, 0)
        for new in ((0.0, value * 2, value + 1, value - 1) if real else (0, value * 2, value + 1, value - 1)):
            if new != value and (real or new >= 0):
                yield *m.span(), (f"{new!r}f" if real else f"{new}") + suffix, "constant"
        if real and value in (1.0e-3, 1.0e-6) or not real and value and value % 1000 == 0:
            yield *m.span(), (f"{value * 1000!r}f" if real else f"{value // 1000}") + suffix, "units"
        if not real and value >= 1000 and value % 100 == 0:
            yield *m.span(), f"{value // 100}{suffix}", "units"
    for m in each(r"\b(ROLL|PITCH|YAW)\b"):
        yield *m.span(1), AXES[(AXES.index(m[1]) + 1) % 3], "axis"
    for m in each(r"\.([xyz])\b(?!\()"):
        yield *m.span(1), "xyz"["xyz".index(m[1]) - 2], "axis"
    for m in each(r"\b(roll|pitch|yaw)(?=_\w+\b|\b)"):
        yield *m.span(1), {"roll": "pitch", "pitch": "yaw", "yaw": "roll"}[m[1]], "axis"
    for m in each(r"\b(\w*(?:_from_)\w+)\("):
        yield *m.span(1), "", "units"
    for m in each(r"\b(?!if\b|for\b|while\b|switch\b|return\b|sizeof\b)\w+\("):
        spans = arguments(code, m.end())
        for (a, b), (c, d) in zip(spans, spans[1:]):
            if code[a:b].strip() != code[c:d].strip():
                yield a, d, f"{code[c:d].strip()}, {code[a:b].strip()}", "arguments"
    if re.fullmatch(r"\s+[^{}]*;\s*", code) and not DECLARATION.match(code) and not re.match(r"\s+\w+(::\w+)* [*&]?\w+( =.*|\[.*|\{.*)?;", code) \
            and code.count("(") == code.count(")"):
        yield len(code) - len(code.lstrip()), len(code.rstrip()), ";", "statement"
    m = re.fullmatch(r"(\s+return )(.+);\s*", code)
    if m and m[2] not in ("true", "false", "{}"):
        yield m.end(1), m.end(2), "{}", "early return"


def mutants(name, source, seed, limit):
    """All mutants of one file, or a seeded choice of them."""
    found, code = [], blank(source)
    lines = code.split("\n")
    original = source.split("\n")
    continued = False
    for i, line in enumerate(lines):
        skip = continued or line.lstrip().startswith(("#", "static_assert", "namespace", "using ", "template"))
        continued = line.lstrip().startswith("#") and line.endswith("\\") or continued and line.endswith("\\")
        if skip:
            continue
        for start, end, new, operator in edits(line):
            found.append({"file": name, "line": i + 1, "operator": operator, "old": original[i],
                          "new": original[i][:start] + new + original[i][end:]})
        if re.fullmatch(r"(?:\w[\w:]* )?\w+(::~?\w+)+\(.*\)( const)?|(?:static |inline )*void \w+\(.*\)", line) and i + 1 < len(lines) and lines[i + 1] == "{":
            found.append({"file": name, "line": i + 2, "operator": "early return", "old": "{", "new": "{ return" + (";" if "void " in line else " {};")})
    unique = list({(m["line"], m["new"]): m for m in found}.values())
    if limit and len(unique) > limit:
        unique = random.Random(f"{seed}:{name}").sample(unique, limit)
    for m in unique:
        m["id"] = f"{m['file']}:{m['line']}:{' '.join(m['new'].split())}"
    return sorted(unique, key=lambda m: (m["line"], m["new"]))


# ---- Programs

class Program:
    def __init__(self, name, algorithm, sources, runs=((),), options=(), shared=False):
        self.name, self.runs, self.shared = name, [tuple(map(str, run)) for run in runs], shared
        self.flags = (f"-DGIMBAL_ALGORITHM_{ALGORITHM[algorithm].upper()}", *options, *(("-fPIC",) if shared else ()))
        self.sources = [str(source) for source in sources]
        self.runnable = None


def programs(tree):
    """Every host test, quickest first. Each links the real firmware sources."""
    def core(algorithm, *units):
        return [*(f"core/{unit}.cpp" for unit in (*CONTROLLER, ALGORITHM[algorithm], *units)), f"boards/{BOARD[algorithm]}/profile.cpp"]
    links = [f"protocols/{path.name}" for path in sorted((tree / "gimbal_mcu/protocols").glob("*.cpp"))]
    hal, plant = "hal/actuator_group.cpp", "sim/gimbal_plant.cpp"
    spec = (ROOT / "gimbal_mcu/tests/run_stabiliser.py").read_text()
    def listed(name):
        text = re.search(rf"^{name} = (\(.*?\))$", spec, re.M | re.S)[1]
        return eval(text, {})  # a tuple of names in our own source
    out = [Program("test_core", "min", [*core("min"), hal, "tests/test_core.cpp"])]
    out += [Program(f"test_profiles-{a}", a, [*core(a), "tests/test_profiles.cpp"]) for a in BOARD]
    out += [Program(f"findings-{a}", a, [*core(a), hal, "tests/review/test_findings.cpp"]) for a in BOARD]
    full = core("min", *STABILISER)
    for name in ("test_protocol_adapter", "test_protocols", "review_links"):
        out.append(Program(name, "min", [*full, *links, f"tests/{name}.cpp"]))
    out.append(Program("test_stabiliser", "voltage", [*(f"core/{u}.cpp" for u in STABILISER[:-1]), plant, "tests/test_stabiliser.cpp"],
                       [(case,) for case in listed("CASES")]))
    chain = core("voltage", *STABILISER)
    out.append(Program("test_pointing", "voltage", [*chain, *links, plant, "tests/test_pointing.cpp"], [(case,) for case in listed("POINTING_CASES")]))
    for folder, name in (("review", "REVIEW"), ("review2", "REVIEW2")):
        runs = {}
        for program in listed(name):
            # The long sweeps are cut short. They are random, so a part of them has the same power per minute.
            program = {"estimator_cases": "estimator_cases short", "envelope 1 60": "envelope 1 8", "envelope 400 30 i": "envelope 400 4 i"}.get(program, program)
            runs.setdefault(program.split()[0], []).append(program.split()[1:])
        for stem, options in runs.items():
            units = core("min") if stem == "healthy_start" else chain
            out.append(Program(f"{folder}/{stem}", "min" if stem == "healthy_start" else "voltage", [*units, f"{folder}/{stem}.cpp"], options))
    out.append(Program("fuzz_protocols", "min", [*full, *links, "tests/fuzz_protocols.cpp"], [(1, 20000)]))
    out += [Program(f"fuzz-{a}", a, [*core(a), hal, "tests/review/fuzz.cpp"], [(0, 300)]) for a in BOARD]
    for a, modules in (("min", ("test_closed_loop", "test_protection")), ("voltage", ("test_protection",))):
        out.append(Program(f"controller-{a}.so", a, [*core(a), "sim/controller_abi.cpp"], [(module,) for module in modules], shared=True))
    return out


class Failure(Exception):
    pass


class Builder:
    """Compiles the programs in one copy of the tree. Mutants reuse the objects of the unchanged tree."""
    def __init__(self, tree, out, base=None):
        self.tree, self.out, self.base = tree, out, base
        self.objects, self.depends = (base.objects, base.depends) if base else ({}, {})
        out.mkdir(parents=True, exist_ok=True)

    def compile(self, program, source, out):
        target = out / (re.sub(r"\W", "_", source + "".join(program.flags)) + ".o")
        language = ["g++", "-std=gnu++17", "-fno-exceptions", "-fno-rtti", "-fno-math-errno"]
        done = subprocess.run([*language, "-O2", "-w", "-MMD", *program.flags, *(mujoco_build.flags()[:2] if source.startswith("sim/gimbal_plant") else []), "-Iinclude", "-c", f"gimbal_mcu/{source}", "-o", target],
                              cwd=self.tree, capture_output=True, text=True)
        if done.returncode:
            raise Failure(done.stderr[:2000])
        return target

    def link(self, program, objects, out):
        target = out / program.name.replace("/", "-")
        done = subprocess.run(["g++", "-O2", *(["-shared"] if program.shared else []), *objects, *(mujoco_build.flags() if "sim/gimbal_plant.cpp" in program.sources else []),
                               "-lm", "-o", target], capture_output=True, text=True)
        if done.returncode:
            raise Failure(done.stderr[:2000])
        return target

    def prepare(self, program):
        for source in program.sources:
            key = source, program.flags
            if key not in self.objects:
                target = self.objects[key] = self.compile(program, source, self.out)
                text = target.with_suffix(".d").read_text().split(":", 1)[1].replace("\\\n", " ")
                self.depends[key] = {os.path.normpath(path) for path in text.split()}
        program.runnable = self.link(program, [self.objects[s, program.flags] for s in program.sources], self.out)

    def affected(self, program, name):
        return [s for s in program.sources if os.path.normpath(f"gimbal_mcu/{name}") in self.depends[s, program.flags]]


def run(program, target, arguments, tree, scratch, limit_s):
    """(None, output) when the test passes, else the reason."""
    command, env = [target, *arguments], {k: v for k, v in os.environ.items() if not k.startswith("GIMBAL_")}
    if program.shared:
        evidence = scratch / "evidence"
        evidence.mkdir(exist_ok=True)
        command = [sys.executable, "-B", "-m", f"gimbal_mcu.tests.{arguments[0]}"]
        env.update(GIMBAL_CONTROLLER_LIB=str(target), GIMBAL_EVIDENCE_DIR=str(evidence))
    try:
        done = subprocess.run(command, cwd=tree, env=env, capture_output=True, text=True, errors="replace", timeout=limit_s)
    except subprocess.TimeoutExpired:
        return "timeout", ""
    failed = done.returncode or re.search(r'"status": ?"fail"|^FAIL', done.stdout, re.M)
    return ("noticed" if failed else None), done.stdout + done.stderr[-1500:]


def decisions(output):
    return [line for line in output.splitlines() if line.startswith('{"decision"')]


def judge(mutant, suite, builder, limits):
    """Runs the programs that contain the mutated file until one notices."""
    path = builder.tree / "gimbal_mcu" / mutant["file"]
    text = path.read_text()
    lines = text.split("\n")
    if lines[mutant["line"] - 1] != mutant["old"]:
        raise RuntimeError(f"{mutant['id']} does not apply")
    lines[mutant["line"] - 1] = mutant["new"]
    path.write_text("\n".join(lines))
    shutil.rmtree(builder.out, ignore_errors=True)
    builder.out.mkdir()
    fresh, changed, traces = {}, False, {}
    try:
        for program in suite:
            if not program.runs:
                continue
            stale = builder.affected(program, mutant["file"])
            if not stale:
                continue
            try:
                for source in stale:
                    if (source, program.flags) not in fresh:
                        fresh[source, program.flags] = builder.compile(program, source, builder.out)
                if all(fresh[s, program.flags].read_bytes() == builder.objects[s, program.flags].read_bytes() for s in stale):
                    continue
                changed = True
                objects = [fresh.get((s, program.flags), builder.objects[s, program.flags]) for s in program.sources]
                target = builder.link(program, objects, builder.out)
            except Failure as problem:
                return "no-build", str(problem).split("\n")[0][:200]
            for arguments in program.runs:
                verdict, output = run(program, target, arguments, builder.tree, builder.out, limits[program.name, arguments])
                if verdict:
                    return verdict, " ".join([program.name, *arguments])
                if decisions(output):
                    traces[program.name] = decisions(output)
        if any(trace != next(iter(traces.values())) for trace in traces.values()) and len(traces) == len(BOARD):
            return "noticed", "profile decisions differ"
        return ("survived" if changed else "same-code"), ""
    finally:
        path.write_text(text)


def copy_tree(target):
    ignore = shutil.ignore_patterns("__pycache__")
    shutil.copytree(ROOT / "gimbal_mcu", target / "gimbal_mcu", ignore=ignore)
    for folder in ("include", "sitl", "camera_app/include"):
        shutil.copytree(ROOT / folder, target / folder, ignore=shutil.ignore_patterns("__pycache__"))
    (target / "tools").mkdir()
    shutil.copy(ROOT / "tools/export_targets.py", target / "tools")
    # The closed-loop tests also load the reference PID on its own.
    library = target / "build/gimbal_mcu/axis_pid.so"
    library.parent.mkdir(parents=True)
    subprocess.run(["g++", "-std=gnu++17", "-O2", "-fPIC", "-shared", target / "gimbal_mcu/sim/axis_pid_abi.cpp", "-lm", "-o", library], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("files", nargs="*", metavar="FILE")
    parser.add_argument("--shard", default="1/1", help="part I of N, from 1/N to N/N")
    parser.add_argument("--per-file", type=int, default=0, help="largest number of mutants in one file, 0 for all")
    parser.add_argument("--seed", default="1")
    parser.add_argument("--jobs", type=int, default=int(os.environ.get("GIMBAL_JOBS", "3")))
    parser.add_argument("--json", type=Path, help="write the results here")
    parser.add_argument("--only", type=Path, help="JSON list of mutant ids to run, e.g. the survivors of an earlier run")
    parser.add_argument("--list", action="store_true", help="print the mutants and stop")
    parser.add_argument("--quick", type=float, metavar="S", help="leave out tests that take longer than S seconds. Repeat the survivors without this")
    parser.add_argument("--leave-out-failing", action="store_true", help="go on without the tests that fail on the unchanged source, and name them in the results")
    options = parser.parse_args()
    mcu = ROOT / "gimbal_mcu"
    files = options.files or sorted(str(p.relative_to(mcu)) for d in ("core", "protocols") for p in (mcu / d).iterdir() if p.suffix in (".h", ".cpp")) + ["hal/actuator_group.cpp"]
    todo = [m for name in files for m in mutants(name, (mcu / name).read_text(), options.seed, 0 if options.only else options.per_file)]
    if options.only:
        wanted = set(json.loads(options.only.read_text()))
        todo = [m for m in todo if m["id"] in wanted]
        if missing := wanted - {m["id"] for m in todo}:
            sys.exit(f"no such mutant: {sorted(missing)[:5]}")
    random.Random(options.seed).shuffle(todo)  # so that all shards take about as long
    part, parts = map(int, options.shard.split("/"))
    todo = todo[part - 1::parts]
    if options.list:
        for m in sorted(todo, key=lambda m: (m["file"], m["line"])):
            print(f"{m['operator']:13}{m['id']}")
        return print(f"{len(todo)} mutants")

    with tempfile.TemporaryDirectory(prefix="gimbal-mutate-") as directory, ThreadPoolExecutor(options.jobs) as pool:
        place = Path(directory)
        copy_tree(place / "tree")
        base = Builder(place / "tree", place / "base")
        suite, limits = programs(place / "tree"), {}
        keys = {(s, p.flags): p for p in suite for s in p.sources}
        def first(item):
            (source, flags), program = item
            target = base.objects[source, flags] = base.compile(program, source, base.out)
            text = target.with_suffix(".d").read_text().split(":", 1)[1].replace("\\\n", " ")
            base.depends[source, flags] = {os.path.normpath(path) for path in text.split()}
        list(pool.map(first, keys.items()))
        list(pool.map(base.prepare, suite))
        def normal(item):
            program, arguments = item
            scratch = place / f"normal-{program.name.replace('/', '-')}-{'-'.join(arguments)}"
            scratch.mkdir()
            start = time.monotonic()
            verdict, output = run(program, program.runnable, arguments, base.tree, scratch, 900)
            return program.name, arguments, verdict, output, time.monotonic() - start
        broken = []
        for name, arguments, verdict, output, seconds in pool.map(normal, [(p, a) for p in suite for a in p.runs]):
            limits[name, arguments] = 10 * seconds + 10
            print(f"{'FAILS' if verdict else 'passes':7}{seconds:6.1f} s  {name} {' '.join(arguments)}", file=sys.stderr)
            if verdict:
                broken.append(" ".join([name, *arguments]))
                print(output[-1500:], file=sys.stderr)
        if options.leave_out_failing:
            for program in suite:
                program.runs = [a for a in program.runs if " ".join([program.name, *a]) not in broken]
        elif broken:
            print("the unchanged source fails, so mutants would prove nothing", file=sys.stderr)
            return 2
        if options.quick:
            for program in suite:
                program.runs = [a for a in program.runs if limits[program.name, a] <= 10 * options.quick + 10]
        # Cheapest programs first, since most mutants fail in the first ones.
        suite.sort(key=lambda p: sum(limits[p.name, a] for a in p.runs))

        idle = queue.Queue()
        for i in range(options.jobs):
            copy_tree(place / f"worker-{i}")
            idle.put(Builder(place / f"worker-{i}", place / f"out-{i}", base))
        def one(mutant):
            builder = idle.get()
            start = time.monotonic()
            try:
                verdict, test = judge(mutant, suite, builder, limits)
            finally:
                idle.put(builder)
            result = {**mutant, "verdict": verdict, "by": test, "seconds": round(time.monotonic() - start, 1)}
            print("@" + json.dumps(result), flush=True)
            return result
        results = list(pool.map(one, todo))
    count = {verdict: sum(r["verdict"] == verdict for r in results) for verdict in ("noticed", "timeout", "no-build", "same-code", "survived")}
    print(json.dumps({"shard": options.shard, "seed": options.seed, "mutants": len(results), **count, "left out": broken}))
    if options.json:
        options.json.write_text(json.dumps({"seed": options.seed, "shard": options.shard, "count": count, "left out": broken, "results": results}, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    with suppress(BrokenPipeError):
        sys.exit(main())
