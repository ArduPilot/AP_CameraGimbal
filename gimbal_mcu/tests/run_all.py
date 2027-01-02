#!/usr/bin/env python3
"""Runs the gimbal MCU tests, all of them or one shard. Standard library only.

    run_all.py --list                          the cases and their expected seconds, as JSON
    run_all.py --shard 2/8 --results two.json  one of eight shards
    run_all.py --suite stabiliser              all cases of one suite
    run_all.py --case port/stalls              one case with all its parts, can be repeated
    run_all.py --ci                            the short set for pull requests
    run_all.py --merge *.json                  one verdict for all shards
    run_all.py --build                         only build the images, for --case and --shard later
    run_all.py --update-cases [RESULTS ...]    rewrite cases.json after a case was added or timed

Each case runs in its own process with its own folder and time limit. Images are built once per suite
and variant, then only read. What a machine cannot run is "skipped" with the reason, never "passed".
Exit status: 1 if anything failed or is missing, otherwise 0.
"""
import argparse
import hashlib
import importlib
import importlib.util
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import traceback
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from gimbal_mcu.sim import mujoco_build  # noqa: E402
os.environ.setdefault("GIMBAL_ROBOT", str(ROOT / "build/gimbal_mcu/robot"))
os.environ.setdefault("GIMBAL_MUJOCO", str(ROOT / "build/mujoco"))    # some cases run in a copy without build/
BOARD = ROOT / "gimbal_mcu/boards/siyi_a8/tests"
CASE_FILE = Path(__file__).with_name("cases.json")
DEFAULT_SECONDS = 60
SHORTEST_LIMIT = 900    # seconds: a slow machine that runs other work as well must not fail a case
ARM = os.environ.get("A8_ARM", "/opt/gcc-arm-none-eabi-10-2020-q4-major/bin/arm-none-eabi-")
PYTHON = os.environ.get("GIMBAL_MCU_PYTHON", sys.executable)

# suite: (module, its set of builds). Some modules replace suite.BUILD and suite.VARIANTS when they are
# imported, so no process ever loads two suites, and no two sets of builds share a folder.
SUITES = {"port": ("suite", "port"), "review": ("review", "port"), "review2": ("review2", "port"),
          "usbdev": ("usb_suite", "usb"), "usb-review": ("usb_review", "usb"),
          "joined": ("joined", "joined"), "bench": ("bench_suite", "bench")}
BUILDER = {"port": "port", "usb": "usbdev", "joined": "joined", "bench": "bench"}
MAKE = "make -f tools/dev.mk "
REVIEW = "python3 -B -m gimbal_mcu.tests.review."
# case: (command, what it needs). Each runs in its own copy of the sources.
COMMANDS = {
    "host/simulation": (MAKE + "gimbal-mcu-test", ()),
    "host/core": (MAKE + "gimbal-mcu-core-test", ("arm",)),
    "host/profiles": (MAKE + "gimbal-mcu-profiles-test", ("arm",)),
    "host/closed-loop": (MAKE + "gimbal-mcu-closed-loop-test", ()),
    "host/protocol": ("gimbal_mcu/tests/run_protocol_tests.sh behaviour embedded adapter linux_pair", ("arm",)),
    "host/protocol-fuzz-1": ("FUZZ_SEEDS='1 2' gimbal_mcu/tests/run_protocol_tests.sh fuzz", ("arm",)),
    "host/protocol-fuzz-2": ("FUZZ_SEEDS='3 4' gimbal_mcu/tests/run_protocol_tests.sh fuzz", ("arm",)),
    "host/links-review": (MAKE + "gimbal-mcu-links-review-test", ()),
    "host/review-findings": (REVIEW + "run findings", ()),
    "host/review-differential": (REVIEW + "differential 0 1500", ()),
    "host/review-fuzz": (REVIEW + "run fuzz 0 3000", ()),
    "host/plant": (MAKE + "gimbal-mcu-plant-test", ("mujoco",)),
    "host/ram-probe": (MAKE + "gimbal-mcu-ram-probe-test", ("arm", "unicorn")),
    "host/ram-probe-tool": (MAKE + "gimbal-mcu-ram-probe-tool-test", ()),
    "host/flash-writer": (MAKE + "gimbal-mcu-flash-writer-test", ("arm", "unicorn")),
    **{f"host/swd-flash-{part}": (f"{MAKE}gimbal-mcu-swd-flash-test SWD_FLASH_PARTS={part}", ("arm", "unicorn", "stock")) for part in ("refusals", "work")},
    **{f"host/swd-flash-cuts-{i}": (f"{MAKE}gimbal-mcu-swd-flash-test SWD_FLASH_PARTS=cuts SWD_FLASH_CUTS={i}of8", ("arm", "unicorn", "stock")) for i in range(1, 9)},
    "host/usb-page": ("$GIMBAL_MCU_PYTHON -B gimbal_mcu/tools/test_a8_ui.py", ("unicorn", "stock")),
    **{f"updater/updater-{i}": (f"UPDATER_PART={i}of5 {MAKE}gimbal-mcu-updater-test", ("unicorn", "stock")) for i in range(1, 6)},
    **{f"updater/install-{i}": (f"{MAKE}gimbal-mcu-bench-package && INSTALL_PART={i}of13 {MAKE}gimbal-mcu-install-test",
                                ("arm", "unicorn", "stock")) for i in range(1, 14)},
    "renode/controller": (MAKE + "gimbal-mcu-renode-test", ("arm", "renode")),
    "web/camera-link": ("make -C camera_app gimbal-mcu-link-test", ()),
    "web/usb-page": ("python3 -B gimbal_mcu/tools/test_a8_ui_page.py", ("web", "arm", "unicorn", "stock", "mujoco")),
    "web/page": (MAKE + "gimbal-mcu-web-test", ("web",)),
}
STABILISER = "python3 -B -m gimbal_mcu.tests.run_stabiliser "    # its units are the cases "stabiliser/..."
# Long cases, and into how many parts they go. See trials.py. The parts are cases of their own, "port/off-wins@2of8".
PARTS = {"port/off-wins": 16, "port/not-early-stop-lost": 12, "port/not-late-first-look": 6,
    "port/fixed-limits": 4, "port/not-fixed-between-faults": 4, "port/not-fixed-in-fault": 4, "port/user-trim": 3, "port/dead-encoder": 3,
    "port/motor-trips": 8, "port/bad-proof-word": 4,
    "port/not-proof-not-retried": 4, "port/tick-preempts": 6, "port/imu-faults": 3, "port/usb-build-healthy": 2,
    "port/usb-faults": 2, "port/not-usb-fault-counts": 2, "port/serial-faults-both": 5,
    "port/serial-faults-camera": 5, "port/serial-faults-external": 5, "port/path-fault-lasts": 3,
    "port/path-rules": 4, "port/path-reports": 3, "port/not-boot-id-constant": 3,
    "review/tick-preempts-sensor-interrupt": 6, "review2/stops-at-every-phase": 6,
    "review2/healthy-mark-erase-while-driven": 10, "review2/not-erase-not-held-apart": 6,
    "review2/loader-entry-during-save": 12, "review2/sensors-dead-before-request": 3,
    "review2/not-sensors-not-judged": 3, "review2/old-motion-arms-later": 2, "review2/not-request-kept": 2,
    "review2/keep-alive-arms": 2, "review2/long-uptime": 5, "review2/fixed-request-during-save": 2,
    "review2/not-flash-not-held-apart": 2, "usb-review/entry-inside-the-healthy-mark": 3,
    "joined/stops-from-real-drive": 5, "joined/stop-path-at-every-instruction": 6, "joined/request-before-a-stop": 9,
    "joined/one-decision": 4, "joined/driven-fault-stays": 4, "joined/fault-at-the-end": 4, "joined/disarm-lasts": 6, "joined/disarm-outlives-resets": 6, "joined/not-no-latch": 6,
    "joined/not-request-outlives-stop": 6, "joined/not-stop-not-counted-first": 9,
    "joined/not-forgotten-by-reset": 6, "joined/not-random-words-latch": 6}
# Jobs of hours, which are no part of a run. They run alone, before a release.
SEPARATE = {"bench/power-ups": "1,000 power-ups, about 7 CPU hours: boards/siyi_a8/tests/bench_suite.py --power-ups"}
# For pull requests: what needs no file of SIYI's. The broken versions show that the tests notice a fault, and long
# cases try every trial. Both are for a run by hand after the tests or the protections change, not for each change.
CI_LONGEST = 60    # expected seconds of a case


def for_ci(name, seconds):
    suite_name, case = name.split("/", 1)
    return (suite_name not in ("bench", "renode") and not case.startswith(("not-", "mutant-")) and "stock" not in COMMANDS.get(name, ("", ()))[1]
            and seconds <= CI_LONGEST and ("@" not in case or "@1of" in case))


def stock_image():
    return Path(os.environ.get("A8_DUMP") or os.environ.get("A8_MCU_IMAGE") or "/stock-image-not-set")


def missing(need):
    """Why this machine lacks it, or None."""
    if need == "arm":
        return None if shutil.which(ARM + "g++") else f"no Arm compiler at {ARM}g++ (A8_ARM)"
    if need == "stock":
        return None if stock_image().is_file() else "no stock image (A8_MCU_IMAGE)"
    if need == "renode":
        cached = Path.home() / ".cache/ardupilot/renode/selected.json"    # run.py looks there as well
        return None if shutil.which("renode") or os.environ.get("RENODE") or cached.is_file() else "no Renode"
    if need == "mujoco":
        try:
            return mujoco_build.flags() and None
        except mujoco_build.Missing as problem:
            return str(problem)
    module = {"unicorn": "unicorn", "web": "playwright"}[need]
    python = PYTHON if need == "unicorn" else "python3"
    found = subprocess.run([python, "-c", f"import {module}"], capture_output=True)
    return None if found.returncode == 0 else f"{python} has no {module}"


def source_hash():
    """Of everything that decides an image or a verdict."""
    total = hashlib.sha256(ARM.encode())
    for top in ("gimbal_mcu", "sitl", "include"):
        for path in sorted((ROOT / top).rglob("*")):
            if path.is_file() and not {"__pycache__", "build"} & set(path.parts[len(ROOT.parts):]):
                total.update(f"{path.relative_to(ROOT)}\0".encode() + hashlib.sha256(path.read_bytes()).digest())
    return total.hexdigest()[:16]


# In the process of one board case or build

def load(suite_name, folder):
    """The suite's module and {case: function}, with every build path inside folder."""
    sys.path[:0] = [str(BOARD), str(ROOT)]
    suite = importlib.import_module("suite")
    suite.BUILD = folder    # before the import: review.py keeps its own copy
    module = importlib.import_module(SUITES[suite_name][0])
    suite.BUILD = folder    # and after it: usb_suite and bench_suite have replaced it
    if suite_name == "bench":
        module.OUTPUT, module.POWER_UP_RESULT = folder / "package", folder / "power-ups.json"
    if suite_name == "joined":
        suite.VARIANTS.setdefault("unlocked", "-DSIYI_A8_MOTOR_UNLOCK=1")
    if isinstance(module.CASES, list):
        return module, {f.__name__.replace("_", "-"): f for f in module.CASES}
    cases = {}
    for name, entry in module.CASES.items():
        function, *arguments = entry if isinstance(entry, tuple) else (entry,)
        cases[name] = lambda f=function, a=arguments: f(*a)
    if suite_name in ("port", "usbdev", "bench"):
        def negative(defect):
            suite.CASES, suite.MUTANTS = module.CASES, module.MUTANTS
            return suite.negative(defect)
        cases.update({f"not-{n}": lambda n=n: negative(n) for n in module.MUTANTS})
    return module, cases


def child_build(key, variant, folder):
    module, _ = load(BUILDER[key], folder)
    suite = sys.modules["suite"]
    if variant == "plant":
        importlib.import_module("whole_path").plant_library()
    elif key == "bench":
        if not module.prepare():
            sys.exit("the bench package was not built")
    else:
        made = suite.build(variant)
        sys.exit(made.stderr[-3000:] if made.returncode else 0)


def child_case(name, folder):
    """Writes result.json. A process that dies before that has failed."""
    suite_name, case = name.split("/", 1)
    wanted = []
    suite_cases = load(suite_name, folder / "build")[1]
    vendor = getattr(sys.modules.get("usb_suite"), "VENDOR", stock_image())
    absent = {str(p) for p in (stock_image(), sys.modules["suite"].DUMP, vendor) if not p.is_file()}

    def watch(event, arguments):    # also in forked trials, hence the file
        if event == "open" and str(arguments[0]) in absent:
            wanted.append(1)
            os.close(os.open(folder / "image-wanted", os.O_CREAT | os.O_WRONLY))
    sys.addaudithook(watch)
    try:
        status, detail = "passed", suite_cases[case]() or ""
    except BaseException as error:
        status = "skipped" if type(error).__name__ in ("Blocked", "Missing") else "failed"
        detail = str(error) if status == "skipped" else traceback.format_exc(limit=-3)
    trials = importlib.import_module("trials")
    checks = dict(made=trials.MADE, joint=trials.JOINT) if trials.PARTS > 1 else None
    if checks and case.startswith("not-"):    # one part that notices the defect is enough, joint_problems() wants it
        checks = dict(noticed=status == "passed")
        if status == "failed" and "did not notice" in detail:
            status, detail = "passed", "this part alone does not meet the defect"
    if (folder / "image-wanted").exists():
        status, detail = "skipped", "no stock image (A8_MCU_IMAGE, A8_VENDOR_0412)"
    (folder / "result.json").write_text(json.dumps([status, str(detail)[-3000:], checks]))


# In the process that was called

def limited(command, seconds, log, **options):
    """Exit status, or None if it was stopped with everything that it started."""
    with open(log, "wb") as out:
        process = subprocess.Popen(command, stdout=out, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                   start_new_session=True, **options)
        try:
            return process.wait(seconds)
        except subprocess.TimeoutExpired:
            return None
        finally:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait()


def environment(**more):
    image = {"A8_DUMP": str(stock_image()), "A8_MCU_IMAGE": str(stock_image())} if stock_image().is_file() else {}
    return {**os.environ, **image, "PYTHONDONTWRITEBYTECODE": "1", "GIT_OPTIONAL_LOCKS": "0",
            "A8_ARM": ARM, "ARM_PREFIX": ARM, "GIMBAL_ARM_PREFIX": ARM,    # the names that the parts use
            "GIMBAL_MCU_PYTHON": PYTHON, "A8_JOBS": "1", "GIMBAL_JOBS": "1", **more}


def variants(key):
    code = ("import sys; from pathlib import Path; sys.path.insert(0, sys.argv[1]); import run_all\n"
            "run_all.load(sys.argv[2], Path('/nonexistent')); print(*sys.modules['suite'].VARIANTS)")
    out = subprocess.run([PYTHON, "-B", "-c", code, str(Path(__file__).parent), BUILDER[key]],
                         capture_output=True, text=True, env=environment())
    if out.returncode:
        raise RuntimeError(out.stderr[-2000:] or out.stdout[-2000:])
    return out.stdout.split()


def build_all(keys, builds, jobs):
    """{set of builds: why it cannot be used}. A set appears under its final name only when complete."""
    wrong, work = {}, []
    for key in keys:
        if (builds / key).is_dir():
            continue
        part = builds / f".{key}-{os.getpid()}"
        part.mkdir(parents=True)
        try:
            names = ["package"] if key == "bench" else [*variants(key), *(["plant"] if key != "usb" else [])]
            work += [(key, name, part) for name in names]
        except RuntimeError as error:
            wrong[key] = str(error)

    def one(item):
        key, name, part = item
        log = part / f"{name}.log"
        code = limited([PYTHON, "-B", __file__, "--child-build", key, name, str(part)], 900, log, env=environment())
        return key, name, code, log.read_text(errors="replace")[-2000:]
    with ThreadPoolExecutor(jobs) as pool:
        for key, name, code, text in pool.map(one, work):
            if code != 0:
                wrong[key] = f"cannot build {key}/{name}: {text}"
    for key, part in {(key, part) for key, _, part in work}:
        if key in wrong:
            shutil.rmtree(part)
            continue
        for path in part.rglob("*"):
            if path.is_file() and not path.is_symlink():
                path.chmod(path.stat().st_mode & ~0o222)
        try:
            part.rename(builds / key)
        except OSError:    # another run was first
            shutil.rmtree(part)
    return wrong


def own_tree(folder):
    """A copy of the sources, so that commands can write to build/ as they like."""
    skip = {"build", ".git", "local", "__pycache__"}
    tree = folder / "tree"
    shutil.copytree(ROOT, tree, symlinks=True, ignore=lambda d, names: (skip | {"release"} if Path(d) == ROOT else skip) & set(names))
    git = subprocess.run(["git", "rev-parse", "--absolute-git-dir"], cwd=ROOT, capture_output=True, text=True)
    if git.returncode == 0:
        (tree / ".git").write_text(f"gitdir: {git.stdout.strip()}\n")
    return tree


def run_case(name, seconds, builds):
    began, status, detail, checks = time.time(), "failed", "", None
    whole, _, part = name.partition("@")
    limit = max(SHORTEST_LIMIT, 5 * seconds)
    folder = Path(tempfile.mkdtemp(prefix="gimbal-test-"))
    try:
        log = folder / "log"
        env = environment(TMPDIR=str(folder), A8_PART=part or "1of1")
        if name.startswith("stabiliser/"):
            output = ROOT / "build/gimbal_mcu" / folder.name
            code = limited(["bash", "-c", STABILISER + "--only " + name.split("/")[1]], limit, log, cwd=ROOT,
                           env={**env, "GIMBAL_RUN_ID": folder.name})
            shutil.rmtree(output, ignore_errors=True)
            text = log.read_text(errors="replace")
            joint = [line[6:] for line in text.splitlines() if line.startswith("JOINT ")]
            if code == 0 and joint:
                status, checks = "passed", json.loads(joint[-1])
            elif code in (1, 2) and re.search("stabiliser: (blocked|skipped)", text) and "FAIL" not in text:
                status = "skipped"
            detail = f"exit {code}: {text[-3000:]}"
        elif name in COMMANDS:
            code = limited(["bash", "-c", COMMANDS[name][0]], limit, log, cwd=own_tree(folder), env=env)
            text = log.read_text(errors="replace")
            if code == 0 and text.strip():
                status = "passed"
            elif code and ("BLOCKED" in text or "result blocked" in text) and "FAIL" not in text:
                status = "skipped"      # ran, but says itself that a part needs something else
            detail = f"exit {code}: {text[-3000:]}"
        else:
            (folder / "build").mkdir()
            for path in (builds / SUITES[name.split("/")[0]][1]).iterdir():
                (folder / "build" / path.name).symlink_to(path)
            code = limited([PYTHON, "-B", __file__, "--child-case", whole, str(folder)], limit, log, env=env, cwd=ROOT)
            detail = f"exit {code}: {log.read_text(errors='replace')[-3000:]}"
            if code == 0 and (folder / "result.json").is_file():
                status, text, checks = json.loads((folder / "result.json").read_text())
                detail = text if status != "failed" else text + log.read_text(errors="replace")[-2000:]
        if code is None:
            status, detail = "failed", f"stopped after {limit:.0f} s. {detail}"
    except Exception:
        detail = traceback.format_exc(limit=-3)
    finally:
        shutil.rmtree(folder, ignore_errors=True)
    result = dict(case=name, status=status, seconds=round(time.time() - began, 1), detail=detail)
    return {**result, "checks": checks} if checks else result


def run_all(chosen, builds, jobs, results_file, sources):
    lacks = {n: missing(n) for n in ("arm", "mujoco", "unicorn", "stock", "renode", "web")}
    results, ready = [], []

    def report(result):
        results.append(result)
        print(f"{result['status'].upper():7} {result['case']} {result['seconds']} s", flush=True)
        if result["status"] != "passed":
            print("    " + result["detail"].strip()[-1500:].replace("\n", "\n    "), flush=True)
        if results_file:
            new = results_file.with_name(results_file.name + ".new")
            new.write_text(json.dumps(dict(sources=sources, results=results), indent=1) + "\n")
            new.replace(results_file)
    for name in chosen:
        needs = COMMANDS[name][1] if name in COMMANDS else \
            ("arm",) * (name == "stabiliser/arm") if name.startswith("stabiliser/") else \
            ("arm", "unicorn", "stock") if name.startswith("bench/") else ("arm", "unicorn")
        reasons = [lacks[n] for n in needs if lacks[n]]
        if reasons:
            report(dict(case=name, status="skipped", seconds=0, detail="; ".join(reasons)))
        else:
            ready.append(name)
    board = {n for n in ready if n.split("/")[0] in SUITES}
    keys = sorted({SUITES[n.split("/")[0]][1] for n in board})
    wrong = build_all(keys, builds, jobs)
    with ThreadPoolExecutor(jobs) as pool:
        waiting = []
        for name in sorted(ready, key=lambda n: -chosen[n]):
            error = None if name not in board else wrong.get(SUITES[name.split("/")[0]][1])
            if error:
                report(dict(case=name, status="failed", seconds=0, detail=error))
            else:
                waiting.append(pool.submit(run_case, name, chosen[name], builds))
        for future in as_completed(waiting):
            report(future.result())
    return results


def shard(cases, text):
    """The longest case goes to the emptiest shard. Every machine computes the same shares."""
    number, count = map(int, text.split("/"))
    if not 1 <= number <= count:
        sys.exit(f"no shard {text}")
    shares = [[0, i, {}] for i in range(count)]
    for name in sorted(cases, key=lambda n: (-cases[n], n)):
        share = min(shares, key=lambda s: s[:2])
        share[0] += cases[name]
        share[2][name] = cases[name]
    return shares[number - 1][2]


def joint_problems(results):
    """What the parts of a case show only together: every trial was made exactly once, and the limits are met."""
    cases, problems = {}, []
    for result in results:
        whole, _, part = result["case"].partition("@")
        if part:
            cases.setdefault((whole, int(part.split("of")[1])), {})[part] = result
    units = [r for r in results if r["case"].startswith("stabiliser/")]
    known = {n for n in json.loads(CASE_FILE.read_text()) if n.startswith("stabiliser/")}
    if known and known == {r["case"] for r in units} and all(r["status"] == "passed" for r in units):
        want = units[0]["checks"]["want"]
        for kind in want:
            lacking = sorted(set(want[kind]) - {v for r in units for v in r["checks"][kind]})
            if lacking:
                problems.append(f"stabiliser: no unit checked these {kind}: {lacking}")
        print(f"stabiliser: {len(units)} units covered {len(want['ids'])} requirements")
    for (whole, count), parts in cases.items():
        if len(parts) < count or any(r["status"] != "passed" for r in parts.values()):
            continue    # a shard, or reported already
        checks = [r.get("checks") or {} for r in parts.values()]
        if "/not-" in whole:
            if not any(c.get("noticed") for c in checks):
                problems.append(f"{whole}: no part noticed the defect")
            continue
        made, joint = [c.get("made") for c in checks], [c.get("joint") for c in checks]
        sizes = [[size for size, _ in m or ()] for m in made]
        if not sizes[0] or any(s != sizes[0] for s in sizes):
            problems.append(f"{whole}: the parts do not share the same trials: {sizes}")
        elif any(sorted(i for m in made for i in m[call][1]) != list(range(size)) for call, size in enumerate(sizes[0])):
            problems.append(f"{whole}: not every trial was made exactly once")
        elif any([j[:2] + j[3:] for j in one] != [j[:2] + j[3:] for j in joint[0]] for one in joint):
            problems.append(f"{whole}: the parts have different limits")
        else:
            reached = []
            for same in zip(*joint):
                name, kind, _, limit = same[0]
                found = sum(j[2] for j in same) if kind == "sum" else len({v for j in same for v in j[2]})
                reached.append(f"{found} {name}")
                if found < limit or kind == "sum" and found == limit:
                    problems.append(f"{whole}: only {found} {name}")
            print(f"{whole}: {count} parts made {sum(sizes[0])} trials" + "".join(", " + r for r in reached))
    return problems


def merge(files, cases):
    found, problems, sources = {}, [], set()
    for file in files:
        try:
            content = json.loads(Path(file).read_text())
            sources.add(content["sources"])
            for result in content["results"]:
                found.setdefault(result["case"], []).append(result)
        except (OSError, ValueError, KeyError, TypeError) as error:
            problems.append(f"{file} cannot be read: {error!r}")
    if len(sources) > 1:
        problems.append(f"results of different sources: {sorted(sources)}")
    problems += [f"{n} gave no result" for n in cases if n not in found]
    problems += [f"{n} is not a known case" for n in found if n not in cases]
    for name, results in found.items():
        if len({r["status"] for r in results}) > 1:
            problems.append(f"{name} ran more than once with different results")
    return verdict([r for results in found.values() for r in results], problems)


def verdict(results, problems=()):
    by = {s: [r for r in results if r["status"] == s] for s in ("passed", "skipped", "failed")}
    problems = [*problems, *joint_problems(results), *(f"{r['case']} has no valid status" for r in results if r["status"] not in by)]
    for result in by["skipped"]:
        print(f"skipped {result['case']}: {(result['detail'].strip().splitlines() or ['no reason'])[-1]}")
    for result in by["failed"]:
        print(f"FAILED {result['case']}: {(result['detail'].strip().splitlines() or ['no output'])[-1]}")
    for problem in problems:
        print(f"PROBLEM {problem}")
    print(f"{len(by['passed'])} passed, {len(by['skipped'])} skipped, {len(by['failed'])} failed, "
          f"{len(problems)} problems")
    return 1 if by["failed"] or problems or not results else 0


def update_cases(files, old):
    """Names from the suites, seconds from result files, the largest if there are several."""
    timed = {}
    for file in files:
        for result in json.loads(Path(file).read_text())["results"]:
            if result["status"] == "passed":
                timed[result["case"]] = max(result["seconds"], timed.get(result["case"], 0))
    return {n: round(timed.get(n, old.get(n, DEFAULT_SECONDS)), 1) for n in sorted([*COMMANDS, *real_names()])}


def real_names():
    code = ("import sys; from pathlib import Path; sys.path.insert(0, sys.argv[1]); import run_all\n"
            "for c in run_all.load(sys.argv[2], Path('/nonexistent'))[1]: print(sys.argv[2] + '/' + c)")
    units = subprocess.run(["bash", "-c", STABILISER + "--list"], check=True, stdout=subprocess.PIPE, text=True, cwd=ROOT)
    names = ["stabiliser/" + n for n in units.stdout.split()]
    for suite_name in SUITES:
        names += subprocess.run([PYTHON, "-B", "-c", code, str(Path(__file__).parent), suite_name], check=True,
                                stdout=subprocess.PIPE, text=True, env=environment()).stdout.split()
    names = [n for n in names if n not in SEPARATE]
    return [f"{n}@{i + 1}of{PARTS[n]}" if n in PARTS else n for n in names for i in range(PARTS.get(n, 1))]


def main():
    if sys.argv[1:2] == ["--child-build"]:
        return child_build(sys.argv[2], sys.argv[3], Path(sys.argv[4]))
    if sys.argv[1:2] == ["--child-case"]:
        return child_case(sys.argv[2], Path(sys.argv[3]))
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--list", action="store_true")
    parser.add_argument("--shard", metavar="I/N")
    parser.add_argument("--case", action="append", metavar="NAME")
    parser.add_argument("--ci", action="store_true", help="only the short set for pull requests")
    parser.add_argument("--suite", action="append", default=[], metavar="NAME")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    parser.add_argument("--results", type=Path, metavar="FILE")
    parser.add_argument("--merge", nargs="+", metavar="FILE")
    parser.add_argument("--build", action="store_true")
    parser.add_argument("--builds", type=Path, metavar="DIR", help="where the images are kept")
    parser.add_argument("--update-cases", nargs="*", metavar="RESULTS")
    options = parser.parse_args()
    cases = json.loads(CASE_FILE.read_text()) if CASE_FILE.exists() else {}
    if options.update_cases is not None:
        CASE_FILE.write_text(json.dumps(update_cases(options.update_cases, cases), indent=1) + "\n")
        return 0
    if missing("unicorn") is None and not (options.list or options.merge or options.case):
        if set(cases) != {*COMMANDS, *real_names()}:    # a new case must not be left out in silence
            sys.exit("cases.json does not match the suites. Run run_all.py --update-cases")
    if options.ci:
        options.case = [*(options.case or ()), *(n for n in cases if for_ci(n, cases[n]))]
    if options.suite:
        options.case = [*(options.case or ()), *(n for n in cases if n.split("/")[0] in options.suite)]
        if not options.case:
            sys.exit(f"no such suite: {options.suite}")
    if options.case:
        unknown = [w for w in options.case if not any(w in (n, n.split("@")[0]) for n in cases)]
        if unknown:
            sys.exit(f"no such case: {' '.join(unknown)}")
        wanted = set(options.case)
        cases = {n: s for n, s in cases.items() if n in wanted or n.split("@")[0] in wanted}
    if options.shard:
        cases = shard(cases, options.shard)
    if options.list:
        print(json.dumps([dict(case=n, seconds=s) for n, s in cases.items()], indent=1))
        return 0
    if options.merge:
        for name, what in SEPARATE.items():
            print(f"not in this run, a separate long job: {name}, {what}")
        return merge(options.merge, cases)
    sources = source_hash()
    builds = (options.builds or ROOT / "build/gimbal_mcu_tests").resolve() / sources
    if options.build:
        wrong = build_all(BUILDER, builds, options.jobs)
        print("\n".join(wrong.values()) or f"built in {builds}")
        return 1 if wrong else 0
    return verdict(run_all(cases, builds, options.jobs, options.results, sources))


if __name__ == "__main__":
    sys.exit(main())
