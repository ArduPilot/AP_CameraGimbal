#!/usr/bin/env python3
"""The camera application sends stock gimbal firmware exactly what upstream's sends.

Runs stock_commands.cpp, which drives the A8's SDK, web, MAVLink and private paths and prints each frame for the
gimbal, and compares digests of its output with stock_commands.json. --upstream REF builds that revision too and
shows the differences. --update also writes the digests, which must always come from upstream, never from here.
"""
import argparse
import difflib
import hashlib
import json
import os
import pathlib
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
DIGESTS = pathlib.Path(__file__).with_name("stock_commands.json")
CASES = [(mounting, client) for mounting in (1, 2) for client in range(6)]


def build(tree, folder, compiler, flags):
    program = folder / "stock_commands"
    driver = tree / "camera_app/tests/stock_commands.cpp"
    driver.parent.mkdir(parents=True, exist_ok=True)
    if tree != ROOT:
        driver.write_bytes(pathlib.Path(__file__).with_name("stock_commands.cpp").read_bytes())
    sources = [driver, *(tree / "camera_app/src" / name for name in (
        "backends/a8/control.cpp", "protocol/manual_control.cpp", "protocol/siyi.cpp", "protocol/private_uart.cpp",
        "protocol/targeting.cpp", "protocol/mavlink.cpp"))]
    jobs = []
    for source in sources:
        jobs.append(subprocess.Popen([*compiler, "-DAPCAM_TARGET=APCAM_TARGET_A8", f"-I{tree}/include", f"-I{tree}/camera_app/include", *flags,
                                      "-w", "-O1", "-ffunction-sections", "-fdata-sections", "-c", source, "-o", folder / f"{source.stem}.o"]))
    if any([job.wait() for job in jobs]):
        sys.exit(f"cannot build {tree}")
    wraps = [f"-Wl,--wrap={name}" for name in ("clock_gettime", "read", "write")]
    # Media and recording are left out: a call to them would crash, and is not expected.
    subprocess.run([*compiler, *(folder / f"{source.stem}.o" for source in sources), "-no-pie", "-Wl,--gc-sections",
                    "-Wl,--unresolved-symbols=ignore-all", *wraps, "-lutil", "-lm", "-o", program], check=True)
    output = {}
    for mounting, client in CASES:
        name = f"mounting {mounting}, case {client}"
        output[name] = subprocess.run([program, str(mounting), str(client)], check=True, capture_output=True, text=True).stdout
        frames = sum(not line.startswith("#") for line in output[name].splitlines())
        assert frames >= 5, f"{name}: only {frames} frames, so nothing was compared"
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--upstream", metavar="REF")
    parser.add_argument("--update", action="store_true")
    parser.add_argument("flags", nargs="*", help="compiler flags, after --")
    args = parser.parse_args()
    compiler = os.environ.get("HOST_CXX", "g++").split()
    with tempfile.TemporaryDirectory() as work:
        work = pathlib.Path(work)
        (work / "here").mkdir()
        here = build(ROOT, work / "here", compiler, args.flags)
        expected = json.loads(DIGESTS.read_text()) if DIGESTS.exists() else {}
        if args.upstream:
            (work / "tree").mkdir()
            (work / "there").mkdir()
            archive = subprocess.run(["git", "-C", ROOT, "archive", args.upstream, "camera_app", "include"], check=True, capture_output=True).stdout
            subprocess.run(["tar", "-x", "-C", work / "tree"], input=archive, check=True)
            upstream = build(work / "tree", work / "there", compiler, args.flags)
            for name in here:
                for line in list(difflib.unified_diff(upstream[name].splitlines(), here[name].splitlines(), "upstream", "here", n=1, lineterm=""))[:30]:
                    print(line)
            found = {name: hashlib.sha256(text.encode()).hexdigest() for name, text in upstream.items()}
            if args.update:
                revision = subprocess.run(["git", "-C", ROOT, "rev-parse", args.upstream], check=True, capture_output=True, text=True).stdout.strip()
                expected = {"upstream": revision, **found}
                DIGESTS.write_text(json.dumps(expected, indent=1) + "\n")
    wrong = [name for name, text in here.items() if hashlib.sha256(text.encode()).hexdigest() != expected.get(name)]
    frames = sum(not line.startswith("#") for text in here.values() for line in text.splitlines())
    if wrong:
        sys.exit(f"FAIL commands to stock firmware differ from upstream: {'; '.join(wrong)}. Show them with --upstream REF")
    print(f"PASS {frames} frames to stock firmware are upstream's ({expected['upstream'][:10]})")


if __name__ == "__main__":
    main()
