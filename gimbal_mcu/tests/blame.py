#!/usr/bin/env python3
"""Finds the merge that broke a test case, after several branches were joined and tested once.

    blame.py steps BASE JOIN                            BASE and each merge step up to JOIN, as JSON
    blame.py run BASE JOIN --case NAME ... [--out DIR]  runs the cases at every step, then the verdict
    blame.py verdict BASE JOIN --case NAME ... --out DIR  only the verdict. DIR has COMMIT*.json from run_all.py

A step is a commit on JOIN's first-parent line. The first step at which a case fails is the one to blame,
alone or together with what was merged before it. Standard library only. Exit status: 0 if every case has one.
"""
import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RUN_ALL = "gimbal_mcu/tests/run_all.py"


def git(*arguments):
    return subprocess.run(["git", "-C", str(ROOT), *arguments], check=True, capture_output=True, text=True).stdout.strip()


def steps(base, join):
    """[{commit, subject}], oldest first. BASE must be on JOIN's first-parent line, or blame would be a guess."""
    base, join = (git("rev-parse", "--verify", f"{c}^{{commit}}") for c in (base, join))
    line = git("rev-list", "--first-parent", "--reverse", f"{base}..{join}").split()    # works in a shallow clone too
    if line and git("rev-parse", f"{line[0]}^1") != base:
        sys.exit(f"{base[:9]} is not on the first-parent line of {join[:9]}")
    return [dict(commit=c, subject=git("log", "-1", "--format=%s", c)) for c in (base, *line)]


def present(tree, cases):
    """Those that this version of the tests has."""
    if not (tree / RUN_ALL).is_file():
        return []
    made = subprocess.run([sys.executable, "-B", RUN_ALL, "--list"], cwd=tree, check=True, capture_output=True, text=True)
    names = {n for c in json.loads(made.stdout) for n in (c["case"], c["case"].split("@")[0])}
    return [n for n in cases if n in names]


def run(line, cases, out, jobs):
    for step in line:
        with tempfile.TemporaryDirectory(prefix="gimbal-blame-") as folder:
            subprocess.run(["git", "clone", "-q", "--shared", "--no-checkout", str(ROOT), folder], check=True)
            subprocess.run(["git", "-C", folder, "checkout", "-q", "--detach", step["commit"]], check=True)
            print(f"== {step['commit'][:9]} {step['subject']}", flush=True)
            chosen = present(Path(folder), cases)
            if chosen:
                subprocess.run([sys.executable, "-B", RUN_ALL, *(a for n in chosen for a in ("--case", n)),
                                "--jobs", str(jobs), "--results", str(out / f"{step['commit']}.json")], cwd=folder)


def verdict(line, cases, out):
    found = {}      # (commit, case without its part): statuses
    for step in line:
        for file in sorted(out.glob(f"{step['commit']}*.json")):
            for result in json.loads(file.read_text())["results"]:
                for name in {result["case"], result["case"].split("@")[0]}:
                    found.setdefault((step["commit"], name), set()).add(result["status"])
    unclear = 0
    for case in cases:
        seen = []
        for step in line:
            statuses = found.get((step["commit"], case), {"absent"})
            seen.append("failed" if "failed" in statuses else "skipped" if "skipped" in statuses else min(statuses))
        print(f"{case}: " + ", ".join(f"{s['commit'][:9]} {status}" for s, status in zip(line, seen)))
        if "failed" not in seen:
            unclear += 1
            print("    NOT FOUND: it fails at no step. It may depend on time or load: run it again at the join")
            continue
        first = seen.index("failed")
        if first == 0:
            print("    failed already at the base, before every merge")
            continue
        step, before = line[first], seen[first - 1]
        print(f"    BROKEN BY {step['commit'][:9]} {step['subject']}")
        if before != "passed":
            print(f"    the case was {before} at the step before, so it may be new or changed rather than broken")
        if "passed" in seen[first:]:
            print("    it passes again at a later step: look at that one too, or the case is not stable")
    return 1 if unclear else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("what", choices=("steps", "run", "verdict"))
    parser.add_argument("base")
    parser.add_argument("join")
    parser.add_argument("--case", action="append", default=[], metavar="NAME")
    parser.add_argument("--out", type=Path, default=ROOT / "build/gimbal_mcu_blame")
    parser.add_argument("--jobs", type=int, default=4)
    options = parser.parse_args()
    line = steps(options.base, options.join)
    if options.what == "steps":
        print(json.dumps(line, indent=1))
        return 0
    if not options.case:
        sys.exit("which cases? --case NAME")
    out = options.out.resolve()
    if options.what == "run":
        out.mkdir(parents=True, exist_ok=True)
        for old in out.glob("*.json"):
            old.unlink()
        run(line, options.case, out, options.jobs)
    return verdict(line, options.case, out)


if __name__ == "__main__":
    sys.exit(main())
