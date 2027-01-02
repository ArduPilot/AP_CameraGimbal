"""Trials on copies of a warmed-up machine, which may return text. And cases in parts.

With A8_PART=2of8 a case runs every eighth of its trials. What it ran is kept in MADE and JOINT, and
run_all.py fails unless the parts together ran every trial once and reach the limits of the whole case."""
import os
import sys
import traceback


PART, PARTS = map(int, os.environ.get("A8_PART", "1of1").split("of"))
MADE = []    # [number of items, those of this part], for each call of share()
JOINT = []    # [name, "sum" or "different", found here, limit]


def share(items):
    """The items of this part. A single one is a preparation, which every part needs."""
    items = list(items)
    if len(items) < 2 or PARTS == 1:
        return items
    mine = [i for i in range(len(items)) if (i + len(MADE)) % PARTS == PART - 1]
    MADE.append([len(items), mine])
    return [items[i] for i in mine]


def more_than(limit, number, name):
    """number, added up over all parts, must be above limit."""
    if PARTS > 1:
        JOINT.append([name, "sum", number, limit])
    elif number <= limit:
        raise AssertionError(f"only {number} {name}")


def different(limit, values, name):
    """All parts together must find at least limit different values."""
    if PARTS > 1:
        JOINT.append([name, "different", sorted(map(str, set(values))), limit])
    elif len(set(values)) < limit:
        raise AssertionError(f"only {len(set(values))} different {name}: {set(values)}")


def forked(m, trials):
    """Run each (label, action) on a copy, A8_JOBS at a time. Returns {label: text it returned}. An exception is
    text that starts with "!"."""
    found, live = {}, []

    def collect():
        label, out, pid = live.pop(0)
        with os.fdopen(out, "rb") as pipe:
            found[label] = pipe.read().decode()
        os.waitpid(pid, 0)
    for label, action in share(trials):
        if len(live) >= int(os.environ.get("A8_JOBS", "3")):
            collect()
        sys.stdout.flush()
        out, into = os.pipe()
        pid = os.fork()
        if pid == 0:
            try:
                text = str(action(m) or "")
            except AssertionError as error:
                text = f"! {error}"
            except BaseException:
                text = "! " + traceback.format_exc(limit=-2)
            os.write(into, text.encode()[:4000])
            os._exit(0)
        os.close(into)
        live.append((label, out, pid))
    while live:
        collect()
    return found
