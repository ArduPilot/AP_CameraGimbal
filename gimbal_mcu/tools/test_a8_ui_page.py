"""The page of a8_ui.py in a real browser, with the built firmware in the emulator behind it. No hardware.

Needs Playwright. The emulator runs in GIMBAL_MCU_PYTHON. With a folder as argument it also saves pictures.
"""
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from playwright.sync_api import Error, sync_playwright

TOOL = Path(__file__).resolve().with_name("a8_ui.py")


def need(condition, message):
    if not condition:
        raise AssertionError(message)


def until(page, condition, seconds):
    """wait_for_function needs eval, which the page's own policy forbids."""
    end = time.monotonic() + seconds
    while not page.evaluate(condition):
        need(time.monotonic() < end, f"not within {seconds} s: {condition}\n{page.inner_text('body')}")
        page.wait_for_timeout(100)


def simulator(parent):
    """The process id of the emulator that this program started."""
    found = subprocess.run(["ps", "-o", "pid=,args=", "--ppid", str(parent)], capture_output=True, text=True).stdout
    lines = [line.split(None, 1) for line in found.splitlines() if "a8_ui_sim.py" in line]
    need(len(lines) == 1, f"simulators: {found}")
    return int(lines[0][0])


def main():
    pictures = Path(sys.argv[1]) if len(sys.argv) > 1 else None
    tool = subprocess.Popen([sys.executable, "-B", str(TOOL), "--simulate", "--no-browser"], stdout=subprocess.PIPE, text=True)
    try:
        line = tool.stdout.readline()
        need(line.startswith("{"), f"no address: {line}")
        url = json.loads(line)["url"]
        with sync_playwright() as play:
            try:
                browser = play.chromium.launch()
            except Error:       # Playwright's own browser is not installed
                browser = play.chromium.launch(channel="chrome")
            page = browser.new_page(viewport=dict(width=1280, height=900))
            errors, outside = [], []
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
            page.on("request", lambda r: None if r.url.startswith(url) else outside.append(r.url))
            page.goto(url)
            until(page, "document.querySelector('#headline').textContent === 'Connected'", 60)
            until(page, "document.querySelector('#simulated').textContent.includes('times real time')", 60)
            until(page, "document.querySelector('#state').textContent.startsWith('Ready')", 60)
            body = page.inner_text("body")
            for text in ("SIMULATION", "locked in this image", "76.90 °", "12.41 V", "not reported by this firmware"):
                need(text in body, f"{text!r} is not on the page:\n{body}")
            need(page.evaluate("document.documentElement.scrollWidth <= innerWidth"), "wider than the window")
            until(page, "samples.length > 30", 60)
            drawn = "(() => { const c = document.querySelector('#g1'); return c.getContext('2d')" \
                    ".getImageData(0, 0, c.width, c.height).data.some(x => x) })()"
            need(page.evaluate(drawn), "the graph is empty")
            for scheme in ("light", "dark"):
                page.emulate_media(color_scheme=scheme)
                page.wait_for_timeout(300)
                if pictures:
                    page.screenshot(path=pictures / f"a8-ui-{scheme}.png", full_page=True)
            # the cable: the simulated port disappears
            os.kill(simulator(tool.pid), signal.SIGKILL)
            until(page, "document.querySelector('#headline').textContent === 'Connection lost'", 10)
            body = page.inner_text("body")
            need("76.90" not in body and "12.41" not in body, f"old readings are still shown:\n{body}")
            need(not page.evaluate(drawn), "the graph still shows the old readings")
            need(not errors, errors)
            # the program itself
            tool.kill()
            until(page, "document.querySelector('#message').textContent.includes('does not answer')", 10)
            need(not outside, f"asked for something outside: {outside}")
            browser.close()
    finally:
        tool.kill()
    print("a8_ui page: passed")


if __name__ == "__main__":
    main()
