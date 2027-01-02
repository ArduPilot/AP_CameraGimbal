"""Where MuJoCo is, for everything that compiles sim/gimbal_plant.cpp."""
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
VERSION = (Path(__file__).parent / "requirements.txt").read_text().split("==")[1].strip()
INSTALL = "python3 -m venv build/mujoco && build/mujoco/bin/pip install -r gimbal_mcu/sim/requirements.txt"


class Missing(Exception):
    """MuJoCo is not installed. What needs it is skipped, and has not passed."""


def flags():
    """Compiler and linker options. GIMBAL_MUJOCO names another virtual environment or an unpacked release."""
    place = Path(os.environ.get("GIMBAL_MUJOCO", ROOT / "build/mujoco")).resolve()
    for folder in (place, place / "lib", *place.glob("lib/python3*/site-packages/mujoco")):
        library = folder / f"libmujoco.so.{VERSION}"
        include = next((p for p in (folder / "include", folder.parent / "include") if (p / "mujoco/mujoco.h").is_file()), None)
        if library.is_file() and include:
            return ["-isystem", str(include), "-Wl,--no-as-needed", str(library), f"-Wl,-rpath,{folder}"]
    raise Missing(f"MuJoCo {VERSION} is not in {place}. Install: {INSTALL}")


if __name__ == "__main__":    # for make
    try:
        print(*flags())
    except Missing as problem:
        raise SystemExit(f"BLOCKED: {problem}") from None
