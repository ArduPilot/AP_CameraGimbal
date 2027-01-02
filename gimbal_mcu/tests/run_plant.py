"""Test the simulated gimbal against formulas, and that broken versions of it fail.

Needs MuJoCo, see sim/mujoco_build.py. Without it the result is "skipped". GIMBAL_JOBS sets how many processes run at once.
"""
from concurrent.futures import ThreadPoolExecutor
import os
import shutil
import sys

from gimbal_mcu.sim.plant import Joint
from gimbal_mcu.tests import build
from gimbal_mcu.tests.evidence import run_task

MCU = build.MCU
CORE = ("kinematics", "imu", "estimator", "sensor_guard", "vehicle_aid", "stabiliser")
PLANT, RANDOM = "sim/gimbal_plant.cpp", "tests/random_plant.h"
CASES = ("stop", "impact", "stiction", "winding", "limits", "cable", "coupling", "coasting", "weight", "sensors",
         "delay", "noise", "solids", "file")
CLAMP = """            joint_[i] += speed_[i] * h / 2;
            if (joint_[i] < config_.stop_rad[i][0] || joint_[i] > config_.stop_rad[i][1]) {
                joint_[i] = std::clamp(joint_[i], config_.stop_rad[i][0], config_.stop_rad[i][1]), speed_[i] = 0;
            }
        }
    }
    base_ = next;"""
CLAMPED = (PLANT, ("limited='true'", "limited='false'"),
           ("            joint_[i] += speed_[i] * h / 2;\n        }\n    }\n    base_ = next;", CLAMP))

# name, case that must fail, file, edits. The first six bring back the faults that the review found.
MUTATIONS = (
    ("a stop loses its reaction", "stop", *CLAMPED),
    ("an impact loses its reaction", "impact", *CLAMPED),
    ("the winding follows a straight line", "winding", PLANT, ("fade = std::exp(-h / tau)", "fade = 1 - std::min(1.0, h / tau)")),
    ("back EMF skips the winding", "winding", PLANT, (" - config_.back_emf_nms[i] * speed_[i];", ";"),
     ("- config_.viscous_nms[i] * speed_[i];", "- (config_.viscous_nms[i] + config_.back_emf_nms[i]) * speed_[i];")),
    ("sticking joints creep", "stiction", PLANT, ("solimpfriction='.9999 .9999 1'", "solimpfriction='.95 .95 1'")),
    ("a long delay wraps to none", "delay", PLANT, ("samples_[1].first + config_.imu_delay_ticks", "samples_[1].first + config_.imu_delay_ticks % 16")),
    ("a long demand delay wraps to none", "delay", PLANT, ("config_.demand_delay_ticks + 1U", "config_.demand_delay_ticks % 16 + 1U")),
    ("inertias drawn apart", "solids", RANDOM, ("c.camera_inertia = camera.inertia,", "c.camera_inertia = camera.inertia, c.camera_inertia[0] *= 3,")),
    ("a shifted part keeps its inertia", "solids", RANDOM, ("inertia[i] += own[i] + kg * (square - at[i] * at[i]);", "inertia[i] += own[i];")),
    ("a stop throws the joint back", "impact", PLANT, ("solreflimit='%.17g 20'", "solreflimit='%.17g 1'")),
    ("the acceleration does not reach the winding", "winding", PLANT, ("limited[i] ? 0.0 : lag * config_.back_emf_nms[i]", "0.0")),
    ("no current limit", "limits", PLANT, ("top > 0 && std::fabs(mean[i]) >= top", "false"), ("if (top > 0) motor_nm_", "if (false) motor_nm_")),
    ("no voltage limit", "limits", PLANT, ("config_.voltage_limit_v > 0", "false")),
    ("the cable has no rest angle", "cable", PLANT, ("c.cable_rest_rad[i]);", "0.0);")),
    ("products of inertia turned round", "coupling", PLANT, ("product[0] + MASS_KG", "-product[0] + MASS_KG")),
    ("torques act at the start of the substep", "cable", PLANT, ("joint_[i] += speed_[i] * h / 2;  // torques", "// torques"),
     ("            joint_[i] += speed_[i] * h / 2;\n        }\n    }\n    base_ = next;", "            joint_[i] += speed_[i] * h;\n        }\n    }\n    base_ = next;")),
    ("weight on the wrong side", "weight", PLANT, ("scale(moment, 1 / MASS_KG)", "scale(moment, -1 / MASS_KG)")),
    ("the IMU sits on the axes", "sensors", PLANT, ("c.imu_offset_m[0], c.imu_offset_m[1]", "0.0, 0.0")),
    ("the joints feel the base late", "sensors", PLANT, ("end = add(scale(w, 1.5), scale(base_mean_, -0.5))", "end = w")),
    ("noise ignores the rate", "noise", PLANT, ("std::sqrt(config_.tick_hz / 2.0)", "std::sqrt(2000.0)")),
    ("a parameter without a name", "file", "sim/plant_file.h", ('    f("winding_s", c.winding_s);\n', "")),
)


def plant(evidence):
    evidence.report["profile"] = "synthetic plants, sim/gimbal_plant.h"
    mujoco, gxx, out = build.mujoco(), evidence.tool("g++"), evidence.directory
    workers = ThreadPoolExecutor(int(os.environ.get("GIMBAL_JOBS", "3")))

    def link(name, flags, mcu=MCU, sources=("tests/test_plant.cpp",)):
        files = [mcu / path for path in ("sim/gimbal_plant.cpp", *sources)] + [MCU / "core" / f"{unit}.cpp" for unit in CORE]
        evidence.run([gxx, "-std=gnu++17", "-Wall", "-Wextra", "-Werror", "-DGIMBAL_ALGORITHM_PID_VOLTAGE", *flags, *files,
                      *mujoco, "-lm", "-o", out / name])
        return out / name

    def broken(index, mutation):
        name, case, path, *edits = mutation
        copy = out / f"mutation-{index}"
        for folder in ("sim", "tests", "core", "boards/siyi_a8"):
            shutil.copytree(MCU / folder, copy / folder, ignore=shutil.ignore_patterns("__pycache__", "*.py"))
        text = (copy / path).read_text()
        for old, new in edits:
            if text.count(old) != 1:
                raise RuntimeError(f"mutation text not found once: {name}: {old}")
            text = text.replace(old, new)
        (copy / path).write_text(text)
        return evidence.run([link(f"mutation-{index}/test", ["-O2", "-Wno-unused"], copy), case], check=False)

    sanitizer = {"PATH": "/usr/bin:/bin", "ASAN_OPTIONS": "detect_leaks=1", "UBSAN_OPTIONS": "print_stacktrace=1"}
    jobs = {mode: workers.submit(link, f"test-{mode}", flags) for mode, flags in build.HOST_MODES.items()}
    mutants = [workers.submit(broken, *item) for item in enumerate(MUTATIONS)]
    for mode, job in jobs.items():
        program = job.result()
        runs = {case: workers.submit(evidence.run, [program, case], check=False, env=sanitizer) for case in CASES}
        for case, run in runs.items():
            found = evidence.collect(run.result().stdout, mode)
            evidence.check("PLANT-BUILD", f"{mode}/{case} exit status with checks", run.result().returncode == 0 and found > 0, 0,
                           run.result().returncode)
    # The one-axis model for the closed-loop tests, which do without MuJoCo.
    path = [tuple(map(float, line.split())) for line in evidence.run([jobs["optimized"].result(), "joint"]).stdout.splitlines()]
    for label, inertia, expected in (("agrees", 2e-4, True), ("with 5 % more inertia disagrees", 2.1e-4, False)):
        small, worst = Joint(inertia, damping=4e-4, high=0.1), 0.0
        for k, (angle, rate) in enumerate(path, 1):
            small.step(2e-3 if k <= 10 else 0.0, 0.01, substeps=1000)
            worst = max(worst, abs(small.angle - angle) / 0.1, abs(small.rate - rate))
        evidence.check("PLANT-SMALL", f"sim/plant.py {label}", len(path) == 40 and (worst < 2e-3) == expected, expected, worst)
    for (name, case, *_), job in zip(MUTATIONS, mutants):
        done = job.result()
        evidence.check("PLANT-NEGATIVE", f"{name} fails {case}", done.returncode == 1 and '"fail"' in done.stdout, 1, done.returncode)


if __name__ == "__main__":
    sys.exit(run_task("plant", ("PLANT-STOP", "PLANT-FRICTION", "PLANT-MOTOR", "PLANT-CABLE", "PLANT-BODIES", "PLANT-SENSORS",
                                "PLANT-SOLID", "PLANT-FILE", "PLANT-SMALL", "PLANT-BUILD", "PLANT-NEGATIVE"), plant))
