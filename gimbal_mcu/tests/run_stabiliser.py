"""Build and test the stabiliser and record evidence.

--list prints its independent units, --only UNIT runs one of them, and without options all run.

GIMBAL_JOBS sets how many processes run at once (default 4, to leave a shared machine usable).
The instruction count needs Unicorn in GIMBAL_MCU_PYTHON. Without it the result is "blocked", never "pass".
"""
from concurrent.futures import ThreadPoolExecutor
import json
import os
import random
import re
import shutil
import subprocess
import sys
import threading

from gimbal_mcu.tests import build, stabiliser_margins
from gimbal_mcu.tests.evidence import Blocked, run_task

MCU = build.MCU
CORE = ("kinematics", "imu", "estimator", "sensor_guard", "vehicle_aid", "stabiliser")
# Everything from ArduPilot's bytes to the motor voltage.
CHAIN = ("controller", "monitor", "pid_voltage", "profile", "trajectory", "pointing")
POINTING_CASES = ("hold-mavlink-upright", "hold-mavlink-inverted", "hold-siyi-upright", "hold-siyi-inverted",
                  "directions", "refusals", "losses", "reach", "travel", "streams", "lease", "speeds", "forces", "wiring", "inhibits")
VOLTAGE = "-DGIMBAL_ALGORITHM_PID_VOLTAGE"
CASES = ("kinematics", "rates", "imu", "estimator", "aiding", "modes", "follow", "still", "faults", "stuck", "limits")
REPLAY_PYTHON = os.environ.get("GIMBAL_MCU_PYTHON", sys.executable)
SANITIZER = {"env": {"PATH": "/usr/bin:/bin", "ASAN_OPTIONS": "detect_leaks=1", "UBSAN_OPTIONS": "print_stacktrace=1",
                     **{k: v for k, v in os.environ.items() if k == "GIMBAL_NEUTRAL"}}}
# Encoder neutrals of simulated units, besides the default in sim/neutral.h. The first lie next to the
# count's turn past zero, the second change with every run.
NEUTRALS = ("15,4080,2048", ",".join(str(random.randrange(4096)) for _ in range(3)))
# Control is a 4 kHz task that the 10 kHz motor tick interrupts. With up to 40 us in each motor tick
# it answers within 120 + 3 * 40 = 240 us of its 250 us. This limit includes flash wait states.
TICK_BUDGET_US = 120.0
REVIEW = ("defects", "regressions", "reversed", "loop", "longrun 0.05", "healthy_start",
          "estimator_cases", "pointing_cases", "status", "envelope 1 30", "envelope 31 30", "envelope 400 30 i", "load_cases", "audit_cases", "control_cases", "properties")
REVIEW2 = ("mismatch", "scale_step 1.022 0", "scale_step .978 0", "scale_step .975 1", "reject .97", "reject 1.0", "rollout 0",
           "wrong_horizon 1.0 8 0", "wrong_horizon 1.008 8 0", "wrong_horizon 1.008 8 1", "start_moving", "orbit 1 2", "orbit 1 12", "orbit 0 2", "orbit 0 12", "pause",
           "hold_level", "queue", "opposed 1 300")
REVIEW_PROGRAMS = {program.split()[0] for program in REVIEW}
# Everything else in review/. A file in neither list fails the run.
REVIEW_OTHERS = {"timing.py",  # run below
                 "build.sh", "rig.h", "own_plant.h",                          # used by the programs
                 "arm.sh"}                                                    # builds an image for timing.py by hand
# Declared plant range: joint acceleration per volt, rad/s^2 per V. SYNTHETIC, see sweep_stabiliser.cpp.
DECLARED = {"pitch": (50, 400), "roll": (20, 200), "yaw": (20, 200)}
ALLOWED_UNDEFINED = re.compile(r"(round|sin|cos|tan|asin|atan2|fmin|fmax|fabs|copysign|sqrt)f|mem(cpy|set|move)|__aeabi_(mem\w+|uldivmod|ul2f)|_ZNK?6Gimbal.*|sim_a8_\w+")

# name, file, old text, new text, test case that must fail
MUTATIONS = (
    ("flipped sign", "stabiliser.cpp", "q_v_[i] = allowed * (i == ROLL ? u : -u);", "q_v_[i] = allowed * u;", "modes"),
    ("swapped axes", "kinematics.h", "joint_rads[PITCH] = camera_rads.x + trig.sin_roll * yaw_rads;\n    joint_rads[ROLL]",
     "joint_rads[ROLL] = camera_rads.x + trig.sin_roll * yaw_rads;\n    joint_rads[PITCH]", "modes"),
    ("swapped gyro map", "imu.cpp", "static_cast<float>(raw.gyro[0]), -static_cast<float>(raw.gyro[2])",
     "-static_cast<float>(raw.gyro[2]), static_cast<float>(raw.gyro[0])", "modes"),
    ("missing roll guard", "kinematics.h", "MIN_COS_ROLL = 0.5f", "MIN_COS_ROLL = 0.0001f", "kinematics"),
    ("early validity", "estimator.h", "CONVERGE_MS = 200", "CONVERGE_MS = 1", "estimator"),
    ("no stuck IMU check", "sensor_guard.h", "IMU_FROZEN_MS = 50", "IMU_FROZEN_MS = 5000", "faults"),
    ("no encoder jump check", "sensor_guard.h", "JUMP_COUNTS = 64", "JUMP_COUNTS = 2048", "faults"),
    ("limit ignored by integral", "stock_pid.h", "external_limit < gains_.integral_limit ? external_limit : ", "", "limits"),
    ("horizon bits dropped by the adapter", "../protocols/adapter.h", "out.earth_axes = in.earth_axes;", "out.earth_axes = 0;", "directions"),
    ("earth target taken as joint target", "pointing.cpp", "return Command_Result::BAD_FRAME;", "return Command_Result::ACCEPTED;", "refusals"),
    ("heading accepted without a vehicle", "pointing.cpp", "return Command_Result::NO_HEADING;", "return Command_Result::ACCEPTED;", "refusals"),
    ("attitude not checked", "pointing.cpp", "return Command_Result::NO_ATTITUDE;", "return Command_Result::ACCEPTED;", "refusals"),
    ("heading sign", "pointing.cpp", "goal.yaw_rad = -side * command", "goal.yaw_rad = side * command", "directions"),
    ("no joint limits", "stabiliser.cpp", "return feedback_rad + (wanted < low ? low : high) - joint;", "return target_rad;", "reach"),
    ("upright travel for an inverted gimbal", "../protocols/types.h", "mounting == Mounting::INVERTED ? Travel", "false ? Travel", "travel"),
    ("limit not reported", "../protocols/link.cpp", "beyond |= bit;", "", "travel"),
    ("lease lost by refusals", "controller.cpp", "output.command_result == pointing_->frame_result", "false", "losses"),
    ("expired rate goes on", "pointing.cpp", "now_us >= controller_.motion_expiry_us()", "false", "regressions expired-rate"),
    ("inverted heading report", "pointing.cpp", "inverted() ? stabilised_.heading_rad + PI_F", "inverted() ? stabilised_.heading_rad", "regressions heading-report"),
    ("no overload limit for the sum", "stabiliser.cpp", "roll + pitch + yaw > 10.0f", "false", "regressions overload"),
    ("no overload limit for one axis", "stabiliser.cpp", "yaw > 4.5f", "false", "regressions overload"),
    ("railed gyro used", "stabiliser.cpp", "input.imu_valid && !guard_.gyro_on_rail()", "input.imu_valid", "regressions railed-gyro"),
    ("rail does not end the gyro loops", "stabiliser.cpp", "if (guard_.gyro_railed() && !faults_)", "if (false)", "regressions attitude-loss"),
    ("braking taken for a reversed motor", "monitor.cpp", "STARTUP_OPPOSED_SLOWING = 0.05f", "STARTUP_OPPOSED_SLOWING = 0.5f", "healthy_start"),
    ("held joint taken for a dead encoder", "sensor_guard.cpp", "if (m.held_axes & axis_bit(i)) {", "if (false) {", "regressions held-encoder"),
    ("dead encoder taken for a held joint", "sensor_guard.cpp", "!(m.near_stop_axes & axis_bit(i)))) &&", "!((m.near_stop_axes | m.held_axes) & axis_bit(i)))) &&", "regressions held-encoder"),
    ("follow excuses a stuck count in a move", "sensor_guard.cpp", "fabsf(m.yaw_target_rad - f.yaw_target_rad) < 0.1f", "true", "regressions stuck-encoder"),
    ("refused takeover renews the lease", "controller.cpp", "(command.takeover && command.source == Source::VEHICLE)", "command.takeover", "defects lease"),
    ("small opposed demand ignored before proof", "monitor.cpp", "load < STARTUP_OPPOSED_DEMAND || (small && proven_)", "small", "review2/opposed 301 300"),
    ("refused clear disturbs flight", "pointing.cpp", "    if (!controller_.clear_fault()) {", "    stabiliser_.clear_faults();\n    if (!controller_.clear_fault()) {", "defects clear"),
    ("heading lost in a knock", "stabiliser.cpp", "returning_ = !config_.stock_heading;", "returning_ = false;", "regressions knock-heading"),
    ("heading aid trusts an old message", "vehicle_aid.cpp", "if (!current) {", "if (false) {", "pointing_cases"),
    ("sideways force taken for gravity", "estimator.cpp", "steep * greater(turning, shaken)", "0.0f", "estimator_cases"),
    ("long turn forgets the horizon", "estimator.cpp", "SPEED_MAX = 80.0f", "SPEED_MAX = 1.0f", "estimator_cases"),
    ("start-up in acceleration is sure", "estimator.cpp", "const bool sure = stock_ ||", "const bool sure = true ||", "estimator_cases"),
    ("never sure on a scaled accelerometer", "estimator.cpp", "unsure_ && still_ms_ >= STILL_MS", "false", "estimator_cases"),
    ("any pause in flight is fatal", "controller.cpp", "profile_.timing == Timing_Rule::BENCH || elapsed_us", "true || elapsed_us", "pointing_cases"),
    ("bench allows a pause", "controller.cpp", "profile_.timing == Timing_Rule::BENCH || elapsed_us", "elapsed_us", "pointing_cases"),
    ("pauses never add up", "controller.cpp", "if (lost_us_ > FLIGHT_LOST_MAX_US) {", "if (false) {", "pointing_cases"),
    ("drives on right after a pause", "controller.cpp", "pause_left_us_ = FLIGHT_GOOD_US;", "pause_left_us_ = 0;", "pointing_cases"),
    ("free yaw with a dead encoder turns on", "stabiliser.cpp", "guard_.yaw_adrift() ? 0.0f", "false ? 0.0f", "regressions held-yaw-encoder"),
    ("heading counts turns", "stabiliser.cpp", "goal_heading_ = wrap_turns(goal.yaw_rad)", "goal_heading_ = goal.yaw_rad + 20.0f", "defects turns"),
    # The second review's rules. Each case is a program of review2/ with its arguments.
    ("a pause is an encoder jump", "sensor_guard.cpp", "!(flight_ && elapsed_us > GAP_US)", "true", "review2/pause"),
    ("any sensor doubt stops the motors", "sensor_guard.cpp", "if (!flight_) {\n        return faults;", "if (true) {\n        return faults;", "regressions sensor-doubt"),
    ("bench overload as slow as stock", "motor_load.h", "&rules->flight : &rules->bench", "&rules->flight : &rules->flight", "load_cases"),
    ("strong drive never reduced", "motor_load.h", "strong_us >= limits_->strong_us;", "false;", "load_cases"),
    ("strong drive forgets nothing", "motor_load.h", "total_us > elapsed_us ? total_us - elapsed_us : 0U", "total_us", "load_cases"),
    ("a new session cools the motors", "controller.cpp", "const Motor_Load load = load_;", "const Motor_Load load{};", "audit_cases heat"),
    ("a new object cools the motors", "pointing.cpp", "const Motor_Load load = controller_.load();", "const Motor_Load load{};", "audit_cases heat"),
    ("arms with a lifeless encoder", "stabiliser.cpp", "guard_.lifeless(i) ||", "", "audit_cases stuck"),
    ("arms with a joint beyond its stop", "stabiliser.cpp", "BEYOND = 114.0f", "BEYOND = 4096.0f", "audit_cases stuck"),
    ("stored acceleration ignored", "pointing.cpp", "lesser(axis.accel_max_radss, config.accel_max_radss[i])", "config.accel_max_radss[i]", "audit_cases limits"),
    ("stored acceleration ignored by a speed order", "stabiliser.cpp", "ramp(stick_yaw_, yaw_now, config_.accel_max_radss[YAW] * STICK_STEP)", "yaw_now", "audit_cases limits"),
    ("a good reading clears a bad line", "sensor_guard.cpp", "counter ? static_cast<uint16_t>(counter - 1U) : uint16_t{0}", "0", "audit_cases jump"),
    ("any joint at its limit hides a stopped encoder", "stabiliser.cpp", "|| speed[i] < SENT_RADS)", "|| true)", "control_cases frozen"),
    ("kinds of bad readings counted apart", "sensor_guard.cpp", "encoder_bad_[i], bad || jump,", "encoder_bad_[i], bad,", "control_cases mixed"),
    ("load of one voltage in four", "pointing.cpp", "controller_.applied(input.time_us, applied_v_);", "if (tick_ % 4U == 0) { controller_.applied(input.time_us, applied_v_); }", "control_cases heat"),
    ("a probe ignores the load limit", "controller.h", "return load_.limit_v(axis, axis_[axis].monitor.undegraded_limit());", "return axis_[axis].monitor.undegraded_limit();", "control_cases probe"),
    ("the last owner's heading survives a takeover", "stabiliser.cpp", "slew_yaw_ = stick_yaw_ = 0.0f;\n        heading_goal_ = false;", "slew_yaw_ = stick_yaw_ = 0.0f;", "control_cases takeover"),
    ("a refused takeover leaves the old motion", "pointing.cpp", "if (command && active && output.lease_source != owner && moving_axes_)", "if (false)", "lease"),
    ("no supervision at 1 kHz", "stabiliser.cpp", "    if (tick_ % ticks_per_ms_ == ticks_per_ms_ - 1U) {", "    if (ticks_per_ms_ > 1 && tick_ % ticks_per_ms_ == ticks_per_ms_ - 1U) {", "control_cases one-khz"),
    ("a locked heading keeps whole turns", "stabiliser.cpp", "                find_heading();\n", "", "control_cases turns"),
    # The five faults of the third review, and the rules that must find each of them.
    ("a deselected axis coasts on", "stabiliser.cpp", "slew_pitch_ = stick_pitch_ = 0.0f;", "slew_pitch_ = 0.0f;", "properties 1 20"),
    ("LEVEL ignores the neutral pose", "stabiliser.cpp", "        slew_in_level(mode);\n", "", "properties 1 100"),
    ("no last ceiling for the state", "pointing.cpp", "return lesser(controller_.ceiling(axis), stabilised_.ceiling_v);", "return controller_.ceiling(axis);", "properties 1 20"),
    ("evidence outlives its condition", "lasting.h", "            us_ = 0;\n", "", "properties 1 20"),
    ("a pause leaves a trial running", "monitor.cpp", "        interrupt();\n", "", "properties 250 20"),
    ("strong correction for 10 s after the start", "estimator.h", "SETTLE_MS = 1000", "SETTLE_MS = 10000", "control_cases bank"),
    ("overload never stops", "controller.cpp", "load_.off() ? fault_bit(Fault::OVERLOAD) : 0U", "0U", "load_cases"),
    ("overload skips the neutral pose", "pointing.cpp", "if (output.recentre) {", "if (false) {", "load_cases"),
    ("still yaw is a stuck encoder", "sensor_guard.cpp", "if (follows && flight_ && stuck) {", "if (false) {", "review2/orbit 0 12 0"),
    ("turned while held is a stuck encoder", "sensor_guard.cpp", "((resumed || paused) && flight_)", "false", "review2/start_moving"),
    ("accelerometer's rest value fixed", "estimator.cpp", "reference_g_ = within(reference_g_ + gain", "reference_g_ = within(reference_g_ + 0.0f * gain", "estimator_cases"),
    ("wrong horizon never believed wrong", "estimator.cpp", "belief_ += dt_s * (wrong - belief_);", "belief_ = 0.0f;", "estimator_cases"),
    ("stop forgets LEVEL's target", "stabiliser.cpp", "(limited & axis_bit(PITCH))", "(state_ != Stabiliser_State::LEVEL && (limited & axis_bit(PITCH)))", "review2/hold_level"),
    ("vibration pulls the horizon", "estimator.cpp", "stock_ || starting || mean_norm_ < 0.5f ? length", "true ? length", "estimator_cases"),
    ("trials thrown against the stop", "monitor.cpp", "if (known_ && (at_limit ||", "if (false && (at_limit ||", "control_cases outward"),
    ("doubt hidden when the attitude is lost", "pointing.cpp", "horizon_degraded = stabilised_.attitude_degraded;", "horizon_degraded = known && stabilised_.attitude_degraded;", "control_cases reported"),
    ("lost gyro leaves the camera where it was", "stabiliser.cpp", "holding_ && !guard_.gyro_lost();", "holding_;", "control_cases railed"),
    ("runaway hidden by its own railed gyro", "sensor_guard.cpp", "if (astray || !gyro_railed()) {", "if (!gyro_railed()) {", "stuck"),
    ("dead encoder missed without a gyro", "sensor_guard.cpp", "|| (gyro_lost() && astray));", ");", "control_cases encoder"),
    ("starts with a railed gyro", "pointing.cpp", "stabilised_.faults || unfit ?", "stabilised_.faults ?", "control_cases railed"),
    ("known motor tried once", "monitor.cpp", "WRONG_MAX = 4", "WRONG_MAX = 1", "control_cases jerk"),
    ("a joint at its limit is a stuck encoder", "stabiliser.cpp", "if (limited_axes_ && ((limited_axes_ & axis_bit(i)) || speed[i] < SENT_RADS)) {", "if (false) {", "control_cases waiting"),
    ("speed of a carried joint is a runaway", "controller.cpp", "faults |= !carried ? beyond : runaway ? driven : 0U;", "faults |= beyond;", "regressions violent-knock"),
    ("lost attitude recentres", "stabiliser.cpp", "resume_ = !config_.stock_heading;", "resume_ = false;", "regressions attitude-loss"),
    ("yaw during a pause lost", "stabiliser.cpp", "yaw_turned_ + yaw_step;", "yaw_step;", "review2/pause"),
    ("refused command wins the queue", "pointing.cpp", "return command.source == held_.lease_source ||", "return true ||", "review2/queue"),
    ("reversed motor called known at once", "monitor.cpp", "moved_rad_ >= KNOWN_TRAVEL_RAD && now_us - started_us_ >= KNOWN_US", "true", "review2/opposed 1 300"),
)


class Builds:
    """Programs that several units use. The first unit that needs one builds it, the others wait."""

    def __init__(self):
        self.locks, self.made, self.guard = {}, {}, threading.Lock()

    def get(self, name, make):
        with self.guard:
            lock = self.locks.setdefault(name, threading.Lock())
        with lock:
            if name not in self.made:
                self.made[name] = make()
            return self.made[name]


def units(evidence=None):
    """{name: function} of all independent pieces of this test. Nothing runs here, so evidence may be missing
    when only the names are wanted. Each piece builds what it needs."""
    out = evidence and evidence.directory
    builds, found = Builds(), {}

    def link(name, flags, sources):
        target = out / name
        objects = []
        for source in [MCU / "core" / f"{unit}.cpp" for unit in CORE]:
            objects.append(out / f"{name}-{source.stem}.o")
            evidence.run([evidence.tool("g++"), *build.CXX_FLAGS, *build.WARNINGS, *flags, "-c", source, "-o", objects[-1]])
        tail = [MCU / path for path in ("sim/gimbal_plant.cpp", *sources)]
        evidence.run([evidence.tool("g++"), "-std=gnu++17", "-Wall", "-Wextra", "-Werror", *flags, *objects, *tail, *build.mujoco(), "-lm", "-o", target])
        return target

    def link_chain(name, flags, mcu, strict=True):
        """Links, controller, stabiliser and plant in one program."""
        mujoco = build.mujoco()
        gxx = evidence.tool("g++")
        place = out / f"{name}.d"
        place.mkdir()
        objects = []
        checked = [mcu / "core" / f"{unit}.cpp" for unit in (*CORE, *CHAIN)] + [mcu / "boards/sim_a8_voltage/profile.cpp"]
        others = [*sorted((mcu / "protocols").glob("*.cpp")), mcu / "sim/gimbal_plant.cpp", mcu / "tests/test_pointing.cpp"]
        for source in [*checked, *others]:
            objects.append(place / f"{source.parent.name}-{source.stem}.o")
            warnings = [*build.CXX_FLAGS, *build.WARNINGS] if strict and source in checked else ["-std=gnu++17", "-Wall", "-Wextra"]
            evidence.run([gxx, *warnings, *flags, VOLTAGE, "-I", MCU.parent / "include", *mujoco[:2], "-c", source, "-o", objects[-1]])
        evidence.run([gxx, *flags, *objects, *mujoco, "-lm", "-o", out / name])
        return out / name

    def link_review(name, mcu, target, folder="review"):
        evidence.run(["env", f"MCU={mcu}", "sh", MCU / "review/build.sh", mcu / f"{folder}/{name}.cpp", target])
        return target

    def program(mode):
        return builds.get(f"test-{mode}", lambda: link(f"test-{mode}", build.HOST_MODES[mode], ["tests/test_stabiliser.cpp"]))

    def chain(mode):
        return builds.get(f"pointing-{mode}", lambda: link_chain(f"pointing-{mode}", build.HOST_MODES[mode], MCU))

    # Every program in the review folders is in a list
    def review_lists():
        names = {path.name for path in (MCU / "review").iterdir() if path.is_file()}
        left_out = sorted(names - REVIEW_OTHERS - {f"{name}.cpp" for name in REVIEW_PROGRAMS})
        left_out += sorted({path.stem for path in (MCU / "review2").glob("*.cpp")} - {program.split()[0] for program in REVIEW2})
        evidence.check("STAB-REVIEW", "every review program is run", not left_out, [], left_out)
    found["review-lists"] = review_lists

    def review(text, folder):
        name, *options = text.split()
        target = out / "-".join([folder, *text.split()])  # one each, since a program may run twice
        done = evidence.run([link_review(name, MCU, target, folder), *options], check=False)
        failed = [line for line in done.stdout.splitlines() if line.startswith("FAIL")]
        evidence.check("STAB-REVIEW", f"{folder}/{text}: {done.stdout.count('pass ')} checks",
                       done.returncode == 0 and "pass " in done.stdout and not failed, [], failed or done.returncode)
    for folder, programs in (("review", REVIEW), ("review2", REVIEW2)):
        for text in programs:
            found[f"{folder} {text}"] = lambda t=text, f=folder: review(t, f)

    # Unit and closed-loop cases in both builds, the optimized one also with other encoder neutrals
    def run_case(target, mode, case):
        runs = [(mode, {})]
        if mode == "optimized":
            runs += [(f"neutral {counts}", {"GIMBAL_NEUTRAL": counts}) for counts in NEUTRALS]
        for variant, extra in runs:
            done = evidence.run([target(mode), case], check=False, env={**SANITIZER["env"], **extra})
            count = evidence.collect(done.stdout, variant)
            evidence.check("STAB-BUILD", f"{variant}/{case} exit status with checks", done.returncode == 0 and count > 0, 0, done.returncode)
    for mode in build.HOST_MODES:
        for target, cases in ((program, CASES), (chain, POINTING_CASES)):
            for case in cases:
                found[f"{mode} {case}"] = lambda t=target, m=mode, c=case: run_case(t, m, c)

    # Random plants in the declared range
    def sweep(target, what, first, count):
        done = evidence.run([*target(), first, count], check=False)
        plants = [json.loads(line) for line in done.stdout.splitlines()]
        evidence.check("STAB-SWEEP", f"{what} {first} to {first + count - 1}", len(plants) == count and all(p["pass"] for p in plants),
                       count, sum(p["pass"] for p in plants))
    for first in range(0, 120, 20):
        found[f"sweep {first}"] = lambda f=first: sweep(
            lambda: [builds.get("sweep", lambda: link("sweep", ["-O2"], ["tests/sweep_stabiliser.cpp"]))], "synthetic plants", f, 20)
    for first in range(0, 40, 8):
        found[f"chain-sweep {first}"] = lambda f=first: sweep(
            lambda: [chain("optimized"), "sweep"], "the whole chain on synthetic plants", f, 8)

    def margins():
        for axis, (low, high) in DECLARED.items():
            for delay in (0, 1, 2):
                bottom, top = stabiliser_margins.window(axis, delay)
                evidence.check("STAB-MARGIN", f"{axis} linear loop, {delay} extra ticks of delay, 1.9 dB inside the stable window",
                               bottom * 1.244 < low and high * 1.244 < top, f"{low} to {high}", f"{bottom:.1f} to {top:.0f}")
    found["margins"] = margins

    def arm_unit():
        arm(evidence)
    found["arm"] = arm_unit

    # Broken versions, which a test case must notice
    def mutant(index, mutation):
        label, name, old, new, case = mutation
        copy = out / f"mutation-{index}"
        shutil.copytree(MCU, copy, ignore=shutil.ignore_patterns("__pycache__"))
        path = copy / "core" / name
        text = path.read_text()
        if text.count(old) != 1:
            raise RuntimeError(f"mutation text not found once: {label}")
        path.write_text(text.replace(old, new))
        # Warnings are not the subject here, so the edited copy is built without them.
        everything = [copy / "core" / f"{unit}.cpp" for unit in CORE] + [copy / "sim/gimbal_plant.cpp"]

        def simple(kind, flags, source):
            evidence.run([evidence.tool("g++"), "-std=gnu++17", *flags, *everything, copy / "tests" / source, *build.mujoco(), "-lm", "-o", copy / kind])
            return copy / kind
        words = case.split()
        reviewed = words[0] in REVIEW_PROGRAMS or words[0].startswith("review2/")
        if words[0].startswith("review2/"):
            target = link_review(words[0][8:], copy, copy / "test", "review2")
        elif reviewed:
            target = link_review(words[0], copy, copy / "test")
        elif case in POINTING_CASES:
            target = link_chain(f"mutant-{index}", ["-O2"], copy, strict=False)
        else:
            target = simple("test", ["-O2"], "test_stabiliser.cpp")
        done = evidence.run([target, *(words[1:] if reviewed else words)], check=False)
        evidence.check("STAB-NEGATIVE", f"{label} fails the {case} tests",
                       done.returncode == 1 and ("FAIL" if reviewed else '"fail"') in done.stdout, 1, done.returncode)
        shutil.rmtree(copy)
    for index, mutation in enumerate(MUTATIONS):
        found[f"mutant {mutation[0]}"] = lambda i=index, m=mutation: mutant(i, m)

    return {re.sub(r"[^A-Za-z0-9.]+", "-", name).strip("-"): function for name, function in found.items()}


def stabiliser(evidence, only=None):
    evidence.report.update(profile="synthetic plants, sim/gimbal_plant.h", algorithm="stabiliser, stock 0.4.9 gains")
    everything = units(evidence)
    if only:
        everything[only]()
        # run_all.py joins these over all units
        print("JOINT", json.dumps({"ids": sorted({c["id"] for c in evidence.checks}), "want": {"ids": sorted(REQUIRED)}}))
        return
    blocked = []
    with ThreadPoolExecutor(int(os.environ.get("GIMBAL_JOBS", "4"))) as workers:
        jobs = {name: workers.submit(function) for name, function in everything.items()}
    for name, job in jobs.items():
        error = job.exception()
        if isinstance(error, Blocked):
            blocked.append(error)
        elif error:
            raise RuntimeError(f"{name}: {error}")
    if blocked:
        raise blocked[0]


def arm(evidence):
    out = evidence.directory / "arm"
    out.mkdir()
    gxx = build.arm_tool(evidence, "g++")
    objects = []
    for source in [*(MCU / "core" / f"{unit}.cpp" for unit in (*CORE, *CHAIN)), MCU / "boards/sim_a8_voltage/profile.cpp", MCU / "tests/stabiliser_fixture.cpp"]:
        objects.append(out / f"{source.parent.name}-{source.stem}.o")
        evidence.run([gxx, *build.CXX_FLAGS, *build.WARNINGS, *build.ARM_FLAGS, "-O2", VOLTAGE, "-c", source, "-o", objects[-1]])
    undefined = {line.split()[-1] for obj in objects[:-1]
                 for line in evidence.run([build.arm_tool(evidence, "nm"), "-u", obj]).stdout.splitlines()}
    extra = sorted(name for name in undefined if not ALLOWED_UNDEFINED.fullmatch(name))
    evidence.check("STAB-PORTABLE", "core needs only single precision maths and memory copies", not extra, [], extra)
    elf = out / "stabiliser.elf"
    evidence.run([gxx, *build.ARM_FLAGS, "-nostartfiles", "--specs=nosys.specs", "--specs=nano.specs", "-Wl,--gc-sections",
                  "-Wl,-n", "-T", MCU / "tests/link_fixture.ld", *objects, "-lm", "-o", elf])
    size = evidence.run([build.arm_tool(evidence, "size"), elf]).stdout.splitlines()[1].split()
    evidence.report["resources"].append({"flash_bytes": int(size[0]) + int(size[1]), "ram_bytes": int(size[1]) + int(size[2])})
    if subprocess.run([REPLAY_PYTHON, "-c", "import unicorn"], capture_output=True).returncode:
        raise Blocked(f"instructions not counted: {REPLAY_PYTHON} has no Unicorn")
    done = evidence.run([REPLAY_PYTHON, "-B", MCU / "tests/count_instructions.py", elf, build.ARM + "objdump"])
    cost = json.loads(done.stdout)
    evidence.report["resources"].append(cost)
    done = evidence.run([REPLAY_PYTHON, "-B", MCU / "review/timing.py", elf, build.ARM + "objdump"])
    cost["worst_us_by_phase"] = {line.split(", ")[1].split(":")[0]: json.loads(line.split(": ")[1])
                                 for line in done.stdout.splitlines() if line.startswith("worst us by")}
    slowest = max(max(phases) for phases in cost["worst_us_by_phase"].values())
    evidence.check("STAB-TIME", "estimated worst tick at 144 MHz with flash wait states, us",
                   slowest <= TICK_BUDGET_US, TICK_BUDGET_US, slowest)
    print("cost:", json.dumps({**cost, "flash_bytes": int(size[0]) + int(size[1]), "ram_bytes": int(size[1]) + int(size[2])}))


REQUIRED = ("STAB-KINEMATICS", "STAB-RATES", "STAB-IMU", "STAB-ESTIMATOR", "STAB-AIDING",
            "STAB-MODES", "STAB-FALSE-TRIP", "STAB-FAULT", "STAB-LIMIT", "STAB-BUILD", "STAB-SWEEP",
            "STAB-MARGIN", "STAB-NEGATIVE", "STAB-PORTABLE", "STAB-TIME", "STAB-REVIEW", "POINT-RI-02", "POINT-FRAME",
            "POINT-REFUSE", "POINT-LOSS", "POINT-LIMIT")


def main():
    if sys.argv[1:] == ["--list"]:
        print("\n".join(units()))
        return 0
    if sys.argv[1:2] == ["--only"]:    # one unit. The required checks are then a matter of all units together
        if sys.argv[2] not in units():
            sys.exit(f"no unit {sys.argv[2]}")
        return run_task("stabiliser", (), lambda evidence: stabiliser(evidence, sys.argv[2]))
    return run_task("stabiliser", REQUIRED, stabiliser)


if __name__ == "__main__":
    sys.exit(main())
