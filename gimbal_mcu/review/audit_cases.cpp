// The motor faults that an independent audit found in the core, and their siblings.
#include "rig.h"
namespace {
constexpr Motor_Load_State COLD{};
double hottest(const Rig &r) { double most = 0; for (uint32_t us : r.pointing.motor_load().hot_us) most = std::fmax(most, us * 1e-6); return most; }
const char *const AXIS[3] = {"roll", "pitch", "yaw"};
char text[160];

// A yaw motor is nearly too warm. Something interrupts it, and then it is strained again.
void heat() {
    const char *names[] = {"disarm", "lease expiry", "cleared fault", "new init", "warm reset"};
    for (Timing_Rule rule : {Timing_Rule::BENCH, Timing_Rule::FLIGHT}) for (int kind = 0; kind < 5; kind++) {
        const double limit = rule == Timing_Rule::BENCH ? 87 : 174; Rig *r = new Rig(false, rule); r->fly(4);
        Motor_Load_State warm{}; warm.hot_us[2] = uint32_t((limit - 7) * 1e6); r->pointing.restore_motor_load(warm); const uint64_t tick = r->tick;
        const auto hot = [&] { return r->pointing.motor_load().hot_us[2] * 1e-6; };
        if (kind == 0) r->pointing.disarm();
        if (kind == 1) r->run(5.1);
        if (kind == 2) { r->tamper = [](Rig &x) { x.in.calibrated_axes = 0; }; r->run(.01); r->tamper = nullptr; r->run(.01); r->pointing.clear_fault(); }
        if (kind == 3) { r->pointing.disarm(); r->run(.01); r->start(); }
        if (kind == 4) { const Motor_Load_State state = r->pointing.motor_load(); r->pointing = Pointing{}; r->start(); r->pointing.restore_motor_load(state); }
        r->run(.2); r->armed = false; r->fly(1); const double rest = (r->tick - tick) / 4000.;
        snprintf(text, sizeof text, "%s, %s: the motor only cools by the time that passed, s", limit < 100 ? "bench" : "flight", names[kind]); check(text, r->out.state == State::ACTIVE && fabs(limit - 7 - rest - hot()) < .02, limit - 7 - rest - hot());
        const double start = r->t(); double off = 0; r->plant.outside[2] = 2.4 * r->plant.gain[2];
        r->fly(20, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), [&] { if (!off && r->out.fault_bits & fault_bit(Fault::OVERLOAD)) off = r->t() - start; });
        check("  and strained again it is switched off soon, s", off > 0 && off < 7 + rest + 1, off);
        r->plant.outside = {}; r->plant.joint = {}; r->plant.rate = {}; r->run(.1); r->pointing.clear_fault(); const double before = hot(); r->run(.1); check("  and clearing the fault does not cool it", before - hot() < .11 && hot() > limit - 20, hot()); delete r;
    }
    Rig r; check("after power-up a motor counts as half way to neutral, s", fabs(hottest(r) - 57) < 1, hottest(r));
    r.fly(70); check("and is cold after a rest, s", hottest(r) == 0, hottest(r));
}

void stuck() {
    for (Timing_Rule rule : {Timing_Rule::BENCH, Timing_Rule::FLIGHT}) for (int axis = 0; axis < 3; axis++) for (int raw : {0, 4095, -1}) { // -1: a joint far beyond its stop
        const double beyond[3] = {50, 70, 178}; double most = 0; Rig r(false, rule);
        r.tamper = [=](Rig &x) { x.in.encoder.count[axis] = uint16_t(raw >= 0 ? raw : (Sim::neutral_count(axis) + int(beyond[axis] / 360 * 4096) * (axis == 0 ? -1 : 1) + 4096) % 4096); };
        r.run(3, [&] { for (float v : r.volts) most = std::fmax(most, fabs(v)); });
        snprintf(text, sizeof text, "%s encoder at %s since power-up: no voltage, and the joint is named", AXIS[axis], raw == 0 ? "0" : raw > 0 ? "4095" : "an impossible angle"); check(text, most == 0 && r.out.state != State::ACTIVE && r.pointing.status().implausible_axes == 1 << axis, most);
        r.tamper = nullptr; r.run(.1); r.pointing.clear_fault(); r.armed = false; r.run(.1); r.fly(3); check("  and it starts once the reading is good", r.out.state == State::ACTIVE && !r.out.fault_bits, r.out.fault_bits);
    }
    const double rest[3][2] = {{-30, 30}, {-135, 45}, {-170, 170}}; // where a limp camera may lie: on its stops, and sunk in by 2 degrees
    for (int axis = 0; axis < 3; axis++) for (double at : rest[axis]) {
        Rig r; r.auto_arm = false; const double deg = at + (at > 0 ? 2 : -2); r.plant.joint[axis] = deg * D; r.run(.3, [&] { r.plant.joint[axis] = deg * D; r.plant.rate = {}; }); r.auto_arm = true; double most = 0;
        r.fly(8, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), [&] { most = std::fmax(most, fabs(r.plant.joint[axis]) / D); });
        snprintf(text, sizeof text, "a limp camera with %s at %.0f deg starts and comes in", AXIS[axis], deg); check(text, r.out.state == State::ACTIVE && !r.out.fault_bits && fabs(r.plant.joint[axis]) < 5 * D, r.plant.joint[axis] / D);
    }
}

// Every stored limit, on every path by which a target can move.
void limits() {
    for (int axis : {1, 2}) for (double accel : {10., 30.}) for (int path = 0; path < 3; path++) {
        Rig r; r.accel = accel * D; r.start(); r.fly(3); const double from = axis == 1 ? r.plant.elevation() : r.plant.joint[2]; const double to = -20 * D;
        const Command c = path == 1 ? order(Mode::RATE, 1 << axis, axis == 1 ? 2 : 0, 0, to, to) : order(path == 2 ? Mode::RECENTER : Mode::ANGLE, path == 2 ? 7 : 1 << axis, path == 2 ? 0 : (axis == 1 ? 2 : 0), 0, to, to);
        if (path == 2) { r.fly(6, order(Mode::ANGLE, 1 << axis, axis == 1 ? 2 : 0, 0, to, to)); }
        const double start = path == 2 ? (axis == 1 ? r.plant.elevation() : r.plant.joint[2]) : from; double speed = 0, gain = 0, past = start, last = 0; long n = 0;
        r.fly(4, c, [&] { if (++n % 400) return; const double now = axis == 1 ? r.plant.elevation() : r.plant.joint[2], v = (now - past) / .1; gain = std::fmax(gain, fabs(v - last) / .1); speed = std::fmax(speed, fabs(v)); past = now; last = v; });
        snprintf(text, sizeof text, "%s %s at %.0f deg/s^2: never more, deg/s^2", AXIS[axis], path == 0 ? "angle" : path == 1 ? "speed" : "recentre", accel); check(text, gain < 1.45 * accel * D && speed > 5 * D, gain / D);
    }
    for (int axis : {1, 2}) for (int path : {0, 1}) {
        Rig r; r.rate = 8 * D; r.start(); r.fly(3); double speed = 0, past = axis == 1 ? r.plant.elevation() : r.plant.joint[2]; long n = 0;
        r.fly(4, order(path ? Mode::RATE : Mode::ANGLE, 1 << axis, axis == 1 ? 2 : 0, 0, -60 * D, -60 * D), [&] { if (++n % 400) return; const double now = axis == 1 ? r.plant.elevation() : r.plant.joint[2]; speed = std::fmax(speed, fabs(now - past) / .1); past = now; });
        snprintf(text, sizeof text, "%s %s at 8 deg/s: never faster, deg/s", AXIS[axis], path ? "speed" : "angle"); check(text, speed < 9 * D && speed > 7 * D, speed / D);
    }
}

// The board throws impossible steps away and marks them as not valid. The core must neither obey nor trust such a line.
void jump() {
    for (bool board : {false, true}) for (int good : {2, 4, 8}) for (int axis = 0; axis < 3; axis++) { // one reading in `good` is right
        Rig r; r.fly(3); double most = 0; const double at = r.plant.joint[axis]; const uint64_t from = r.tick;
        r.tamper = [=](Rig &x) { if ((x.tick - from) % good == 0) return; if (board) x.in.encoder.valid_axes &= uint8_t(~(1 << axis)); else x.in.encoder.count[axis] ^= 512; };
        r.run(.5, [&] { most = std::fmax(most, fabs(r.plant.joint[axis] - at)); });
        snprintf(text, sizeof text, "%s: 1 reading in %d is right, the others %s: a fault unless half are good, sensor", AXIS[axis], good, board ? "marked" : "wrong"); check(text, (good == 2) == !r.out.fault_bits && most < 2 * D, r.pointing.status().sensor_faults);
    }
    for (bool board : {false, true}) { Rig r; r.fly(3); r.tamper = [=](Rig &x) { if (x.tick % 40 < 34) return; if (board) x.in.encoder.valid_axes = 0; else for (auto &c : x.in.encoder.count) c ^= 512; }; r.fly(2); check("short bursts of wrong readings are no fault", !r.out.fault_bits, r.out.fault_bits); }
}
}
int main(int n, char **v) {
    const auto want = [&](const char *name) { return n < 2 || !strcmp(v[1], name); };
    if (want("heat")) heat(); if (want("stuck")) stuck(); if (want("limits")) limits(); if (want("jump")) jump();
    return failures != 0;
}
