// A healthy gimbal over the whole flight envelope: its motors must never go off.
// envelope FIRST RUNS [v]   prints each stop, each run worse than stock, and a summary.
#include "rig.h"
struct Case {
    bool inv, aided, lock; double bank, speed, scale, friction, damping, gain[3], amp[3], rate[3], phase[3], vib, vib_hz, push, pan, bias[3]; int pauses, pause_ms; unsigned seed; double take_off;
    explicit Case(int s) { std::mt19937 g(77001u + unsigned(s) * 7919u); auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); }; auto L = [&](double a, double b) { return std::exp(U(std::log(a), std::log(b))); };
        take_off = s % 4 ? 6 : 0; seed = g(); inv = g() & 1; aided = g() & 1; lock = g() & 1; bank = (g() & 1 ? 1 : -1) * U(0, 60); if (g() % 4 == 0) bank = 0; speed = U(8, 30); scale = U(.97, 1.03); friction = L(.5, 12); damping = U(.2, 3);
        gain[ROLL] = L(25, 200); gain[PITCH] = L(50, 400); gain[YAW] = L(25, 200);
        for (int i = 0; i < 3; i++) { amp[i] = U(0, i == 2 ? 30 : 12); rate[i] = L(2, 200); if (g() % 3 == 0) amp[i] = .5; phase[i] = U(0, 6.28); bias[i] = U(-.3, .3); }
        vib = g() % 2 ? L(.05, 2) : 0; vib_hz = U(45, 210); push = g() % 3 ? 0 : U(0, .3); pan = g() % 2 ? 0 : U(-60, 60); pauses = g() % 3 ? 0 : 1 + int(g() % 6); pause_ms = 2 + int(g() % 46); }
    // The motors start at 6 s, but in every fourth run they already ran at power-up.
    // Turns from 15 to 65 s, then rests. Pushes from 75 to 80 s, and brakes after that.
    std::function<Own::Vehicle(double)> flight() const { Case c = *this; double yaw = 0, before = 0; return [=](double t) mutable { Own::Vehicle q{}; auto f = [](double x) { x = std::fmax(0, std::fmin(1, x)); return x * x * (3 - 2 * x); };
        const double b = c.bank * D * (f((t - 15) / 3) - f((t - 65) / 3)), side = std::tan(b), on = f(t / 2); yaw += 9.81 * side / c.speed * (t - before); before = t; double a[3];
        for (int i = 0; i < 3; i++) { const double w = c.amp[i] > .01 ? std::fmin(c.rate[i] / c.amp[i], 30) : 0; a[i] = on * c.amp[i] * D * std::sin(w * t + c.phase[i]); }
        const double p = c.push * (f((t - 75) * 2) - f((t - 80) * 2) - f((t - 82) * 2) + f((t - 87) * 2)); q.rpy = {b + a[0], a[1], yaw + a[2]}; q.accel_g = {-side * std::sin(yaw) + p * std::cos(yaw), side * std::cos(yaw) + p * std::sin(yaw), 0}; return q; }; }
};
bool imbalance = false; // a steady 0.3 to 1 V of load on every axis, whatever the pose
struct Result { double load = 0; // most of the bench rule's threshold or of its 10 s above 3 V, 1 trips
    double worst = 0, horizon = 0, late = 0; uint32_t faults = 0, sensor = 0; double at = 0; int lost = 0; double degraded = 0; };
Result run(const Case &c, bool stock, bool verbose) {
    Rig::stock = stock; Rig r(c.inv); r.aided = c.aided; r.vehicle = c.flight(); r.plant.random.seed(c.seed); r.plant.coulomb = c.friction; r.plant.damping = c.damping;
    for (int i = 0; i < 3; i++) { r.plant.gain[i] = c.gain[i]; r.plant.gyro_bias[i] = c.bias[i] * D; }
    Motor_Load bench; bench.configure(sim_a8_voltage_profile.motor_load, Timing_Rule::BENCH); bench.restore({}); const Motor_Load_Limits &most = sim_a8_voltage_profile.motor_load->bench;
    Own::V weight{}; std::mt19937 w(c.seed + 2); // comes on over the first 2 s
    if (imbalance) for (int i = 0; i < 3; i++) weight[i] = (w() & 1 ? 1 : -1) * std::uniform_real_distribution<double>(.3, 1)(w) * c.gain[i];
    r.step(); const double g = std::sqrt(double(r.in.imu.accel[0]) * r.in.imu.accel[0] + double(r.in.imu.accel[1]) * r.in.imu.accel[1] + double(r.in.imu.accel[2]) * r.in.imu.accel[2]);
    r.tamper = [&](Rig &x) { for (int i = 0; i < 3; i++) x.plant.outside[i] = weight[i] * std::fmin(1, x.t() / 2); for (int i = 0; i < 3; i++) { const double v = x.in.imu.accel[i] * c.scale + (x.t() > c.take_off ? c.vib : 0) * g * std::sin(2 * M_PI * c.vib_hz * x.t() * (1 + .07 * i) + i); x.in.imu.accel[i] = int16_t(std::lround(std::fmax(-32768, std::fmin(32767, v)))); } };
    Result o; double target = 0, moved = 0; bool was = false; long n = 0, deg = 0; std::mt19937 rnd(c.seed + 1); double next_pause = 20; int left = c.pauses;
    auto watch = [&] { n++; if (r.tick % 4 == 0) { bench.step(r.volts, 1000); for (uint8_t i = 0; i < 3; i++) o.load = std::fmax(o.load, std::fmax(double(bench.state().hot_us[i]) / most.recentre_us, double(bench.state().strong_us[i]) / most.strong_us)); } deg += r.pointing.status().horizon_degraded; const bool l = r.state() == Stabiliser_State::CENTRE; if (l && !was && r.t() > 6) o.lost++; was = l;
        if (r.out.state != State::ACTIVE && !o.at && r.armed && r.t() > .1 && r.out.fault_bits) { o.at = r.t(); o.faults = r.out.fault_bits; o.sensor = r.pointing.status().sensor_faults; if (verbose) printf("  OFF joint %.1f %.1f %.1f rate %.0f %.0f %.0f state %d\n", r.plant.joint[0] / D, r.plant.joint[1] / D, r.plant.joint[2] / D, r.plant.rate[0] / D, r.plant.rate[1] / D, r.plant.rate[2] / D, int(r.state())); }
        if (r.t() > 7 && r.t() - moved > 3 && r.tick % 40 == 0 && !r.pointing.status().limited_axes && (std::fabs(c.bank) < 12 || r.t() < 15 || r.t() > 72)) { const double e = std::fabs(r.plant.elevation() - target) / D; o.worst = std::fmax(o.worst, e); if (r.t() > 72 && r.t() < 75) o.horizon = std::fmax(o.horizon, e); if (r.t() > 92) o.late = std::fmax(o.late, e); }
        if (verbose && r.tick % 8000 == 0) printf("  %.0f s: state %d elevation %.1f target %.1f limited %d degraded %d joint %.0f %.0f %.0f\n", r.t(), int(r.state()), r.plant.elevation() / D, target / D, r.pointing.status().limited_axes, r.pointing.status().horizon_degraded, r.plant.joint[0] / D, r.plant.joint[1] / D, r.plant.joint[2] / D); };
    r.fly(8, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), watch);
    for (int leg = 0; leg < 9 && !o.at; leg++) { target = std::uniform_real_distribution<double>(c.inv ? -5 : -60, 5)(rnd) * D; moved = r.t(); const double yaw = std::uniform_real_distribution<double>(-60, 60)(rnd) * D;
        r.fly(2, order(Mode::ANGLE, 7, 3, 0, target, yaw), watch); if (c.pan != 0) r.fly(1, order(Mode::RATE, 4, uint8_t(c.lock ? 4 : 0), 0, 0, c.pan * D), watch);
        r.fly(7, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), watch); if (left && r.t() > next_pause) { left--; r.pause(c.pause_ms); } }
    r.fly(5, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), watch); o.degraded = double(deg) / n; return o;
}
int main(int argc, char **argv) {
    const int first = argc > 1 ? atoi(argv[1]) : 1, runs = argc > 2 ? atoi(argv[2]) : 12; const char mode = argc > 3 ? argv[3][0] : 0; Rig::fade = mode == 'f'; imbalance = mode == 'i'; const bool verbose = mode == 'v'; double load = 0; int stopped = 0, lost = 0, worse = 0; double worst = 0, stock_worst = 0, late = 0, stock_late = 0;
    for (int s = first; s < first + runs; s++) { const Case c(s); const Result a = run(c, false, verbose), b = run(c, true, false); stopped += a.at > 0; lost += a.lost; load = std::fmax(load, a.load); worst = std::fmax(worst, a.worst); late = std::fmax(late, a.late); if (!b.at) { stock_worst = std::fmax(stock_worst, b.worst); stock_late = std::fmax(stock_late, b.late); }
        const bool bad = !b.at && !a.at && a.worst > b.worst + 1; worse += bad;
        if (a.load > .5) printf("LOAD seed %d %.2f\n", s, a.load);
        if (a.at || a.lost || bad || verbose) printf("%s seed %d inv %d aided %d lock %d bank %.0f speed %.0f scale %.3f friction %.1f gain %.0f %.0f %.0f amp %.0f %.0f %.0f rate %.0f %.0f %.0f vib %.2f pan %.0f push %.2f pause %dx%d: off at %.1f faults 0x%x sensor 0x%x lost %d worst %.1f end %.1f degraded %.0f%% | stock off %.1f 0x%x 0x%x worst %.1f end %.1f\n", a.at ? "OFF" : a.lost ? "LOST" : "WORSE", s, c.inv, c.aided, c.lock, c.bank, c.speed, c.scale, c.friction, c.gain[0], c.gain[1], c.gain[2], c.amp[0], c.amp[1], c.amp[2], c.rate[0], c.rate[1], c.rate[2], c.vib, c.pan, c.push, c.pauses, c.pause_ms, a.at, a.faults, a.sensor, a.lost, a.worst, a.late, 100 * a.degraded, b.at, b.faults, b.sensor, b.worst, b.late); }
    check("the bench rule for motor load stays clear, part of its limits", load < 1, load);
    printf("SUM runs %d stopped %d lost %d worse %d worst %.2f end %.2f stock worst %.2f end %.2f\n", runs, stopped, lost, worse, worst, late, stock_worst, stock_late);
    check("no healthy gimbal is switched off", !stopped, stopped); return failures != 0;
}
