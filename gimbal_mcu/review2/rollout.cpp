// argv: stock. Unaided, perfect sensors. One coordinated turn, then level flight, with the camera at pitch -20. Nothing may be lost.
#include "rig.h"
int main(int, char **v) {
    Rig::stock = atoi(v[1]);
    for (double bank : {10., 20., 30.}) for (double turn : {40., 90.}) for (double ramp : {2., 4.}) {
        Rig r; const double T0 = 15, rate = 9.81 * std::tan(bank * D) / 20; double yaw = 0, before = 0;
        r.vehicle = [&](double t) { Own::Vehicle q{}; auto f = [](double x) { x = std::fmax(0, std::fmin(1, x)); return x * x * (3 - 2 * x); };
            const double b = bank * D * (f((t - T0) / ramp) - f((t - T0 - turn) / ramp)), g = std::tan(b); yaw += 9.81 * g / 20 * (t - before); before = t;
            q.rpy = {b, 0, yaw}; q.accel_g = {-g * std::sin(yaw), g * std::cos(yaw), 0}; return q; }; (void)rate;
        r.fly(8); r.fly(5, order(Mode::ANGLE, 7, 3, 0, -20 * D, 0, 4)); int lost = 0; bool was = false; double first = 0, worst = 0;
        r.fly(turn + 25, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), [&] { const bool l = r.state() == Stabiliser_State::CENTRE; if (l && !was) { lost++; if (!first) first = r.t() - T0 - turn; } was = l; worst = std::fmax(worst, std::fabs(r.plant.elevation() / D + 20)); });
        char s[260]; snprintf(s, sizeof s, "stock %d bank %.0f for %.0f s, roll-out %.0f s: target kept (lost %d at %.1f s after the turn, worst off %.1f deg), out %d faults 0x%x sensor 0x%x at %.1f s of the turn, elevation at end", Rig::stock, bank, turn, ramp, lost, first, worst, int(r.out.state), unsigned(r.out.fault_bits), unsigned(r.pointing.status().sensor_faults), r.out.fault_time_us ? r.out.fault_time_us * 1e-6 - T0 : 0.);
        check(s, std::fabs(r.plant.elevation() / D + 20) < 2, r.plant.elevation() / D);
    }
}
