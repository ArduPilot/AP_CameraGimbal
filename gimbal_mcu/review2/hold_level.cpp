// A stop while LEVEL catches a knock, with a pitch target waiting at the joint limit.
#include "rig.h"
int main() {
    for (int knock : {0, 1}) {
        Rig r; r.plant.gain[2] = 30; double down_at = 1e9; r.vehicle = [&](double t) { Own::Vehicle q{}; auto f = [](double x) { x = std::fmax(0, std::fmin(1, x)); return x * x * (3 - 2 * x); }; q.rpy[1] = 30 * D * (f((t - 10) / 3) - f((t - down_at) / 3)); return q; };
        r.fly(14); r.fly(4, order(Mode::ANGLE, 7, 3, 0, -90 * D, 0));
        printf("waiting: elevation %.1f limited %d\n", r.plant.elevation() / D, r.pointing.status().limited_axes);
        if (knock) for (double w = 5; w < 8.6 && r.state() != Stabiliser_State::LEVEL; w += .5) { r.plant.rate[2] = w; for (int i = 0; i < 1200 && r.state() != Stabiliser_State::LEVEL; i++) r.step(); }
        const int st = int(r.state()); printf("faults 0x%x\n", unsigned(r.out.fault_bits)); r.send(order(Mode::HOLD, 7, 0, 0, 0, 0)); r.fly(3); const double e0 = r.plant.elevation(); down_at = r.t(); r.fly(5);
        printf("end faults 0x%x sensor 0x%x at %.2f, stop at %.2f, vehicle moves from %.2f\n", unsigned(r.out.fault_bits), unsigned(r.pointing.status().sensor_faults), r.out.fault_time_us * 1e-6, down_at - 3, down_at); char n[160]; snprintf(n, sizeof n, "knock %d (state at stop %d, now %d): camera stays after the stop, moved deg", knock, st, int(r.state())); check(n, std::fabs(r.plant.elevation() - e0) < 3 * D, (r.plant.elevation() - e0) / D);
    }
}
