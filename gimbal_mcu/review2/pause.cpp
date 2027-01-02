// FLIGHT rule: one 45 ms pause while the vehicle turns, then one while the camera pans.
#include "rig.h"
int main() {
    for (int axis : {0, 1, 2}) for (double dps : {60., 100., 150., 200.}) {
        Rig r; r.aided = true; const double T = 12;
        r.vehicle = [&](double t) { Own::Vehicle q{}; const double A = axis == 2 ? 40 : axis == 1 ? 20 : 20; q.rpy[axis] = t < T ? 0 : A * D * std::sin(dps / A * (t - T)); return q; };
        r.fly(T); r.fly(.1, order(Mode::HOLD, 7, 4, 0, 0, 0)); const double per = 2 * M_PI * (axis == 2 ? 40 : 20) / dps;
        Command keep = order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0); while (r.t() < T + 2 * per - .022) { if (r.tick % 400 == 0) r.send(keep); else r.step(); }   // middle of the pause is the fastest moment
        const bool ok = r.out.state == State::ACTIVE; r.pause(45); r.run(.5);
        char n[120]; snprintf(n, sizeof n, "axis %d at %.0f deg/s: recovers (before %d, sensor faults 0x%x)", axis, dps, ok, unsigned(r.pointing.status().sensor_faults));
        check(n, r.out.state == State::ACTIVE, r.out.fault_bits);
    }
    double base = 0; for (int ms : {0, 45}) for (int inv : {0, 1}) for (int shift = 0; shift < 8; shift++) {  // unaided lock, panning at 60 deg/s
        Rig r(inv); r.fly(12); const Command c = order(Mode::RATE, 7, 7, 0, 0, 60 * D, 5); r.send(c); r.run(.8); for (int i = 0; i < shift; i++) r.step();
        const double ref0 = r.pointing.stabiliser().estimator().attitude().yaw_rad; const double h0 = r.plant.heading(); r.pause(ms); r.run(.03); r.send(order(Mode::HOLD, 7, 4, 0, 0, 0)); const double h1 = r.plant.heading(); r.run(1.5); (void)ref0;
        if (!ms) base = wrap(r.plant.heading() - h0) / D; else check("heading after a stop as without the pause, deg off", std::fabs(wrap(r.plant.heading() - h0) / D - base) < 1, wrap(r.plant.heading() - h0) / D - base);
        printf("pause %d inv %d shift %d: turned in pause %.2f, after stop %.2f deg\n", ms, inv, shift, wrap(h1 - h0) / D, wrap(r.plant.heading() - h1) / D);
    }
}
