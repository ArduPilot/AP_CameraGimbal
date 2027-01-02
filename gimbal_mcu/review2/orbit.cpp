// Yaw follows the vehicle through a steady coordinated turn at 20 m/s for 100 s. Camera at pitch -20. All sensors healthy.
#include "rig.h"
int main(int argc, char **argv) {  // or only: aided 0 or 1, friction 2 or 12, and perhaps one wobble
    for (int aided : {1, 0}) for (double friction : {2., 12.}) for (double wobble : {0., .1, .3}) {
        if (argc > 2 && (aided != atoi(argv[1]) || friction != atof(argv[2]))) continue;
        if (argc > 3 && wobble != atof(argv[3])) continue;
        int stopped = 0, runs = 0; unsigned sens = 0; double first = 1e9; char which[80] = ""; double moved[3]{};
        for (double bank = 12; bank < (aided ? 19.2 : 28); bank += .5) for (int seed : {1}) { Rig r; r.aided = aided; r.plant.coulomb = friction; r.plant.random.seed(seed); double yaw = 0, before = 0; runs++;
            r.vehicle = [&](double t) { Own::Vehicle q{}; double x = std::fmax(0, std::fmin(1, (t - 15) / 3)); x = x * x * (3 - 2 * x); const double b = bank * D * x, g = std::tan(b); yaw += 9.81 * g / 20 * (t - before); before = t;
                q.rpy = {b + wobble * D * std::sin(2 * M_PI * .9 * t), wobble * D * std::sin(2 * M_PI * .7 * t), yaw}; q.accel_g = {-g * std::sin(yaw), g * std::cos(yaw), 0}; return q; };
            r.fly(8); r.fly(5, order(Mode::ANGLE, 7, 3, 0, -20 * D, 0, 4)); r.fly(102);
            if (r.out.state != State::ACTIVE) { stopped++; sens |= r.pointing.status().sensor_faults; first = std::fmin(first, r.out.fault_time_us * 1e-6 - 15); if (strlen(which) < 70) snprintf(which + strlen(which), 8, " %.1f", bank); } }
        char n[260]; snprintf(n, sizeof n, "aided %d friction %.0f wobble %.1f: motors off in %d of %d (banks%s), sensor 0x%x, earliest s into the turn", aided, friction, wobble, stopped, runs, which, sens); check(n, !stopped, stopped ? first : 0); }
}
