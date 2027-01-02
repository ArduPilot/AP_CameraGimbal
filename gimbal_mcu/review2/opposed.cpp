// argv: seed0 runs. Random plants within a factor, one motor reversed or none, vehicle motion, friction, ripple.
#include "rig.h"
int main(int, char **v) {
    const int s0 = atoi(v[1]), runs = atoi(v[2]); double worst[3]{}; int bad = 0, off = 0, healthy = 0, declared_off = 0;
    for (int s = s0; s < s0 + runs; s++) {
        std::mt19937 g(s); auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
        const bool inv = g() & 1; Rig r(inv); const int rev = int(g() % 4); const double k = std::exp(U(std::log(.5), std::log(8)));
        for (int i = 0; i < 3; i++) { r.plant.gain[i] *= k; r.plant.joint[i] = U(-.8, .8) * (i == 0 ? 25 : i == 1 ? 24 : 120) * D; }
        if (rev < 3) r.plant.flip[rev] = -1; r.plant.coulomb = U(0, 20); r.plant.damping = U(0, 4); const double rip = U(0, 15), per = 2 * M_PI / U(20, 84); r.plant.random.seed(s);
        const double A = U(0, 12) * D, w = U(.5, 8), ph = U(0, 6.28), sp = U(0, 30) * D; r.vehicle = [=](double t) { Own::Vehicle q{}; q.rpy = {A * std::sin(w * t + ph), A * std::sin(.8 * w * t), sp * std::sin(t)}; return q; };
        r.tamper = [&](Rig &x) { for (int i = 0; i < 3; i++) x.plant.outside[i] = rip * std::sin(2 * M_PI * x.plant.joint[i] / per); };
        double start[3]{}, far[3]{}; bool on = false;
        r.fly(8, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), [&] { if (r.out.enabled_axes && !on) { on = true; for (int i = 0; i < 3; i++) start[i] = r.plant.joint[i]; }
            if (on && r.out.state == State::ACTIVE) for (int i = 0; i < 3; i++) far[i] = std::fmax(far[i], std::fabs(r.plant.joint[i]) - std::fabs(start[i])); });
        if (rev < 3) { worst[rev] = std::fmax(worst[rev], far[rev] / D); const bool stopped = r.out.state == State::FAULT; if (!stopped || far[rev] > 10 * D) { bad++; printf("reversed seed %d axis %d inv %d gain x%.2f start %.1f: outward travel %.1f deg state %d faults 0x%x\n", s, rev, inv, k, start[rev] / D, far[rev] / D, int(r.out.state), unsigned(r.out.fault_bits)); } }
        else { healthy++; if (r.out.state != State::ACTIVE) { off++; declared_off += k <= 4; printf("healthy seed %d inv %d gain x%.2f coulomb %.1f ripple %.1f A %.1f w %.1f: faults 0x%x sensor 0x%x\n", s, inv, k, r.plant.coulomb, rip, A / D, w, unsigned(r.out.fault_bits), unsigned(r.pointing.status().sensor_faults)); } }
    }
    printf("worst outward %.1f %.1f %.1f deg, reversed bad %d, healthy %d stopped %d\n", worst[0], worst[1], worst[2], bad, healthy, off);
    // Above 4 the gain leaves the declared range, tests/random_plant.h.
    check("every reversed motor is stopped within 10 degrees", !bad, bad); check("no healthy motor in the declared range is stopped", !declared_off, declared_off); return failures != 0;
}
