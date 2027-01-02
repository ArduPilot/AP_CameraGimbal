// Another sender's refused stop must not swallow the owner's commands.
#include "rig.h"
int main() {
    Rig r; r.fly(10); while (r.tick % 4 != 2) r.step();
    auto at = [&](Command c) { const uint64_t n = (r.tick + 1) * 250; c.receipt_us = n; c.expiry_us += n; return c; };
    Command x = at(order(Mode::HOLD, 7, 0, 0, 0, 0, 1, Source::CAMERA)); r.step(&x);
    Command a = at(order(Mode::ANGLE, 7, 3, 0, -30 * D, 0, 3)); r.step(&a); r.run(2.5);
    check("owner's angle obeyed although a stranger's refused stop came first, elevation", r.plant.elevation() < -25 * D, r.plant.elevation() / D);
    for (int i = 0; i < 6000; i++) { while (r.tick % 4 != 2) r.step(); Command h = at(order(Mode::HOLD, 7, 0, 0, 0, 0, 1, Source::CAMERA)); r.step(&h); Command k = at(order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0)); r.step(&k); }
    check("owner keeps its lease against a flood of refused stops, state", r.out.state == State::ACTIVE, int(r.out.state));
}
