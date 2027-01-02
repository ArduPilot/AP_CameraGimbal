// argv: scale. Level, unaided; one vertical bump of 0.1 g for 1 s. Gravity must be used again soon after it.
#include "rig.h"
int main(int, char **v) {
    const double scale = atof(v[1]); Rig r;
    r.tamper = [&](Rig &x) { for (auto &a : x.in.imu.accel) a = int16_t(std::lround(a * scale)); };
    const double side = scale < 1 ? 1 : -1;
    r.vehicle = [&](double t) { Own::Vehicle q{}; q.rpy = {2 * D * std::sin(t), 2 * D * std::sin(.7 * t), 0}; if (t > 40 && t < 41) q.accel_g = {0, 0, side * .1}; return q; };
    r.fly(39); printf("before: state %d rejecting %d degraded %d\n", int(r.state()), r.pointing.stabiliser().estimator().rejecting(), r.pointing.status().horizon_degraded);
    r.fly(12); long rej = 0, n = 0; int lost = 0; bool was = false;
    r.plant.gyro_bias[0] = .1 * D;
    r.fly(180, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), [&] { n++; rej += r.pointing.stabiliser().estimator().rejecting(); const bool l = r.state() == Stabiliser_State::CENTRE; lost += l && !was; was = l; });
    char s[120]; snprintf(s, sizeof s, "scale %.3f: share of 180 s with gravity rejected (lost %d, elevation now %.1f deg)", scale, lost, r.plant.elevation() / D);
    check(s, double(rej) / n < .1 && !lost, double(rej) / n);
}
