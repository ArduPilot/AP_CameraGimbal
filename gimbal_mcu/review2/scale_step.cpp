// argv: final_scale stock. Level unaccelerated flight, camera panning now and then. The accelerometer scale moves from 1 to the
// final value between 30 and 90 s, as with temperature. Nothing should be lost.
#include "rig.h"
int main(int, char **v) {
    const double end = atof(v[1]); Rig::stock = atoi(v[2]); Rig r; r.plant.gyro_bias[0] = .03 * D;
    r.tamper = [&](Rig &x) { const double s = 1 + (end - 1) * std::fmax(0, std::fmin(1, (x.t() - 30) / 60)); for (auto &a : x.in.imu.accel) a = int16_t(std::lround(a * s)); };
    r.vehicle = [&](double t) { Own::Vehicle q{}; q.rpy = {2 * D * std::sin(t), 2 * D * std::sin(.7 * t), 0}; return q; };
    int lost = 0; bool was = false; double first = 0, worst = 0, aim = 0; long deg = 0, n = 0; auto f = [&] { const bool l = r.state() == Stabiliser_State::CENTRE; if (l && !was) { lost++; if (!first) first = r.t(); printf("  attitude lost at %.1f s, elevation %.1f\n", r.t(), r.plant.elevation() / D); } was = l; if (r.t() > 15) worst = std::fmax(worst, std::fabs(r.plant.elevation() + 20 * D) / D); n++; deg += r.pointing.status().horizon_degraded; };
    r.fly(8); was = false;
    for (int i = 0; i < 20; i++) { aim = i % 2 ? 20 : -20; r.fly(3, order(Mode::ANGLE, 7, 3, 0, -20 * D, aim * D, 4), f); r.fly(12, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), f); }
    char s[140]; snprintf(s, sizeof s, "final scale %.3f: attitude never lost (lost %d, worst pitch error %.1f deg, degraded %.0f%% of time), first at s", end, lost, worst, 100. * deg / n); check(s, !lost, first);
}
