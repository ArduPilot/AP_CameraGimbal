// argv: scale error_deg stock. Level flight; a gyro that was wrong for 2 s has tilted the estimate. The cause is gone. Is it corrected?
#include "rig.h"
int main(int, char **v) {
    const double scale = atof(v[1]), err = atof(v[2]); Rig::stock = atoi(v[3]); Rig r;
    r.tamper = [&](Rig &x) { for (auto &a : x.in.imu.accel) a = int16_t(std::lround(a * scale)); };
    r.vehicle = [&](double t) { Own::Vehicle q{}; q.rpy = {2 * D * std::sin(t), 2 * D * std::sin(.7 * t), 0}; return q; };
    r.fly(20); r.plant.gyro_bias[0] = err / 2 * D; r.fly(2); r.plant.gyro_bias[0] = 0; const double e0 = r.plant.elevation() / D;
    int lost = 0; bool was = false; double at[4]{}; auto f = [&] { const bool l = r.state() == Stabiliser_State::CENTRE; lost += l && !was; was = l; };
    for (int i = 0; i < 4; i++) { r.fly(i == 0 ? 10 : i == 1 ? 50 : i == 2 ? 120 : 420, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), f); at[i] = r.plant.elevation() / D; }
    char s[170]; snprintf(s, sizeof s, "scale %.3f stock %d: error %.1f deg at once, %.1f after 10 s, %.1f after 60 s, %.1f after 3 min, %.1f after 10 min, lost %d, out %d", scale, Rig::stock, e0, at[0], at[1], at[2], at[3], lost, int(r.out.state));
    check(s, std::fabs(at[1]) < 1, at[1]);
}
