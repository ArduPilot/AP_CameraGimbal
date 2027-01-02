// A healthy, aided gimbal in a steady coordinated turn, with an accelerometer that reads slightly low.
#include "rig.h"
int main() {
    for (double scale : {1.0, .995, .99, .98, .97}) for (double bank : {19., 20.5, 21.5, 23.}) {
        Rig r; r.aided = true;
        r.tamper = [&](Rig &x) { for (auto &a : x.in.imu.accel) a = int16_t(std::lround(a * scale)); };
        const double rate = 9.81 * std::tan(bank * D) / 20;  // 20 m/s
        r.vehicle = [&](double t) { Own::Vehicle v{}; const double u = std::fmax(0, std::fmin(1, (t - 10) / 3)), s = u * u * (3 - 2 * u);
            const double b = bank * s * D, yaw = t > 10 ? rate * (t - 10) : 0; v.rpy = {b, 0, yaw};
            const double g = std::tan(b); v.accel_g = {-g * std::sin(yaw), g * std::cos(yaw), 0}; return v; };
        r.fly(9); const bool ok = r.state() == Stabiliser_State::STABILISE; r.fly(15);
        char n[120]; snprintf(n, sizeof n, "scale %.3f bank %.1f stays on (started %d, sensor faults 0x%x)", scale, bank, ok, unsigned(r.pointing.status().sensor_faults));
        check(n, r.out.state == State::ACTIVE, r.out.fault_bits);
    }
}
