// Arming while the vehicle rocks, healthy gimbal, joints with bearing friction (rad/s^2, where full drive gives 400 to 750).
#include "rig.h"
int main() {
    for (double friction : {2., 6., 12.}) for (double amp : {0., 6., 12.}) { int stopped = 0, guard = 0; unsigned sens = 0, bits = 0;
        for (int i = 0; i < 16; i++) { Rig r; r.plant.coulomb = friction; r.plant.random.seed(i + 1);
            r.vehicle = [=](double t) { Own::Vehicle q{}; q.rpy = {amp * D * std::sin(3 * t + i * M_PI / 8), amp * D * std::sin(2.4 * t + i), 0}; return q; };
            r.fly(6); if (r.out.state != State::ACTIVE) { stopped++; sens |= r.pointing.status().sensor_faults; bits |= r.out.fault_bits; guard += (r.pointing.status().sensor_faults & sensor_fault_bit(Sensor_Fault::ENCODER_STUCK)) != 0; } }
        char n[140]; snprintf(n, sizeof n, "friction %.0f, rocking %.0f deg: starts stopped of 16 (encoder stuck %d, sensor 0x%x faults 0x%x)", friction, amp, guard, sens, bits); check(n, !stopped, stopped); }
}
