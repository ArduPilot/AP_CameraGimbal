// Long effort: the one rule in core/motor_load.h, in its bench and flight values. A jammed joint gets 2 V after 0.25 s
// by stock's fast rule, and a reversed motor is switched off at once, so neither reaches the 10 s step by itself.
#include "rig.h"
namespace {
Command keep_alive() { return order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0); }
void rule(Timing_Rule which, double volts, double recentre_s, double off_s, const char *name) {
    Motor_Load load; load.configure(sim_a8_voltage_profile.motor_load, which); load.restore({}); const float v[3] = {0, float(-volts), 0}; double recentre = 0, off = 0;
    for (int ms = 1; ms <= 240000 && !off; ms++) { load.step(v, 1000); if (load.recentre()) recentre = ms * .001; if (load.off()) off = ms * .001; }
    char n[120]; snprintf(n, 120, "%s rule at %.2f V: neutral at %.1f s", name, volts, recentre_s); check(n, fabs(recentre - recentre_s) < .1, recentre);
    snprintf(n, 120, "%s rule at %.2f V: off at %.1f s", name, volts, off_s); check(n, fabs(off - off_s) < .1, off);
}
}
int main() {
    rule(Timing_Rule::FLIGHT, 2, 113.97, 173.97, "stock"); rule(Timing_Rule::FLIGHT, 5, 113.97, 173.97, "stock"); // times measured in stock's own code
    rule(Timing_Rule::BENCH, 2, 57, 87, "bench"); rule(Timing_Rule::BENCH, 1.89, 0, 0, "bench"); rule(Timing_Rule::FLIGHT, 1.89, 0, 0, "stock");
    for (double volts : {2.9, 3.1, 5.0}) { // above 3 V on the bench: reduced after 10 s, and the slow rule goes on
        Motor_Load load; load.configure(sim_a8_voltage_profile.motor_load, Timing_Rule::BENCH); load.restore({}); double reduced = 0, off = 0;
        for (int ms = 1; ms <= 100000 && !off; ms++) { const float v[3] = {load.limit_v(0, float(volts)), 0, 0}; load.step(v, 1000); if (load.state().reduced[0] && !reduced) reduced = ms * .001; if (load.off()) off = ms * .001; }
        char n[120]; snprintf(n, 120, "bench rule at %.1f V: 2 V after %s s", volts, volts > 3 ? "10" : "no"); check(n, fabs(reduced - (volts > 3 ? 10 : 0)) < .1, reduced); check("  and off at 87 s", fabs(off - 87) < .1, off);
        for (int ms = 0; ms < 87000; ms++) { const float v[3] = {.5f, 0, 0}; load.step(v, 1000); } check("  full drive is back once the load is gone", load.limit_v(0, 5) == 5, load.limit_v(0, 5));
    }
    { Motor_Load load; load.configure(sim_a8_voltage_profile.motor_load, Timing_Rule::BENCH); load.restore({}); bool reduced = false; for (int ms = 0; ms < 300000; ms++) { const float v[3] = {ms % 3000 < 1000 ? 5.0f : 1.0f, 0, 0}; load.step(v, 1000); reduced |= load.state().reduced[0]; } check("peaks of 1 s in every 3 s do not add up", !reduced && !load.off(), reduced); }
    { Motor_Load load; load.configure(sim_a8_voltage_profile.motor_load, Timing_Rule::FLIGHT); load.restore({}); const float v[3] = {4, 0, 0}; for (int ms = 0; ms < 60000; ms++) load.step(v, 1000); check("flight keeps stock's rule: no step above 3 V", !load.state().reduced[0], load.limit_v(0, 5)); }
    const char *axis[3] = {"roll", "pitch", "yaw"}; char n[120];
    for (int i = 0; i < 3; i++) for (double volts : {1.0, 1.7}) { // out of balance for 200 s while the vehicle rocks
        Rig r(false, Timing_Rule::BENCH); r.tamper = [=](Rig &x) { x.plant.outside[i] = volts * x.plant.gain[i] * std::fmin(1, x.t() / 2); }; r.vehicle = [](double t) { return Own::Vehicle{{8 * D * std::sin(2 * t), 8 * D * std::sin(1.3 * t), 0}, {}}; };
        r.fly(200); snprintf(n, 120, "bench: %s needs %.1f V all the time, runs for 200 s", axis[i], volts); check(n, r.out.state == State::ACTIVE && !r.out.fault_bits, double(r.out.fault_bits));
    }
    for (Timing_Rule which : {Timing_Rule::BENCH, Timing_Rule::FLIGHT}) for (int i = 0; i < 3; i++) { // stands still, and then wants more than 2 V
        const bool bench = which == Timing_Rule::BENCH; Rig r(false, which); r.fly(4); r.fly(4, order(Mode::ANGLE, 2, 2, 0, i == 2 ? -20 * D : 0, 0)); r.pointing.restore_motor_load({}); const double t0 = r.t(); double pitch = 0; r.plant.outside[i] = 2.4 * r.plant.gain[i]; double recentre = 0, off = 0;
        r.fly(bench ? 95 : 185, keep_alive(), [&] { if (r.out.recentre && !recentre) recentre = r.t() - t0; if (recentre && !r.out.fault_bits) pitch = r.plant.joint[1]; if (r.out.fault_bits && !off) off = r.t() - t0; });
        snprintf(n, 120, "%s: %s overloaded, motors off in time, after s", bench ? "bench" : "flight", axis[i]); check(n, off > 0 && off < (bench ? 90 : 177), off);
        if (i == 2) check("and before that the camera goes to its neutral pose, deg", recentre > 0 && fabs(pitch) < 5 * D, pitch / D);
        printf("     neutral %.1f s, faults 0x%x\n", recentre, r.out.fault_bits);
    }
    for (int i = 0; i < 3; i++) { // a joint that needs 3.5 V
        Rig r(false, Timing_Rule::BENCH); r.fly(12); r.pointing.restore_motor_load({}); const double t0 = r.t(); r.tamper = [=](Rig &x) { x.plant.outside[i] = 3.5 * x.plant.gain[i] * std::fmin(1, (x.t() - t0) / 2); }; double low = 0;
        r.fly(20, keep_alive(), [&] { if (!low && r.t() - t0 > 2 && fabs(r.volts[i]) <= 2.001) low = r.t() - t0; }); snprintf(n, 120, "bench: %s needs 3.5 V, and gets 2 V after s", axis[i]); check(n, low > 9 && low < 13, low);
    }
    for (Timing_Rule which : {Timing_Rule::BENCH, Timing_Rule::FLIGHT}) { // something jams every joint, and the vehicle tilts
        const bool bench = which == Timing_Rule::BENCH; Rig r(false, which); r.fly(4); r.fly(4, order(Mode::ANGLE, 7, 3, 0, -30 * D, 40 * D)); r.pointing.restore_motor_load({}); const double t0 = r.t(); const Own::V at = r.plant.joint;
        r.tamper = [at](Rig &x) { x.plant.joint = at; x.plant.rate = {}; }; r.vehicle = [t0](double t) { const double x = std::fmax(0, std::fmin(1, (t - t0) / 2)); return Own::Vehicle{{12 * D * x, 15 * D * x, 0}, {}}; }; double off = 0;
        r.fly(bench ? 95 : 185, keep_alive(), [&] { if (r.out.fault_bits && !off) off = r.t() - t0; }); snprintf(n, 120, "%s: jammed joints, motors off in time, after s", bench ? "bench" : "flight"); check(n, off > 0 && off < (bench ? 91 : 178), off);
        printf("     faults 0x%x sensor 0x%x\n", r.out.fault_bits, r.pointing.status().sensor_faults);
    }
    return failures != 0;
}
