// Faults that a review of the control core found, and their siblings. control_cases [case]
#include "rig.h"

#include <vector>

namespace {
constexpr uint8_t P = axis_bit(PITCH), Y = axis_bit(YAW);

void require(bool ok, const char *what)
{
    if (!ok) {
        check(what, false, 0);
    }
}

bool live(const Rig &r)
{
    return r.out.state == State::ACTIVE && !r.out.fault_bits && r.out.enabled_axes == ALL_AXES;
}

void start(Rig &r, bool aided = false)
{
    r.aided = aided;
    r.fly(3);
    const auto &s = r.pointing.status();
    require(r.armed && live(r) && s.aligned && s.state == Stabiliser_State::STABILISE &&
            !s.sensor_faults && !s.limited_axes && (!aided || s.heading_valid), "steady armed rig");
}

void send(Rig &r, Command c)
{
    r.last = Command_Result::NONE;
    r.send(c);
    require(r.last == Command_Result::ACCEPTED && r.out.lease_source == c.source, "accepted command");
}

// Additional positive controls in the combined run.
void mounts()
{
    for (bool inverted : {false, true}) {
        Rig r(inverted);
        r.aided = true;
        r.plant.joint = {10 * D, -35 * D, 65 * D};
        r.fly(6);
        require(live(r) && r.pointing.status().heading_valid &&
                r.pointing.status().mount == (inverted ? Mount::INVERTED : Mount::UPRIGHT) &&
                fabs(r.plant.elevation()) < D && fabs(r.plant.heading()) < D, "off-centre startup");
        r.fly(4, order(Mode::ANGLE, ALL_AXES, ALL_AXES, 0, -15 * D, 45 * D));
        printf("%s, pitch %.2f deg, heading %.2f deg\n",
               inverted ? "inverted" : "upright", r.plant.elevation() / D, r.plant.heading() / D);
        require(live(r) && r.last == Command_Result::ACCEPTED &&
                fabs(r.plant.elevation() / D + 15) < 1 && fabs(r.plant.heading() / D - 45) < 1,
                "aided physical pointing in both mounts");
    }
}

bool heat()
{
    Rig r(false, Timing_Rule::BENCH);
    start(r);
    r.plant.outside[ROLL] = 1.995 * r.plant.gain[ROLL];
    r.fly(61);
    const auto before = r.pointing.motor_load();
    require(live(r) && before.hot_us[ROLL] > 86000000 && before.hot_us[ROLL] < 87000000,
            "ordinary drive up to just below bench cutoff");

    // Compare identical rules starting at the same time and load. Replay each
    // enabled output for the 250 us it is actually applied, including probes.
    Motor_Load replay;
    replay.configure(sim_a8_voltage_profile.motor_load, Timing_Rule::BENCH);
    replay.restore(before);
    r.tamper = [](Rig &x) {
        constexpr int signal[] = {1800, 0, -1800, 0}; // 1 kHz, 27.5 deg/s gyro vibration
        x.in.imu.gyro[2] += signal[x.tick % 4];
    };
    int hot = 0, trip = 0, off = 0;
    for (int i = 1; i <= 8000; ++i) {
        replay.step(r.volts, 250);
        hot += fabs(r.volts[ROLL]) > 1.9f;
        if (!trip && replay.off()) trip = i;
        r.step();
        if (!off && !r.out.enabled_axes) off = i;
    }
    const auto after = r.pointing.motor_load().hot_us[ROLL];
    printf("hot %d/8000, replay off at %.4f s, controller %.4f -> %.4f s, enabled %u\n",
           hot, trip / 4000., before.hot_us[ROLL] * 1e-6, after * 1e-6, r.out.enabled_axes);
    return !trip || abs(off - trip) > 40;  // 10 ms
}

// An encoder stops while another joint waits at its limit, and its own joint is sent away.
bool frozen()
{
    bool fault = false;
    for (bool inverted : {false, true}) for (int axis : {PITCH, YAW}) for (int limited : {-1, int(ROLL), int(PITCH)}) for (double to : {45., -45.}) for (bool rate : {false, true}) {
        if (limited == axis) continue;
        Rig r(inverted);
        start(r);
        if (limited == PITCH) {
            r.vehicle = [](double t) { return Own::Vehicle{{0, -15 * D * fmin(1., t - 3), 0}, {}}; };
            r.fly(2, order(Mode::ANGLE, P, P, 0, 20 * D, 0));
        } else if (limited == ROLL) {
            r.vehicle = [](double t) { return Own::Vehicle{{32 * D * fmin(1., t - 3), 0, 0}, {}}; };
            r.fly(2);
        }
        if (limited >= 0 && !(r.pointing.status().limited_axes & axis_bit(limited))) { printf("    not limited: %d %d %x\n", inverted, limited, r.pointing.status().limited_axes); continue; }
        const auto count = r.in.encoder.count[axis];
        const double from = r.plant.joint[axis] / D;
        r.tamper = [=](Rig &x) { x.in.encoder.count[axis] = count; };
        if (rate) send(r, order(Mode::RATE, 1 << axis, axis == PITCH ? P : 0, 0, to * D, to * D, 4));
        else send(r, axis == YAW ? order(Mode::ANGLE, Y, 0, 0, 0, to * D, 4) : order(Mode::ANGLE, P, P, 0, (to > 0 ? 15 : -60) * D, 0, 4));
        double most = 0;
        for (int i = 0; i < 12000 && live(r); ++i) { r.step(); most = std::fmax(most, fabs(r.plant.joint[axis] / D - from)); }
        r.run(.001);
        printf("%s, axis %d frozen, axis %d limited, %s: turned %.2f deg, sensor bits %#x\n", inverted ? "inverted" : "upright", axis, limited, rate ? "speed" : "angle", most, r.pointing.status().sensor_faults);
        fault |= live(r) ? most > 20 : most > 45;
    }
    return fault;
}

bool probe()
{
    Rig r(false, Timing_Rule::BENCH);
    start(r);
    r.tamper = [](Rig &x) {
        x.plant.outside[ROLL] = 3.5 * x.plant.gain[ROLL] * fmin(1., x.t() - 3);
    };
    const auto keep = order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0);
    for (int i = 0; i < 130 && !r.pointing.motor_load().reduced[ROLL]; ++i) {
        send(r, keep);
        for (int j = 0; j < 395 && !r.pointing.motor_load().reduced[ROLL]; ++j) r.step();
    }
    const auto &c = r.pointing.controller();
    require(live(r) && r.pointing.motor_load().reduced[ROLL] && c.demand_limit(ROLL) == 2 &&
            r.volts[ROLL] < -1.9 && r.volts[ROLL] >= -2, "bench load reduction applied");
    for (int i = 0; i < 400 && !r.out.probing; ++i) r.step();
    printf("probe %d, load cap %.1f V, output %+.2f V\n", r.out.probing, c.demand_limit(ROLL), r.volts[ROLL]);
    return live(r) && r.out.probing && r.pointing.motor_load().reduced[ROLL] &&
           r.volts[ROLL] > c.demand_limit(ROLL);
}

// Missing and impossible readings in any order, and an IMU that answers once in four times.
bool mixed()
{
    bool fault = false;
    for (int axis = 0; axis < 3; axis++) for (int order_of : {1, 2, 3, 5}) {
        Rig r;
        start(r);
        const auto impossible = r.in.encoder.count[axis] ^ 512;
        r.tamper = [=](Rig &x) {
            if (x.tick / order_of % 2) x.in.encoder.valid_axes &= uint8_t(~(1 << axis));
            else x.in.encoder.count[axis] = uint16_t(impossible);
        };
        r.run(.1);
        printf("axis %d, kinds change every %d ticks: sensor bits %#x, enabled %u\n", axis, order_of, r.pointing.status().sensor_faults, r.out.enabled_axes);
        fault |= r.out.enabled_axes != 0;
    }
    Rig r;
    start(r);
    r.tamper = [](Rig &x) { x.in.imu_valid = x.tick % 4 == 0; };
    r.run(.1);
    return fault || r.out.enabled_axes;
}

bool takeover()
{
    Rig r;
    start(r, true);
    auto camera = order(Mode::ANGLE, Y, Y, 0, 0, 100 * D, .6, Source::CAMERA);
    camera.takeover = true;
    send(r, camera);
    r.run(.4);
    const double before = r.plant.heading() / D;
    require(live(r) && r.pointing.status().heading_held && before > 3 && before < 10,
            "camera heading slew underway");
    auto vehicle = order(Mode::ANGLE, P, P, 0, -10 * D, 0, 4);
    vehicle.takeover = true;
    send(r, vehicle);
    r.run(3);
    printf("vehicle selected pitch only, pitch %.2f deg, yaw %.2f -> %.2f deg\n",
           r.plant.elevation() / D, before, r.plant.heading() / D);
    return live(r) && r.out.lease_source == Source::VEHICLE &&
           fabs(r.plant.elevation() / D + 10) < 1 && fabs(r.plant.heading() / D - 100) < 1;
}

bool turns()
{
    Rig r;
    start(r, true);
    send(r, order(Mode::HOLD, Y, Y, 0, 0, 0));
    // Two smooth 360 degree vehicle turns. Rest facing north for four seconds.
    r.vehicle = [](double t) {
        const double a = fmax(0., fmin(t - 3.1, 20.));
        return Own::Vehicle{{0, 0, 36 * D * (a - sin(a * M_PI / 5) * 5 / M_PI)}, {}};
    };
    r.fly(24);
    require(live(r) && r.pointing.status().heading_valid && r.pointing.status().yaw_mode == Yaw_Mode::LOCK &&
            fabs(wrap(r.plant.now.rpy[YAW])) < .001, "locked and aided after two turns");
    const double before = r.plant.heading() / D;
    send(r, order(Mode::ANGLE, Y, Y, 0, 0, 0, 5));
    require(r.pointing.status().heading_held, "fresh north goal");
    double moved = 0;
    r.fly(5, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), [&] {
        moved = fmax(moved, fabs(r.plant.heading() / D - before));
    });
    printf("north requested, yaw %.2f -> %.2f deg, peak change %.2f deg\n",
           before, r.plant.heading() / D, moved);
    return !live(r) || !r.pointing.status().heading_valid || (fabs(before) > 3 || fabs(r.plant.heading() / D) > 1);
}

// Yaw follows its targets for long enough that its motor is known to be right.
void follow(Rig &r, double to)
{
    start(r);
    for (int i = 0; i < 6; i++) {
        r.fly(2, order(Mode::ANGLE, Y, 0, 0, 0, (i % 2 ? to : 40) * D));
    }
    r.fly(1);
    require(live(r) && fabs(r.pointing.status().angle_rad[YAW] - to * D) < D, "yaw has followed for a long time");
}

void move(Rig &r, double step_deg)
{
    r.plant.joint[YAW] += step_deg * D;
    r.plant.rate[YAW] = step_deg * D * 4000;
    r.in.encoder.count[YAW] = r.plant.count(YAW, Sim::neutral_count(YAW));
}

// A hand pulls a motor that is known to be right past its limit. To turn the drive around then, for a
// trial, would throw the joint onto its stop.
bool outward()
{
    Rig r;
    follow(r, 131);
    const double from = r.plant.joint[YAW];
    bool tried = false;
    r.tamper = [&](Rig &x) {
        x.plant.joint[YAW] = fmax(x.plant.joint[YAW], from);
        move(x, .01);
        tried = tried || x.out.probing;
    };
    r.run(.15);
    require(r.plant.joint[YAW] - from > 5 * D && r.volts[YAW] < -1, "pulled past the limit against the drive");
    printf("pulled from %.1f to %.1f deg, tried %d\n", from / D, r.plant.joint[YAW] / D, tried);
    return tried || !live(r);
}

// A hand pulls a joint, and lets it swing back in the moment when the drive is turned around for a trial.
// That looks like a reversed motor once, which is no proof against a motor that has followed.
bool jerk()
{
    Rig r;
    follow(r, 80);
    int trial = 0;
    r.tamper = [&](Rig &x) {
        trial += x.out.probing;
        if (trial < 160) {  // 40 ms
            move(x, trial ? -.02 : .01);
        }
    };
    r.run(1.5);
    printf("turned back for %d ticks of a trial, faults %#x\n", trial, r.out.fault_bits);
    require(trial > 20, "a trial was running");
    return !live(r);
}

// The vehicle turns on while yaw waits at its limit for a locked heading. The camera then turns with the
// vehicle and no count changes, which is no stopped encoder.
bool waiting()
{
    Rig r;
    start(r, true);
    send(r, order(Mode::HOLD, Y, Y, 0, 0, 0));
    r.vehicle = [](double t) { return Own::Vehicle{{0, 0, 40 * D * fmin(fmax(t - 4, 0), 6)}, {}}; };
    r.fly(5.5);
    bool limited = false;
    const double rest = r.plant.joint[YAW];  // by friction
    r.tamper = [rest](Rig &x) {
        x.plant.joint[YAW] = rest;
        x.plant.rate[YAW] = 0;
        x.in.encoder.count[YAW] = x.plant.count(YAW, Sim::neutral_count(YAW));
    };
    r.run(1.2, [&] { limited = limited || r.pointing.status().limited_axes == Y; });
    printf("yaw waited %d, sensor bits %#x, enabled %d\n", limited, r.pointing.status().sensor_faults, r.out.enabled_axes);
    require(limited, "yaw at its limit");
    return !live(r) || r.pointing.status().sensor_faults;
}

bool bank()
{
    // A level camera turning right at 20 m/s. Specific force is rightward
    // and up. Gyro z is positive about up. No noise or bias.
    for (int warm : {20, 2}) {
        Attitude_Estimator e;
        e.reset();
        for (int i = 0; i < warm * 1000; ++i) e.update({0, 0, 1}, {}, .001f, nullptr);
        require(e.status() == Attitude_Status::VALID && fabs(e.attitude().roll_rad) < .001,
                "correct, trusted horizon before turn");
        const float lateral = tan(10 * D);
        double least = 180;
        bool trusted = true;
        for (int i = 0; i < 120000; ++i) {
            const float a = lateral * fmin(1., i / 3000.);
            e.update({a, 0, 1}, {0, 0, -9.81f * a / 20}, .001f, nullptr);
            if (i >= 110000) {
                least = fmin(least, fabs(e.attitude().roll_rad / D));
                trusted &= e.status() == Attitude_Status::VALID && !e.degraded();
            }
        }
        printf("turn after %d s, final roll %.2f deg, last 10 s min error %.2f, trusted %d\n",
               warm, e.attitude().roll_rad / D, least, trusted);
        if (warm == 20) require(e.degraded() && fabs(e.attitude().roll_rad / D) < 3, "late turn comparison");
        else return trusted && least > 9;
    }
    return false;
}

bool one_khz()
{
    // Rig assumes 4 kHz. Drive the same plant at each configured frequency.
    for (int hz : {4000, 1000}) {
        Pointing p{};
        Stabiliser_Config c{};
        c.tick_hz = hz;
        c.imu.accel_scale = {1, 1, 1};
        c.imu.gyro_alignment = gyro_alignment(0, 0);
        for (int j = 0; j < 3; ++j) c.neutral_count[j] = Sim::neutral_count(j);
        require(p.init(sim_a8_voltage_profile, sim_a8_voltage_gains, c), "accepted tick frequency");
        Own::Plant plant;
        plant.hz = hz;
        Pointing_Input in{};
        Output out{};
        float volts[3]{};
        in.imu_valid = true;
        in.encoder.valid_axes = in.calibrated_axes = ALL_AXES;
        for (int i = 1; i <= 4 * hz; ++i) {
            plant.step(volts, {});
            plant.imu(in.imu.accel, in.imu.gyro);
            for (int j = 0; j < 3; ++j) {
                in.encoder.count[j] = plant.count(j, c.neutral_count[j]);
                if (i > 2 * hz) in.imu.accel[j] %= 10; // near zero with changing words
            }
            in.time_us = i * (1000000 / hz);
            if (out.state == State::READY) require(p.arm(Source::VEHICLE), "arm");
            p.step(in, nullptr, out);
            for (int j = 0; j < 3; ++j) volts[j] = Pointing::q_voltage(j, out.axis[j].voltage_v);
            if (i == 2 * hz) {
                require(out.state == State::ACTIVE && out.enabled_axes == ALL_AXES && !out.fault_bits &&
                        p.stabiliser().estimator().status() == Attitude_Status::VALID &&
                        p.stabiliser().estimator().mean_norm_g() > .95f, "armed with trusted 1 g");
            }
        }
        const double gravity = p.stabiliser().estimator().mean_norm_g();
        printf("%d Hz, mean %.4f g, sensor bits %#x, enabled %u\n",
               hz, gravity, p.status().sensor_faults, out.enabled_axes);
        require(gravity < .01, "near-zero gravity presented");
        if (hz == 4000) {
            require(!out.enabled_axes && (p.status().sensor_faults & sensor_fault_bit(Sensor_Fault::IMU_IMPLAUSIBLE)),
                    "bench gravity check at 4 kHz");
        } else return out.state == State::ACTIVE && !out.fault_bits && out.enabled_axes == ALL_AXES;
    }
    return false;
}

// Every sensor failure in flight either switches the motors off or is reported, and stays so. What the
// stabiliser does about it, such as giving up the attitude, must not hide it.
bool reported()
{
    struct Failure { const char *name; void (*edit)(Rig &); int within_ms; bool off; };
    constexpr Failure failures[] = {
        {"roll gyro at its rail", [](Rig &x) { x.in.imu.gyro[1] = int16_t(32765 + x.tick % 3); }, 260, false},
        {"pitch gyro at its rail", [](Rig &x) { x.in.imu.gyro[0] = int16_t(32765 + x.tick % 3); }, 260, false},
        {"yaw gyro at its lower rail", [](Rig &x) { x.in.imu.gyro[2] = int16_t(-32765 - x.tick % 3); }, 260, false},
        {"accelerometer at its rail", [](Rig &x) { x.in.imu.accel[1] = int16_t(32765 + x.tick % 3); }, 110, false},
        {"accelerometer without gravity", [](Rig &x) { for (auto &a : x.in.imu.accel) a = int16_t(a / 8); }, 1300, false},
        {"gyro word stuck", [](Rig &x) { x.in.imu.gyro[1] = 32767; }, 260, true},
        {"IMU silent", [](Rig &x) { x.in.imu_valid = false; }, 10, true},
        {"encoder silent", [](Rig &x) { x.in.encoder.valid_axes = P | Y; }, 10, true},
    };
    bool missed = false;
    for (const Failure &f : failures) {
        Rig r(false, Timing_Rule::FLIGHT);
        start(r);
        r.fly(1, order(Mode::HOLD, ALL_AXES, 0, 0, 0, 0));
        require(!r.pointing.status().horizon_degraded, "sure of the horizon before");
        r.tamper = f.edit;
        const auto seen = [&r, &f] {
            return f.off ? r.out.state == State::FAULT && !r.out.enabled_axes : live(r) && r.pointing.status().horizon_degraded;
        };
        const double began = r.t();
        int first = -1, lost = 0;
        r.fly(4, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), [&] {
            const bool now = seen();
            first = first < 0 && now ? int(1000 * (r.t() - began)) : first;
            lost += first >= 0 && !now;
        });
        printf("%s: %s after %d ms, then hidden in %d ticks\n", f.name, f.off ? "off" : "reported", first, lost);
        missed = missed || first < 0 || first > f.within_ms || lost;
    }
    return missed;
}

// A gyro that stays at its rail in flight. The motors may stay on only because nothing uses its rate: the
// same flight with the other rail gives the same voltages to the last bit, and the joints go calmly to neutral.
bool railed()
{
    bool wrong = false;
    for (int moving = 0; moving < 3; moving++) {
        for (int word = 0; word < 3; word++) {
            std::vector<float> volts[2];
            for (int lower = 0; lower < 2; lower++) {
                Rig r(false, Timing_Rule::FLIGHT);
                if (moving) {  // from 7 s to 16 s it turns at 60 deg/s and banks, or swings and rocks
                    r.vehicle = [moving, turned = 0.0](double t) mutable {
                        const double part = std::fmax(0, std::fmin(1, std::fmin(t - 7, 16 - t)));
                        turned += 60 * D * part * (moving == 1 ? 1 : cos(2 * t)) / 4000;
                        const double quick = moving == 1 ? 1 : 5;
                        return Own::Vehicle{{(moving == 1 ? 20 : 8) * D * part * sin(quick * t), 8 * D * part * sin(1.3 * quick * t), turned}, {}};
                    };
                }
                start(r);
                r.fly(4, order(Mode::ANGLE, ALL_AXES, P | axis_bit(ROLL), 0, -40 * D, 50 * D));
                require(live(r) && fabs(r.plant.joint[YAW] - 50 * D) < 5 * D, "looks to one side");
                r.fly(1);
                const double began = r.t();
                r.tamper = [word, lower](Rig &x) { x.in.imu.gyro[word] = int16_t(lower ? -32765 - x.tick % 3 : 32765 + x.tick % 3); };
                double speed = 0, most = 0, away = 0;
                bool bad = false;
                r.fly(8, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), [&] {
                    const double since = r.t() - began;
                    bad = bad || !live(r) || (since > 0.27 && !r.pointing.status().imu_railed);
                    for (int i = 0; i < 3; i++) {
                        speed = since > 0.1 ? std::fmax(speed, fabs(r.plant.rate[i])) : speed;
                        most = since > 0.1 ? std::fmax(most, fabs(r.volts[i])) : most;
                        away = since > 5 ? std::fmax(away, fabs(r.plant.joint[i])) : away;
                        volts[lower].push_back(r.volts[i]);
                    }
                });
                r.tamper = nullptr;
                r.fly(8, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0));
                const auto &s = r.pointing.status();
                const bool back = live(r) && s.state == Stabiliser_State::STABILISE && !s.horizon_degraded && !s.imu_railed;
                printf("vehicle %d, gyro word %d, %s rail: joints at most %.0f deg/s, %.2f V, in the end %.1f deg off neutral, %s, %s\n",
                       moving, word, lower ? "lower" : "upper", speed / D, most, away / D, bad ? "NOT REPORTED OR OFF" : "reported",
                       back ? "stabilises again" : "DOES NOT COME BACK");
                wrong = wrong || bad || !back || speed > 110 * D || most > 2.001 || away > 6 * D;
            }
            const bool same = volts[0] == volts[1];
            printf("  voltages with both rails are %s\n", same ? "equal" : "DIFFERENT");
            wrong = wrong || !same;
        }
    }
    for (bool lost : {false, true}) {
        // Something holds the joint away from neutral. With a gyro that is no dead encoder. Without one
        // nobody can tell, and the motors stop.
        Rig r(false, Timing_Rule::FLIGHT);
        r.plant.joint[YAW] = 50 * D;
        r.tamper = [lost](Rig &x) {
            for (auto &word : x.in.imu.gyro) word = int16_t(x.tick % 3);  // nothing turns
            x.in.imu.gyro[0] = lost && x.t() > 1 ? int16_t(32765 + x.tick % 3) : x.in.imu.gyro[0];
            x.plant.joint[YAW] = 50 * D;
            x.plant.rate[YAW] = 0;
        };
        r.fly(6, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0));
        printf("held, gyro %s: faults %#x, sensor bits %#x\n", lost ? "lost" : "good", r.out.fault_bits, r.pointing.status().sensor_faults);
        wrong = wrong || live(r) == lost;
    }
    for (Timing_Rule rule : {Timing_Rule::FLIGHT, Timing_Rule::BENCH}) {  // before the motors start
        Rig r(false, rule);
        r.auto_arm = false;
        r.tamper = [](Rig &x) { x.in.imu.gyro[2] = int16_t(32765 + x.tick % 3); };
        r.run(1);
        bool active = false;
        r.auto_arm = true;
        r.run(3, [&] { active = active || r.out.state == State::ACTIVE || r.out.enabled_axes; });
        printf("before the start: %s\n", active ? "STARTED" : "refused");
        wrong = wrong || active;
        r.tamper = nullptr;
        r.auto_arm = false;
        r.run(0.1);
        r.pointing.clear_fault();
        r.run(1.5);
        r.auto_arm = true;
        r.armed = false;
        r.fly(4);
        printf("after it is back: %s\n", live(r) ? "starts" : "STAYS OFF");
        wrong = wrong || !live(r);
    }
    return wrong;
}

// An encoder that stops while the joints are driven by encoders alone. The joint runs to its stop and would be
// pressed there. Also when the gyro is at its rail, before, at the same moment or after.
bool encoder_dies()
{
    constexpr double NEVER = 1e9;
    constexpr struct { const char *name; double gyro_s, encoder_s; } kinds[] = {
        {"good gyro, from the start", NEVER, 0}, {"gyro lost, encoder with it", 8, 8}, {"encoder 0.1 s after the gyro", 8, 8.1},
        {"encoder 0.3 s after the gyro", 8, 8.3}, {"encoder 0.6 s after the gyro", 8, 8.6}, {"encoder just before the gyro", 8, 7.99},
    };
    constexpr double FAR[3] = {20 * D, 60 * D, 100 * D};
    bool wrong = false;
    for (const auto &kind : kinds) {
        double slowest = 0, strongest = 0;
        int cases = 0, turn = &kind - kinds;
        for (uint8_t axis = 0; axis < 3; axis++) {
            for (int side : {-1, 1}) {
                for (double away : {0.5 * D, 3 * D, FAR[axis]}) {
                    const int rail = ++turn % 2 ? -1 : 1;
                    {
                        if (axis == PITCH && side > 0 && away > 20 * D) {
                            away = 22 * D;  // its stop is at 25
                        }
                        Rig r(false, Timing_Rule::FLIGHT);
                        const double angle = side * away;
                        if (kind.gyro_s == NEVER) {
                            r.plant.joint[axis] = angle;
                        } else {
                            start(r);
                            r.fly(4, order(Mode::ANGLE, ALL_AXES, P | axis_bit(ROLL), axis == ROLL ? angle : 0,
                                       axis == PITCH ? angle : 0, axis == YAW ? angle : 0));
                        }
                        uint16_t kept = 0;
                        bool dead = false;
                        r.tamper = [&](Rig &x) {
                            if (x.t() >= kind.gyro_s) {
                                x.in.imu.gyro[1] = int16_t(rail * (32765 + int(x.tick % 3)));
                            }
                            if (x.t() >= kind.encoder_s) {
                                kept = dead ? kept : x.in.encoder.count[axis];
                                dead = true;
                                x.in.encoder.count[axis] = kept;
                            }
                        };
                        const double from = std::fmax(kind.encoder_s, kind.gyro_s == NEVER ? 0 : kind.gyro_s);
                        double off = -1, strong = 0;
                        r.fly(kind.gyro_s == NEVER ? 3 : 4.5, order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0), [&] {
                            if (r.t() > from && r.out.state == State::FAULT && off < 0) {
                                off = r.t() - from;
                            }
                            for (int i = 0; i < 3 && r.t() > from; i++) {
                                strong += i == axis && fabs(r.volts[i]) > 0.99 ? 0.00025 : 0;
                            }
                        });
                        const bool bad = strong > 0.75 || (off < 0 && strong > 0) || (off >= 0 && r.out.enabled_axes);
                        if (bad) {
                            printf("  %s, axis %d at %.1f deg, rail %d: off after %.2f s, above 1 V for %.2f s, %.2f V, joint at %.0f deg\n",
                                   kind.name, axis, angle / D, rail, off, strong, fabs(r.volts[axis]), r.plant.joint[axis] / D);
                        }
                        wrong = wrong || bad;
                        slowest = std::fmax(slowest, off);
                        strongest = std::fmax(strongest, strong);
                        cases++;
                    }
                }
            }
        }
        printf("%s: %d cases, off after at most %.2f s, above 1 V for at most %.2f s\n", kind.name, cases, slowest, strongest);
    }
    return wrong;
}

struct Case { const char *name; bool (*run)(); };
constexpr Case cases[] = {
    {"frozen", frozen}, {"mixed", mixed}, {"heat", heat}, {"probe", probe},
    {"takeover", takeover}, {"one-khz", one_khz}, {"turns", turns}, {"bank", bank}, {"outward", outward}, {"jerk", jerk}, {"waiting", waiting}, {"reported", reported}, {"railed", railed}, {"encoder", encoder_dies}
};
} // namespace

int main(int argc, char **argv)
{
    bool match = false;
    if (argc > 2) return 2;
    if (argc == 1) mounts();
    for (const auto &test : cases) {
        if (argc == 2 && strcmp(argv[1], test.name)) continue;
        match = true;
        printf("[%s]\n", test.name);
        const bool seen = test.run();
        check(test.name, !seen, seen);
    }
    return !match ? 2 : failures != 0;
}
