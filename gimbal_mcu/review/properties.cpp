// Random sequences of commands, owners, pauses, sensor faults and modes against rules that always hold:
//   ceiling  no voltage above what the state allows: 5 V while stabilising, 2 V otherwise or while reduced
//   target   an axis that no live command selects keeps its target
//   neutral  after the heat rule asked for the neutral pose, a held yaw joint is not driven further from it
//   off      no drive from a stop until the next arm
//   cause    no fault without the evidence that it needs
// The motors are wired right, so OPPOSED is never right. properties [first seed] [count]
#include "rig.h"
#include "../boards/siyi_a8/hardware/motor_load.h"
#include <map>
#include <memory>
#include <string>

namespace {
std::map<std::string, int> broken;

struct Run {
    std::mt19937_64 random;
    unsigned seed;
    Rig r;
    double swing_dps = 0, swing_s = 0;  // one fast turn of the vehicle, and its highest speed
    double wind[3]{};
    // A hand or an obstacle: the joint rests at hold_at, gives way a little to its motor and trembles.
    bool held[3]{};
    double hold_at[3]{}, soft = 0, tremble = 0, trembling = 0;
    // What the rules need to remember
    uint8_t selected = 0;
    double motion_end = 0;
    Source owner = Source::VEHICLE;
    double target[3]{NAN, NAN, NAN}, idle_since[3]{}, beyond_s[3]{}, neutral_since = -1;
    double sensor_bad = -9, lost = 0, held_last = -9, held_since = 0, quiet = 0, dead_until = 0;
    bool past = false, stopped = true, dead_encoder = false;
    int faulted = 0, moved[3]{}, inside[3]{};
    double over[3]{};
    uint64_t over_tick[3]{};
    Stabiliser_State before = Stabiliser_State::OFF;
    uint64_t changed = 0;

    explicit Run(unsigned s) : random(s * 7919ULL + 1), seed(s), r(s % 5 == 0, s % 4 ? Timing_Rule::FLIGHT : Timing_Rule::BENCH) {}

    double u(double low = 0, double high = 1) { return std::uniform_real_distribution<double>(low, high)(random); }
    bool chance(double p) { return u() < p; }
    int pick(int n) { return int(random() % unsigned(n)); }
    bool bench() const { return r.timing == Timing_Rule::BENCH; }

    void wrong(const char *rule, int axis, double seen)
    {
        if (broken[rule]++ < 6) {
            printf("seed %u, %.3f s, %s, axis %d: %.3f, state %d, faults %#x, sensors %#x%s\n", seed, r.t(), rule, axis, seen,
                   int(r.state()), r.out.fault_bits, r.pointing.status().sensor_faults, bench() ? ", bench" : "");
        }
    }

    void begin()
    {
        for (double &w : wind) { w = chance(.5) ? u(0, 6) * D : 0; }
        if (chance(.4)) {  // odd angles, often near or beyond the travel of yaw
            r.plant.joint = {u(-20, 20) * D, u(-80, 20) * D, (chance(.6) ? (chance(.5) ? 1 : -1) * u(130, 150) : u(-120, 120)) * D};
            if (chance(.7)) { hold(YAW); }
        } else if (chance(.15)) {  // against something soft at the very end of its travel
            r.plant.joint[YAW] = (chance(.5) ? 1 : -1) * u(137.6, 138) * D;
            hold(YAW);
            soft = u(.05, .25) * D;
            tremble = .1 * D;
        }
        if (chance(.3)) {
            swing_dps = (chance(.5) ? 1 : -1) * u(100, 450);
            swing_s = u(.2, 1.5);
        }
        r.vehicle = [this](double t) {
            Own::Vehicle v{};
            for (int i = 0; i < 3; i++) { v.rpy[i] = wind[i] * std::sin(2 * M_PI * (.3 + .2 * i) * t); }
            const double part = std::fmin(std::fmax((t - swing_s) / .4, 0), 1);
            v.rpy[2] += swing_dps * D * .2 * (part - std::sin(2 * M_PI * part) / (2 * M_PI));
            return v;
        };
        r.tamper = [this](Rig &x) { touch(x); };
        r.aided = chance(.5);
    }

    void hold(int axis)
    {
        held[axis] = true;
        held_since = r.t();
        hold_at[axis] = r.plant.joint[axis];
        soft = chance(.5) ? u(0, .25) * D : 0;
        tremble = chance(.5) ? u(0, .1) * D : 0;  // less than a trial takes for an answer
    }

    void push(Rig &x)
    {
        if (fabs(x.plant.joint[YAW]) > 166 * D) {  // the stop
            x.plant.joint[YAW] = std::copysign(166 * D, x.plant.joint[YAW]);
            x.plant.rate[YAW] = 0;
        }
        for (int i = 0; i < 3; i++) {
            if (held[i]) {
                const double drive = i == PITCH ? -x.volts[i] : x.volts[i];  // q voltage to the joint's sense
                x.plant.joint[i] += .05 * (hold_at[i] + trembling + soft * drive - x.plant.joint[i]);
                x.plant.rate[i] = 0;
                x.in.encoder.count[i] = x.plant.count(i, Sim::neutral_count(i));
                held_last = x.t();
            }
        }
    }

    void touch(Rig &x)
    {
        if (x.tick % 40 == 0) { trembling = u(-1, 1) * tremble; }
        push(x);
        if (x.t() < dead_until) {
            sensor_bad = x.t();
            if (dead_encoder) { x.in.encoder.valid_axes = 3; } else { x.in.imu_valid = false; }
        }
    }

    void tick(const Command *c = nullptr)
    {
        const bool was_armed = r.armed;
        r.step(c);
        stopped = stopped && !(r.armed && !was_armed);
        judge();
    }

    void send(Command c)
    {
        const uint64_t now = (r.tick + 1) * 250;
        c.receipt_us = now;
        c.expiry_us += now;
        r.last = Command_Result::NONE;
        bool taken = false;
        for (int i = 0; i < 6; i++) {
            tick(i ? nullptr : &c);
            if (!taken && r.last == Command_Result::ACCEPTED && c.mode != Mode::KEEP_ALIVE) {
                taken = true;
                selected = c.mode == Mode::HOLD ? 0 : c.axes;
                motion_end = double(c.expiry_us) * 1e-6;
                neutral_since = c.mode == Mode::HOLD ? neutral_since : -1;
                owner = c.source;
                for (int a = 0; a < 3; a++) { idle_since[a] = r.t(); target[a] = NAN; }
            }
        }
    }

    // For how long each joint has been past its travel or near its highest speed, as the controller's encoder sees it.
    void watch_limits()
    {
        for (int i = 0; i < 3; i++) {
            const Axis_Profile &axis = sim_a8_voltage_profile.axis[i];
            const double counts = int((r.in.encoder.count[i] - Sim::neutral_count(i) + 6144) % 4096) - 2048;
            const double joint = (i == PITCH ? 1 : -1) * counts * 2 * M_PI / 4096;
            const bool now = joint > axis.max_rad + axis.travel_margin_rad || joint < axis.min_rad - axis.travel_margin_rad ||
                             fabs(r.pointing.status().rate_rads[i]) > .99 * axis.overspeed_rads;
            inside[i] = now ? 0 : inside[i] + 1;
            beyond_s[i] = inside[i] >= 8 ? 0 : beyond_s[i] + .00025;  // the controller looks each millisecond, and is judged up to one later
        }
    }

    void judge()
    {
        const double t = r.t();
        const Stabiliser_State state = r.state();
        const auto &status = r.pointing.status();
        // The status is refreshed once per millisecond, so it must be the same before and after what is judged.
        if (state != before) { before = state; changed = r.tick; }
        const bool settled = r.tick - changed > 8;
        for (uint8_t i = 0; i < 3; i++) {
            const double volts = fabs(r.out.axis[i].voltage_v);
            const double most = state == Stabiliser_State::STABILISE && !r.pointing.motor_load().reduced[i] ? 5 : 2;
            if (!over[i] && settled && volts > most + 1e-3) {
                over[i] = volts;
                over_tick[i] = r.tick;
            }
            if (over[i] && r.tick - over_tick[i] == 5) {
                if (settled) { wrong("ceiling", i, over[i]); }
                over[i] = 0;
            }
            if (stopped && (volts > 0 || r.out.enabled_axes)) { wrong("off", i, volts); }
        }
        if (r.out.recentre) { neutral_since = t; selected = 0; }
        watch_limits();
        if (r.tick % 4) { return; }

        const bool active = r.out.state == State::ACTIVE;
        if (!active) { selected = 0; neutral_since = -1; }
        if (selected && t >= motion_end - .002) {
            for (int a = 0; a < 3; a++) { idle_since[a] = selected >> a & 1 ? t : idle_since[a]; }
            selected = t >= motion_end ? 0 : selected;
        }
        for (uint8_t i = ROLL; i <= PITCH; i++) {
            const bool comparable = active && state == Stabiliser_State::STABILISE && settled && !(selected >> i & 1) && neutral_since < 0 &&
                                    !(status.limited_axes >> i & 1) && t - idle_since[i] > .01 && t - sensor_bad > 1;
            const double angle = i == PITCH && status.mount == Mount::INVERTED ? -status.angle_rad[i] : status.angle_rad[i];
            const double now = angle + r.pointing.stabiliser().angle_loop(i).error();
            if (!comparable) {
                target[i] = NAN;
            } else if (std::isnan(target[i])) {
                target[i] = now;
            } else if (fabs(now - target[i]) <= 1.0 * D) {
                moved[i] = 0;
            } else if (++moved[i] == 3) {  // one sample may be from after a change of state
                wrong("target", i, (now - target[i]) / D);
                target[i] = now;
            }
        }
        if (neutral_since >= 0 && t - neutral_since > 3 && t - changed * 250e-6 > 1 && t - held_since > 1 && held[YAW] &&
            state == Stabiliser_State::LEVEL && fabs(r.out.setpoint_rad[YAW]) > fabs(r.plant.joint[YAW]) + 3 * D) {
            wrong("neutral", YAW, r.out.setpoint_rad[YAW] / D);
            neutral_since = -1;
        }
        const bool fault = r.out.state == State::FAULT;
        const double needed = bench() || stopped ? .00025 : .045;  // only a drive in flight waits
        stopped = stopped || fault;
        faulted = fault ? faulted + 1 : 0;
        for (int i = 0; i < 3 && faulted == 1; i++) {  // the drive pushed the joint on, past either limit
            past = (i && past) || beyond_s[i] >= needed;
        }
        if (faulted == 3) { cause(); }  // the sensor bits are in the status by then
    }

    void cause()
    {
        const uint32_t f = r.out.fault_bits;
        uint32_t right = r.t() - sensor_bad < .3 ? ~fault_bit(Fault::OPPOSED) : 0U;
        right |= past ? fault_bit(Fault::OUT_OF_TRAVEL) | fault_bit(Fault::OVERSPEED) : 0U;
        // An obstacle that turns a joint along with the vehicle cannot be told from an encoder that stands still.
        right |= r.t() - held_last < .5 && r.pointing.status().sensor_faults == sensor_fault_bit(Sensor_Fault::ENCODER_STUCK) ? fault_bit(Fault::AXIS_INVALID) : 0U;
        right |= r.pointing.controller().load().off() ? fault_bit(Fault::OVERLOAD) : 0U;
        if (f & ~right) { wrong("cause", -1, f & ~right); }
    }

    void pause()
    {
        const int ms = chance(.5) ? 6 + pick(20) : 1 + pick(4);
        if (bench() || lost + ms * 1e-3 > .08) { return; }  // neither may fault: see Timing_Rule
        lost += ms * 1e-3 + .002;
        for (int i = 0; i < 3; i++) {  // a hand may move what it holds meanwhile
            if (held[i] && ms > 5 && chance(.6)) {
                hold_at[i] -= std::copysign(u(0, 1.5) * D, hold_at[i]);
                r.plant.joint[i] = hold_at[i];
            }
        }
        for (int i = 0; i < ms; i++) {
            r.pause(1);
            push(r);
        }
    }

    void command()
    {
        static const Mode modes[] = {Mode::RATE, Mode::RATE, Mode::RATE, Mode::ANGLE, Mode::ANGLE, Mode::HOLD, Mode::RECENTER};
        const Mode mode = modes[pick(7)];
        const uint8_t axes = uint8_t(1 + pick(7)), earth = mode == Mode::RATE || mode == Mode::ANGLE ? axes & (chance(.4) ? 7 : 3) : 0;
        const double size = mode == Mode::RATE ? 50 * D : 60 * D;
        const Source from = chance(.7) ? owner : chance(.5) ? Source::VEHICLE : Source::CAMERA;
        Command c = order(mode, axes, earth, u(-.3, .3) * size, u(-1, .3) * size, u(-1, 1) * size, u(.2, 2), from);
        c.takeover = true;
        send(c);
    }

    void act()
    {
        switch (pick(12)) {
        case 0: case 1: case 2: case 3:
            command();
            while (chance(.6)) {  // the next one replaces a motion that is still going on
                for (int i = pick(1600); i > 0; i--) { tick(); }
                command();
            }
            break;
        case 4: pause(); break;
        case 5: hold(pick(3)); break;
        case 6: case 7: for (bool &h : held) { h = false; } break;
        case 8:
            if (chance(.3)) { dead_until = r.t() + u(0, .03); dead_encoder = chance(.5); }
            break;
        case 9:
            if (chance(.3)) { r.pointing.disarm(); stopped = true; r.auto_arm = r.armed = false; tick(); }
            break;
        case 10:
            if (r.out.state == State::FAULT) { r.pointing.clear_fault(); }
            r.auto_arm = true;
            r.armed = r.armed && r.out.state == State::ACTIVE;
            break;
        case 11:
            if (chance(.4)) {  // almost hot enough for the neutral pose
                Motor_Load_State warm = r.pointing.motor_load();
                for (uint32_t &hot : warm.hot_us) { hot = (bench() ? Siyi_A8::MOTOR_LOAD.bench : Siyi_A8::MOTOR_LOAD.flight).recentre_us - 300000; }
                if (chance(.6)) {  // by a pan that something blocks
                    hold(YAW);
                    send(order(Mode::RATE, 4, 0, 0, 0, std::copysign(40 * D, u(-1, 1)), 1, owner));
                }
                r.pointing.restore_motor_load(warm);
                quiet = 4;  // long enough to see what comes of it
            }
            break;
        }
    }

    void fly(double seconds)
    {
        begin();
        double next = u(.1, 1.5), alive = 1;
        while (r.t() < seconds) {
            tick();
            // A trial of the monitor is short, and the moment where a pause matters.
            if (r.pointing.controller().testing(YAW) && chance(.0005)) { pause(); }
            if (r.t() >= next) {
                quiet = 0;
                act();
                next = r.t() + quiet + (chance(.3) ? u(.02, .3) : u(.3, 2));
            }
            if (r.t() >= alive) {
                send(order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0, 1, owner));
                alive = r.t() + 1;
            }
        }
    }
};

// What a pilot and the weather do on a good day.
void normal()
{
    int tripped = 0;
    for (unsigned seed = 1; seed <= 12; seed++) {
        Rig r(seed % 2);
        std::mt19937 random(seed);
        const auto u = [&random](double low, double high) { return std::uniform_real_distribution<double>(low, high)(random); };
        r.aided = seed % 3;
        r.plant.joint = {u(-20, 20) * D, u(-80, 20) * D, u(-130, 130) * D};
        const double pan = seed % 4 == 0 ? 140 * D : 0;  // fast follow, 70 deg/s
        r.vehicle = [pan](double t) {
            const double gust = std::fmin(t / 3, 1);
            return Own::Vehicle{{gust * 12 * D * std::sin(5 * t), gust * 9 * D * std::sin(3.7 * t + 1), gust * 8 * D * std::sin(2.3 * t) + pan * std::sin(.5 * t)}, {}};
        };
        double lost = 0;
        for (int i = 0; i < 20; i++) {
            r.fly(1, i < 5 ? order(Mode::KEEP_ALIVE, 0, 0, 0, 0, 0) : i % 2 ? order(Mode::RATE, 6, 2, 0, u(-30, 20) * D, u(-60, 60) * D)
                                                                            : order(Mode::ANGLE, 7, 3, 0, u(-60, 10) * D, u(-90, 90) * D));
            const int ms = int(u(2, 20));
            if (lost + ms < 80) { lost += ms; r.pause(ms); }
        }
        const bool bad = r.out.fault_bits || r.pointing.status().sensor_faults || r.out.state != State::ACTIVE;
        if (bad) { printf("normal flight %u: faults %#x, sensors %#x\n", seed, r.out.fault_bits, r.pointing.status().sensor_faults); }
        tripped += bad;
    }
    check("gusts, fast follow, odd starts and short pauses trip nothing, flights", !tripped, tripped);
}
}  // namespace

int main(int argc, char **argv)
{
    const unsigned first = argc > 1 ? unsigned(atoi(argv[1])) : 1, count = argc > 2 ? unsigned(atoi(argv[2])) : 300;
    for (unsigned seed = first; seed < first + count; seed++) {
        std::make_unique<Run>(seed)->fly(12);
    }
    for (const char *rule : {"ceiling", "target", "neutral", "off", "cause"}) {
        check((std::string("rule holds: ") + rule).c_str(), !broken[rule], broken[rule]);
    }
    normal();
}
