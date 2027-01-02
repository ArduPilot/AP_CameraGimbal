// The simulated gimbal against formulas, energy and momentum. Nothing expected here comes from
// the simulator. Usage: test_plant [case]
//                       test_plant joint     one joint's path, for run_plant.py to compare sim/plant.py with
//                       test_plant speed     simulated seconds per second, and error against substeps
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

#include "../sim/plant_file.h"
#include "check.h"
#include "random_plant.h"
#include "stabiliser_rig.h"

namespace Test {
unsigned failures;
const char *requirement = "PLANT";
const char *test_case = "";
}  // namespace Test

namespace {
using namespace Sim;
using Gimbal::PITCH;
using Gimbal::ROLL;
using Gimbal::YAW;
using Test::DEG;
using Test::near;
using Test::yes;
constexpr float OFF[3]{};
constexpr double G = 9.80665;

Plant_Config quiet()
{
    Plant_Config c;
    c.camera_moment_kgm = c.gyro_bias_degs = {};
    c.gyro_noise_degs = c.accel_noise_g = 0;
    return c;
}
Plant_Config frictionless()
{
    Plant_Config c = quiet();
    c.viscous_nms = c.coulomb_nm = c.back_emf_nms = {};
    return c;
}
// Nothing symmetrical: every coupling between the axes is there.
Plant_Config lopsided()
{
    Plant_Config c = frictionless();
    c.camera_inertia = {1.4e-5, 1.7e-5, 2.0e-5};
    c.roll_frame_inertia = {1.2e-5, 0.9e-5, 0.8e-5};
    c.camera_product = {2e-6, -1.5e-6, 1e-6};
    c.roll_frame_product = {-3e-6, 1e-6, 0.5e-6};
    return c;
}

// Kinetic energy from the speed of each body, written out by hand.
double energy(const Plant_Config &c, const Vec &q, const Vec &v)
{
    const auto body = [](const Vec &i, const Vec &p, double x, double y, double z) {
        return 0.5 * (i[0] * x * x + i[1] * y * y + i[2] * z * z) + p[0] * x * y + p[1] * x * z + p[2] * y * z;
    };
    const double x = -v[YAW] * std::sin(q[ROLL]), z = v[YAW] * std::cos(q[ROLL]);
    const double cp = std::cos(q[PITCH]), sp = std::sin(q[PITCH]);
    return body(c.yaw_frame_inertia, c.yaw_frame_product, 0, 0, v[YAW]) +
           body(c.roll_frame_inertia, c.roll_frame_product, x, v[ROLL], z) +
           body(c.camera_inertia, c.camera_product, x + v[PITCH], cp * v[ROLL] + sp * z, cp * z - sp * v[ROLL]);
}
// The mass matrix is the energy's second derivative in speed. The energy is quadratic, so this is exact.
Mat mass(const Plant_Config &c, const Vec &q)
{
    Mat m;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            Vec a{}, b{}, both{};
            a[i] = 1, b[j] = 1, both[i] += 1, both[j] += 1;
            m[i][j] = energy(c, q, both) - energy(c, q, a) - energy(c, q, b);
        }
    }
    return m;
}
Vec times(const Mat &m, const Vec &v)
{
    Vec r{};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) r[i] += m[i][j] * v[j];
    return r;
}
Vec solved(Mat m, Vec t)  // Gauss-Jordan
{
    for (int i = 0; i < 3; i++) {
        for (int r = 0; r < 3; r++) {
            if (r == i) continue;
            const double f = m[r][i] / m[i][i];
            for (int k = 0; k < 3; k++) m[r][k] -= f * m[i][k];
            t[r] -= f * t[i];
        }
    }
    return {t[0] / m[0][0], t[1] / m[1][1], t[2] / m[2][2]};
}

void run(Gimbal_Plant &p, long ticks, const Base_Motion &base = {})
{
    while (ticks-- > 0) p.step(OFF, base);
}

void stop()
{
    const Plant_Config c = frictionless();
    const Vec q{0.4, c.stop_rad[PITCH][1], 0};
    Gimbal_Plant p(c);
    p.set_joint(q);
    p.disturb({0, 0.003, 0});  // straight into the pitch stop, which alone balances it
    Vec fastest{};
    for (unsigned k = 0; k < c.tick_hz; k++) {
        p.step(OFF, {});
        for (int i = 0; i < 3; i++) fastest[i] = std::max(fastest[i], std::fabs(p.joint_rads()[i]));
    }
    near("fastest roll in 1 s on the pitch stop, rad/s", fastest[ROLL], 0, 1e-5);
    near("fastest yaw in 1 s on the pitch stop, rad/s", fastest[YAW], 0, 1e-5);
    near("pitch stays at its stop, rad", p.joint_rad()[PITCH], q[PITCH], 1e-5);
}

void impact()
{
    // A stop gives an impulse about its own joint only and takes all its speed:
    // v' = v - M^-1 e (v_e / (M^-1)_ee)
    Plant_Config c = lopsided();
    for (unsigned substeps : {1u, 4u}) {
        c.substeps = substeps;
        const Vec v{1.5, 4.0, -2.0}, q{0.4, c.stop_rad[PITCH][1] - 1e-9, 0.3};
        Gimbal_Plant p(c);
        p.set_joint(q);
        p.set_speed(v);
        const Vec unit = solved(mass(c, q), {0, 1, 0});
        p.step(OFF, {});
        for (int i : {ROLL, YAW}) {
            near(i == ROLL ? "roll speed after pitch hits, rad/s" : "yaw speed after pitch hits, rad/s", p.joint_rads()[i],
                 v[i] - unit[i] * v[PITCH] / unit[PITCH], 0.02);
        }
        near("pitch does not bounce, rad/s", p.joint_rads()[PITCH], 0, 0.03);
        yes("an impact gives no energy", energy(c, p.joint_rad(), p.joint_rads()) < energy(c, q, v));
        run(p, 40);
        yes("pitch stays inside its stop", p.joint_rad()[PITCH] < c.stop_rad[PITCH][1] + 2e-3);
    }
}

void stiction()
{
    const Plant_Config c = quiet();
    Gimbal_Plant p(c);
    p.set_joint({0.4, 0, 0});
    p.disturb({0, 0.75 * c.coulomb_nm[PITCH], 0.75 * c.coulomb_nm[YAW]});
    run(p, 10 * c.tick_hz);
    for (int i : {ROLL, PITCH, YAW}) near("creep in 10 s under three quarters of the friction, rad", p.joint_rad()[i] - (i == ROLL ? 0.4 : 0), 0, 5e-6);

    // Sliding: constant friction, so v = (T - C) t / J, and then it stops after v J / C.
    Plant_Config s = frictionless();
    s.coulomb_nm = {4e-4, 4e-4, 4e-4};
    Gimbal_Plant slide(s);
    const double torque = 1e-3, J = s.camera_inertia[0], t = 0.02;
    slide.disturb({0, torque, 0});
    run(slide, std::lround(t * s.tick_hz));
    const double v = (torque - s.coulomb_nm[PITCH]) * t / J;
    near("speed when pushed beyond the friction, rad/s", slide.joint_rads()[PITCH], v, 1e-3 * v);
    slide.disturb({});
    const double from = slide.joint_rad()[PITCH];
    run(slide, std::lround(3 * v * J / s.coulomb_nm[PITCH] * s.tick_hz));
    near("friction stops it, rad/s", slide.joint_rads()[PITCH], 0, 1e-6);
    near("distance to rest, rad", slide.joint_rad()[PITCH] - from, v * v * J / (2 * s.coulomb_nm[PITCH]), 1e-3);
}

// J w' = T + F and tau T' = k V - b w - T, both from rest: the exact speed at t.
double wound(const Plant_Config &c, double volts, double force, double t)
{
    const double J = c.camera_inertia[0], tau = c.winding_s, b = c.back_emf_nms[PITCH];
    const double d = std::sqrt(1 - 4 * tau * b / J), slow = (-1 + d) / (2 * tau), fast = (-1 - d) / (2 * tau);
    const double final = (c.torque_nm_per_v[PITCH] * volts + force) / b;
    const double a = (force / J + fast * final) / (slow - fast);
    return a * std::expm1(slow * t) - (a + final) * std::expm1(fast * t);
}
double winding_error(Plant_Config c, unsigned substeps, double volts, double force, long ticks)
{
    c.substeps = substeps;
    Gimbal_Plant p(c);
    p.disturb({0, force, 0});
    const float v[3]{0, static_cast<float>(-volts), 0};
    for (long k = 0; k < ticks; k++) p.step(v, {});
    return p.joint_rads()[PITCH] / wound(c, volts, force, static_cast<double>(ticks) / c.tick_hz) - 1;
}

void winding()
{
    Plant_Config c = frictionless();
    c.back_emf_nms = Plant_Config{}.back_emf_nms;
    c.demand_delay_ticks = 0;
    c.stop_rad[PITCH][1] = 1000;
    for (double tau : {5e-5, 2e-4, 2e-3}) {
        c.winding_s = tau;
        for (unsigned substeps : {1u, 4u}) {
            for (long ticks : {1L, 8L, 2000L}) {
                near("speed from 1 V, relative error", winding_error(c, substeps, 1, 0, ticks), 0, 2e-3);
                near("speed from a push, relative error", winding_error(c, substeps, 0, 0.003, ticks), 0, 2e-3);
            }
        }
    }
    // Strong back EMF, so that its error shows. Halving the substep must quarter it.
    c.back_emf_nms[PITCH] = 1.2e-2;
    c.winding_s = 2e-4;
    const double one = std::fabs(winding_error(c, 2, 1, 0, 4)), two = std::fabs(winding_error(c, 4, 1, 0, 4));
    yes("error falls with the square of the substep", two < 0.3 * one);
    near("speed with strong back EMF, relative error", two, 0, 3e-4);
}

void limits()
{
    Plant_Config c = frictionless();
    c.demand_delay_ticks = 0;
    c.winding_s = 1e-6;
    const double J = c.camera_inertia[0], k = c.torque_nm_per_v[PITCH], t = 0.01;
    const auto speed = [&](double volts) {
        Gimbal_Plant p(c);
        const float v[3]{0, static_cast<float>(-volts), 0};
        for (long n = std::lround(t * c.tick_hz); n > 0; n--) p.step(v, {});
        return p.joint_rads()[PITCH];
    };
    near("no limit: k V t / J", speed(5), k * 5 * t / J, 1e-2);
    c.torque_limit_nm = {0.004, 0.004, 0.004};
    near("below the current limit: k V t / J", speed(1), k * t / J, 1e-2);
    near("at the current limit: T t / J", speed(5), 0.004 * t / J, 1e-2);
    near("at the current limit the other way", speed(-5), -0.004 * t / J, 1e-2);
    c.torque_limit_nm = {};
    c.voltage_limit_v = 2;
    near("at the voltage limit: k 2 V t / J", speed(5), k * 2 * t / J, 1e-2);
}

void cable()
{
    // A spring to 0.1 rad: swings as cos(sqrt(k / J) t), and a push T moves the rest by T / k.
    Plant_Config c = frictionless();
    c.cable_nm_per_rad = {0.01, 0.01, 0.01};
    const Vec J{c.camera_inertia[1] + c.roll_frame_inertia[1], c.camera_inertia[0],
                c.camera_inertia[2] + c.roll_frame_inertia[2] + c.yaw_frame_inertia[2]};
    for (int i : {ROLL, PITCH, YAW}) {
        c.cable_rest_rad = {};
        c.cable_rest_rad[i] = 0.1;
        Gimbal_Plant p(c);
        Vec q{};
        q[i] = 0.15;
        p.set_joint(q);
        const double t = 0.5;
        run(p, std::lround(t * c.tick_hz));
        near("swing on the cable, rad", p.joint_rad()[i], 0.1 + 0.05 * std::cos(std::sqrt(0.01 / J[i]) * t), 1e-5);
    }
    c.viscous_nms = {1e-3, 1e-3, 1e-3};
    c.cable_rest_rad = {0, 0.1, 0};
    Gimbal_Plant p(c);
    p.disturb({0, 5e-4, 0});
    run(p, 4 * c.tick_hz);
    near("rest under a push, rad", p.joint_rad()[PITCH], 0.1 + 5e-4 / 0.01, 1e-6);
}

void coupling()
{
    // From rest, every joint's acceleration is M^-1 T.
    for (unsigned seed = 0; seed < 20; seed++) {
        Plant_Config c = Test::random_plant(seed);
        c.coulomb_nm = c.viscous_nms = c.back_emf_nms = c.camera_moment_kgm = {};
        const Vec q{0.5 * std::sin(seed), 0.8 * std::cos(seed), 0.3}, torque{1e-3, -2e-3, 1.5e-3};
        Gimbal_Plant p(c);
        p.set_joint(q);
        p.disturb(torque);
        p.step(OFF, {});
        const Vec a = solved(mass(c, q), torque);
        double worst = 0, size = 0;
        for (int i = 0; i < 3; i++) worst = std::max(worst, std::fabs(p.joint_rads()[i] * c.tick_hz - a[i])), size = std::max(size, std::fabs(a[i]));
        near("acceleration from rest, relative error", worst / size, 0, 1e-3);
    }
}

double drift(unsigned substeps, double *momentum)
{
    Plant_Config c = lopsided();
    c.substeps = substeps;
    for (auto &range : c.stop_rad) range[0] = -100, range[1] = 100;
    const Vec q{0.28, -0.51, 0.2}, v{2.0, -3.0, 2.5};
    Gimbal_Plant p(c);
    p.set_joint(q);
    p.set_speed(v);
    const double start = energy(c, q, v), turn = times(mass(c, q), v)[YAW];
    double worst = 0;
    *momentum = 0;
    for (unsigned k = 0; k < c.tick_hz; k++) {
        p.step(OFF, {});
        worst = std::max(worst, std::fabs(energy(c, p.joint_rad(), p.joint_rads()) / start - 1));
        *momentum = std::max(*momentum, std::fabs(times(mass(c, p.joint_rad()), p.joint_rads())[YAW] / turn - 1));
    }
    return worst;
}

void coasting()
{
    double momentum;
    near("energy of a free gimbal over 1 s, relative drift", drift(4, &momentum), 0, 2e-3);
    near("its momentum about the yaw axis, relative drift", momentum, 0, 2e-3);
    yes("the drift falls with the substep", drift(16, &momentum) < 0.5 * drift(4, &momentum));
}

void weight()
{
    Plant_Config c = frictionless();
    const Vec m = c.camera_moment_kgm = {5e-6, 2e-5, 1e-5};
    {
        Gimbal_Plant p(c);
        p.step(OFF, {});
        const Vec a = solved(mass(c, {}), {G * m[0], -G * m[1], 0});
        for (int i = 0; i < 3; i++) near("acceleration under gravity, rad/s2", p.joint_rads()[i] * c.tick_hz, a[i], 2e-3);
    }
    // A pendulum: the energy stays, and pitch swings about the lowest point.
    c.camera_moment_kgm = {0, 0, -2e-5};
    Gimbal_Plant p(c);
    p.set_joint({0, 0.5, 0});
    const double J = c.camera_inertia[0], lift = 2e-5 * G;
    double worst = 0;
    for (int k = 0; k < 8000; k++) {
        p.step(OFF, {});
        const double v = p.joint_rads()[PITCH], q = p.joint_rad()[PITCH];
        worst = std::max(worst, std::fabs(0.5 * J * v * v - lift * (std::cos(q) - std::cos(0.5))));
    }
    near("energy of a pendulum over 2 s, share of its swing", worst / (lift * (1 - std::cos(0.5))), 0, 2e-3);
    // Sideways acceleration of the base is the same as weight.
    c.camera_moment_kgm = {0, 0, 1e-5};
    Gimbal_Plant pushed(c);
    Base_Motion base{};
    base.accel_mss = {0, 3, 0};
    pushed.step(OFF, base);
    near("pitch acceleration from a sideways push, rad/s2", pushed.joint_rads()[PITCH] * c.tick_hz, 1e-5 * 3 / J, 2e-3);
}

// World vector seen from the camera, undoing yaw, roll and pitch one after the other.
Vec seen(Vec w, const Vec &turn)
{
    const auto undo = [&w](int i, int j, double a) {
        const double u = w[i], b = w[j];
        w[i] = u * std::cos(a) + b * std::sin(a);
        w[j] = b * std::cos(a) - u * std::sin(a);
    };
    undo(0, 1, turn[YAW]), undo(2, 0, turn[ROLL]), undo(1, 2, turn[PITCH]);
    return w;
}
double count_error(const int16_t *words, const Vec &camera, double per_unit)
{
    return std::max({std::fabs(words[0] - per_unit * camera[0]), std::fabs(words[1] - per_unit * camera[2]),
                     std::fabs(words[2] + per_unit * camera[1])});
}

void sensors()
{
    Plant_Config c = quiet();
    c.imu_delay_ticks = 0;
    c.coulomb_nm = {1, 1, 1};  // joints are fixed
    c.imu_offset_m = {0, 0.03, 0};
    Base_Motion base{};
    base.angle_rad = {0.25, -0.3, 0.5};
    base.accel_mss = {1, -2, 0.5};
    Gimbal_Plant p(c);
    p.set_base(base);
    double turn_error = 0, force_error = 0;
    const double rate = 4, tick = 1.0 / c.tick_hz;  // speeds up at 4 rad/s2 about the vertical
    for (int k = 1; k <= 4000; k++) {
        const double t = k * tick, w = rate * t;
        base.angle_rad[YAW] = 0.5 + rate * t * t / 2;
        p.step(OFF, base);
        const auto raw = p.imu();
        // The IMU sits at r in the camera. Turning about the vertical adds w' x r + w x (w x r).
        const Vec up = seen({0, 0, 1}, base.angle_rad), r = c.imu_offset_m;
        const double along = up[0] * r[0] + up[1] * r[1] + up[2] * r[2];
        const Vec side{up[1] * r[2] - up[2] * r[1], up[2] * r[0] - up[0] * r[2], up[0] * r[1] - up[1] * r[0]};
        Vec f = seen({1, -2, G + 0.5}, base.angle_rad), g;
        for (int i = 0; i < 3; i++) {
            f[i] += rate * side[i] + w * w * (up[i] * along - r[i]);
            g[i] = w * up[i];
        }
        if (k < 3) continue;  // a base at rest starts to turn within a tick, which poses cannot show
        turn_error = std::max(turn_error, count_error(raw.gyro, g, 65.536 / DEG));
        force_error = std::max(force_error, count_error(raw.accel, f, 4096 / G));
    }
    near("gyro on a turning base, counts", turn_error, 0, 1);
    near("accelerometer 30 mm from the axes on a turning and accelerating base, counts", force_error, 0, 2);

    // Pitch sped up by a steady torque: w' r along the path and w^2 r towards the axis.
    c = frictionless();
    c.imu_delay_ticks = 0;
    c.imu_offset_m = {0, 0.03, 0};
    c.stop_rad[PITCH][1] = 100;
    Gimbal_Plant spin(c);
    spin.disturb({0, 0.003, 0});
    const double a = 0.003 / c.camera_inertia[0];
    run(spin, 400);
    const double q = spin.joint_rad()[PITCH], w = spin.joint_rads()[PITCH];
    near("speed of the spinning camera, rad/s", w, a * 0.1, 1e-3);
    near("its angle, rad", q, a * 0.01 / 2, 1e-3);
    const auto raw = spin.imu();
    near("force towards the axis, g", -raw.accel[2] / 4096.0, (G * std::sin(q) - w * w * 0.03) / G, 0.01);
    near("force along the path, g", raw.accel[1] / 4096.0, (G * std::cos(q) + a * 0.03) / G, 0.01);

    // A heavy round camera on light frames without friction stays still in space when the base turns.
    c.roll_frame_inertia = c.yaw_frame_inertia = {1e-10, 1e-10, 1e-10};
    Gimbal_Plant free(c);
    for (int k = 1; k <= 4000; k++) {
        const double s = std::sin(6 * k * tick);
        free.step(OFF, {{0.2 * s, -0.15 * s, 0.3 * s}, {}});
    }
    near("camera pitch in space, rad", free.camera().pitch_rad, 0, 1e-4);
    near("camera roll in space, rad", free.camera().roll_rad, 0, 1e-4);
    near("camera yaw in space, rad", free.camera().yaw_rad, 0, 1e-4);

    // A magnet off centre reads the angle wrong once per turn.
    c.encoder_error_rad = {0, 0.02, 0};
    Gimbal_Plant magnet(c);
    magnet.set_joint({0, 0.5, 0});
    const int counts = static_cast<int16_t>(static_cast<uint16_t>(magnet.encoder().count[PITCH] - neutral_count(PITCH)) << 4) >> 4;
    near("encoder with an off-centre magnet, counts", counts, (0.5 + 0.02 * std::sin(0.5 + PITCH)) * 4096 / (2 * M_PI), 0.5);
}

void delay()
{
    for (unsigned ticks : {0u, 1u, 15u, 16u, 17u, 200u}) {
        Plant_Config c = quiet();
        c.imu_delay_ticks = ticks;
        Gimbal_Plant p(c);
        Base_Motion base{};
        for (int k = 0; k < 300; k++) p.step(OFF, base), p.imu();
        base.accel_mss[0] = G / 4;
        unsigned seen_after = 0;
        for (;; seen_after++) {
            p.step(OFF, base);
            if (p.imu().accel[0] == 1024 || seen_after > 1000) break;
        }
        near("ticks until the IMU shows a push", seen_after, ticks, 0);

        c = frictionless();
        c.demand_delay_ticks = ticks;
        Gimbal_Plant q(c);
        for (int k = 0; k < 300; k++) q.step(OFF, {});
        const float v[3]{0, -1, 0};
        unsigned moves_after = 0;
        for (;; moves_after++) {
            q.step(v, {});
            if (q.joint_rads()[PITCH] > 1e-3 || moves_after > 1000) break;
        }
        near("ticks until the motor follows a demand", moves_after, ticks, 0);
    }
}

void noise()
{
    // White noise of density n: one sample spreads n sqrt(f / 2), and the mean over T has n / sqrt(2 T) at any rate.
    for (unsigned hz : {1000u, 4000u, 8000u}) {
        Plant_Config c = quiet();
        c.tick_hz = hz;
        c.substeps = 1;
        c.gyro_noise_density = 0.05;
        c.accel_noise_density = 0.001;
        Gimbal_Plant p(c);
        double gyro = 0, accel = 0, means = 0;
        const int windows = 1000, each = static_cast<int>(hz / 100);
        for (int k = 0; k < windows; k++) {
            double sum = 0;
            for (int n = 0; n < each; n++) {
                p.step(OFF, {});
                const auto raw = p.imu();
                gyro += std::pow(raw.gyro[0] / 65.536, 2), accel += std::pow(raw.accel[0] / 4096.0, 2);
                sum += raw.gyro[0] / 65.536;
            }
            means += std::pow(sum / each, 2);
        }
        // Five standard deviations of the estimate itself.
        near("spread of gyro samples over n sqrt(f / 2)", std::sqrt(gyro / windows / each) / (0.05 * std::sqrt(hz / 2.0)), 1, 5 / std::sqrt(2.0 * windows * each));
        near("spread of accelerometer samples over n sqrt(f / 2)", std::sqrt(accel / windows / each) / (0.001 * std::sqrt(hz / 2.0)), 1, 5 / std::sqrt(2.0 * windows * each));
        near("spread of 10 ms means over n / sqrt(2 T)", std::sqrt(means / windows) / (0.05 / std::sqrt(0.02)), 1, 5 / std::sqrt(2.0 * windows));
    }
}

// A solid's tensor T has all of trace(T) / 2 - T positive definite: those are its integrals of x x^T.
bool solid(const Vec &i, const Vec &p)
{
    const double half = (i[0] + i[1] + i[2]) / 2, a = half - i[0], b = half - i[1], c = half - i[2];
    return a > 0 && a * b - p[0] * p[0] > 0 && a * (b * c - p[2] * p[2]) + p[0] * (p[1] * p[2] - p[0] * c) + p[1] * (p[0] * p[2] - b * p[1]) > 0;
}

void solids()
{
    int good = 0, in_range = 0;
    double least = 1e9, most = 0;
    for (unsigned seed = 0; seed < 1000; seed++) {
        const Plant_Config c = Test::random_plant(seed);
        good += solid(c.camera_inertia, c.camera_product) && solid(c.roll_frame_inertia, c.roll_frame_product) &&
                solid(c.yaw_frame_inertia, c.yaw_frame_product);
        const Mat m = mass(c, {});
        bool fits = true;
        for (int i = 0; i < 3; i++) {
            const double k = c.torque_nm_per_v[i] / m[i][i];
            fits = fits && k > (i == PITCH ? 49.9 : 19.9) && k < (i == PITCH ? 400.1 : 200.1) && c.torque_nm_per_v[i] >= 1.5e-3 && c.torque_nm_per_v[i] <= 6e-3;
            least = std::min(least, k), most = std::max(most, k);
        }
        in_range += fits;
    }
    near("random gimbals whose bodies are all solids, of 1000", good, 1000, 0);
    near("random gimbals in the declared range, of 1000", in_range, 1000, 0);
    yes("they fill the range", least < 25 && most > 350);
    // The plant refuses a body that cannot exist.
    fflush(stdout);
    const pid_t child = fork();
    if (child == 0) {
        fclose(stderr);
        Plant_Config c;
        c.camera_inertia = {1e-5, 1e-5, 3e-5};
        Gimbal_Plant p(c);
        _exit(0);
    }
    int status = 0;
    waitpid(child, &status, 0);
    yes("an impossible inertia is refused", WIFSIGNALED(status) && WTERMSIG(status) == SIGABRT);
}

void board_file()
{
    const std::string path = std::string(__FILE__).substr(0, std::string(__FILE__).rfind('/')) + "/../boards/siyi_a8/plant.txt";
    std::ifstream in(path);
    std::stringstream text;
    text << in.rdbuf();
    const auto wrong = [](const std::string &content, Plant_Config &c) {
        std::istringstream stream(content);
        return read_plant(stream, c);
    };
    Plant_Config read, built_in;
    each_parameter(read, [](const std::string &, double &v) { v = 77; });
    yes("the A8's file is complete", wrong(text.str(), read).empty());
    // Until something is measured, both say the same.
    std::vector<double> a, b;
    each_parameter(read, [&a](const std::string &, double &v) { a.push_back(v); });
    each_parameter(built_in, [&b](const std::string &, double &v) { b.push_back(v); });
    yes("and equals the built-in gimbal", a == b);
    Plant_Config c;
    yes("an unknown name is refused", !wrong(text.str() + "\nmass 3\n", c).empty());
    yes("a name given twice is refused", !wrong(text.str() + "\nwinding_s 3\n", c).empty());
    yes("a missing name is refused", !wrong("winding_s 3\n", c).empty());
    yes("a word for a number is refused", !wrong("winding_s fast\n", c).empty());
    near("a refused file changes nothing", c.winding_s, built_in.winding_s, 0);
}

// Pitch alone: 2 mNm for 0.1 s, then nothing, into the stop at 0.1 rad. One line every 10 ms.
void joint()
{
    Plant_Config c = frictionless();
    c.camera_inertia = {2e-4, 2e-4, 2e-4};
    c.viscous_nms = {4e-4, 4e-4, 4e-4};
    c.stop_rad[PITCH][1] = 0.1;
    Gimbal_Plant p(c);
    for (int k = 1; k <= 40; k++) {
        p.disturb({0, k <= 10 ? 2e-3 : 0, 0});
        run(p, c.tick_hz / 100);
        printf("%.9g %.9g\n", p.joint_rad()[PITCH], p.joint_rads()[PITCH]);
    }
}

void speed()
{
    for (unsigned substeps : {1u, 2u, 4u, 8u}) {
        double momentum;
        const double lost = drift(substeps, &momentum);
        Plant_Config w = frictionless();
        w.back_emf_nms = Plant_Config{}.back_emf_nms;
        w.demand_delay_ticks = 0;
        Plant_Config c;
        c.substeps = substeps;
        Gimbal_Plant p(c);
        const double seconds = 20;
        const auto start = std::chrono::steady_clock::now();
        for (long k = 0; k < std::lround(seconds * c.tick_hz); k++) {
            const float v = static_cast<float>(0.5 * std::sin(k * 0.01));
            const float q[3]{v, v, v};
            p.step(q, {{0.1 * std::sin(k * 1e-3), 0, 0}, {}});
            p.imu();
        }
        const double taken = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        printf("%u substeps: %.0f x real time, first tick of 1 V %+.4f %%, free energy drift %.1e, momentum %.1e\n", substeps,
               seconds / taken, 100 * winding_error(w, substeps, 1, 0, 1), lost, momentum);
    }
}

const Test::Case CASES[] = {
    {"PLANT-STOP", "stop", stop},         {"PLANT-STOP", "impact", impact},       {"PLANT-FRICTION", "stiction", stiction},
    {"PLANT-MOTOR", "winding", winding},  {"PLANT-MOTOR", "limits", limits},      {"PLANT-CABLE", "cable", cable},
    {"PLANT-BODIES", "coupling", coupling}, {"PLANT-BODIES", "coasting", coasting}, {"PLANT-BODIES", "weight", weight},
    {"PLANT-SENSORS", "sensors", sensors}, {"PLANT-SENSORS", "delay", delay},     {"PLANT-SENSORS", "noise", noise},
    {"PLANT-SOLID", "solids", solids},     {"PLANT-FILE", "file", board_file},
};
}  // namespace

int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "speed")) return speed(), 0;
    if (argc == 2 && !strcmp(argv[1], "joint")) return joint(), 0;
    bool found = false;
    for (const Test::Case &entry : CASES) {
        if (argc > 1 && strcmp(argv[1], entry.name)) continue;
        found = true;
        const Test::Case one[] = {entry};
        Test::run(one);
    }
    return !found ? 2 : Test::failures ? 1 : 0;
}
