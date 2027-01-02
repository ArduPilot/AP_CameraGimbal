// SYNTHETIC random mechanisms inside the declared range.
#pragma once

#include <algorithm>
#include <cmath>
#include <random>

#include "../sim/gimbal_plant.h"

namespace Test {

// A solid made of simple parts. Axes are right, forward, up, from the point where the joints meet.
struct Solid {
    double mass{};
    Sim::Vec moment{}, inertia{}, product{};  // about that point, products as in the tensor

    // own: the part's inertia about its own centre
    void add(double kg, const Sim::Vec &own, const Sim::Vec &at)
    {
        const double square = at[0] * at[0] + at[1] * at[1] + at[2] * at[2];
        for (int i = 0; i < 3; i++) {
            moment[i] += kg * at[i];
            inertia[i] += own[i] + kg * (square - at[i] * at[i]);
        }
        product[0] -= kg * at[0] * at[1], product[1] -= kg * at[0] * at[2], product[2] -= kg * at[1] * at[2];
        mass += kg;
    }
    void box(double kg, const Sim::Vec &side, const Sim::Vec &at)
    {
        const double x = side[0] * side[0], y = side[1] * side[1], z = side[2] * side[2];
        add(kg, {kg * (y + z) / 12, kg * (x + z) / 12, kg * (x + y) / 12}, at);
    }
    void cylinder(double kg, double radius, double length, int axis, const Sim::Vec &at)
    {
        Sim::Vec own;
        own.fill(kg * (3 * radius * radius + length * length) / 12);
        own[axis] = kg * radius * radius / 2;
        add(kg, own, at);
    }
    // Shift the whole solid until it has this moment.
    void balance(const Sim::Vec &wanted)
    {
        const Sim::Vec centre{moment[0] / mass, moment[1] / mass, moment[2] / mass};
        Solid moved;
        const double square = centre[0] * centre[0] + centre[1] * centre[1] + centre[2] * centre[2];
        Sim::Vec own;
        for (int i = 0; i < 3; i++) own[i] = inertia[i] - mass * (square - centre[i] * centre[i]);
        moved.product = {product[0] + mass * centre[0] * centre[1], product[1] + mass * centre[0] * centre[2],
                         product[2] + mass * centre[1] * centre[2]};
        moved.add(mass, own, {wanted[0] / mass, wanted[1] / mass, wanted[2] / mass});
        *this = moved;
    }
};

inline Sim::Plant_Config random_plant(uint32_t seed)
{
    std::mt19937 random(seed);
    const auto uniform = [&random](double low, double high) { return std::uniform_real_distribution<double>(low, high)(random); };
    const auto log_uniform = [&uniform](double low, double high) { return low * std::pow(high / low, uniform(0, 1)); };
    Sim::Plant_Config c;
    c.seed = seed;
    for (int i = 0; i < 3; i++) {
        c.coulomb_nm[i] = log_uniform(5e-5, 8e-4);
        c.viscous_nms[i] = log_uniform(1e-6, 3e-5);
        c.camera_moment_kgm[i] = uniform(-3e-5, 3e-5);
    }
    // Declared range. What matters is K, the joint acceleration per volt: pitch 50 to
    // 400, roll and yaw 20 to 200 rad/s^2 per V, each for motors of 1.5 to 6 mN m per V.
    // Every axis draws its own K. The inertias come from parts a small camera gimbal could have,
    // so those of neighbours are tied together as in a real one: roll feels 0.4 to 3.4 times the
    // inertia of pitch, and yaw 1 to 6 times. Draws are repeated until the motors that go with them
    // are in range too. The frames are balanced, so the camera's moment is all the imbalance there is.
    for (bool fits = false; !fits;) {
        const double size = uniform(0.7, 1.5);
        const auto mm = [&](double low, double high) { return 1e-3 * size * uniform(low, high); };
        const auto grams = [&](double low, double high) { return 1e-3 * size * size * size * log_uniform(low, high); };
        Solid camera, roll, yaw;
        const double wide = mm(25, 45), deep = mm(20, 45), high = mm(22, 42);
        camera.box(grams(15, 70), {wide, deep, high}, {});
        const double lens = mm(8, 25);
        camera.cylinder(grams(3, 20), mm(6, 13), lens, 1, {0, (deep + lens) / 2, 0});
        camera.balance(c.camera_moment_kgm);
        // An L: the pitch motor beside the camera, an arm, and the roll motor behind it.
        const double side = (uniform(0, 1) < 0.5 ? -1 : 1) * (wide / 2 + mm(4, 10)), rear = -(deep / 2 + mm(6, 16));
        roll.cylinder(grams(4, 18), mm(7, 13), mm(5, 12), 0, {side, 0, 0});
        roll.box(grams(1, 6), {mm(2, 5), -rear, mm(8, 18)}, {side, rear / 2, 0});
        roll.cylinder(grams(4, 18), mm(7, 13), mm(5, 12), 1, {0, rear, 0});
        roll.balance({});
        // Another L: behind the roll motor and up to the yaw motor.
        const double top = high / 2 + mm(8, 18);
        yaw.box(grams(2, 10), {mm(8, 18), mm(2, 5), top}, {0, rear - mm(4, 10), top / 2});
        yaw.cylinder(grams(4, 20), mm(8, 15), mm(5, 12), 2, {0, 0, top});
        yaw.balance({});
        c.camera_inertia = camera.inertia, c.camera_product = camera.product;
        c.roll_frame_inertia = roll.inertia, c.roll_frame_product = roll.product;
        c.yaw_frame_inertia = yaw.inertia, c.yaw_frame_product = yaw.product;
        Sim::Vec felt;  // by each motor with the joints straight
        felt[Gimbal::PITCH] = camera.inertia[0];
        felt[Gimbal::ROLL] = camera.inertia[1] + roll.inertia[1];
        felt[Gimbal::YAW] = camera.inertia[2] + roll.inertia[2] + yaw.inertia[2];
        fits = true;
        for (int i = 0; i < 3; i++) {
            c.torque_nm_per_v[i] = felt[i] * (i == Gimbal::PITCH ? log_uniform(50, 400) : log_uniform(20, 200));
            c.back_emf_nms[i] = 0.02 * c.torque_nm_per_v[i];
            fits = fits && c.torque_nm_per_v[i] >= 1.5e-3 && c.torque_nm_per_v[i] <= 6.0e-3;
        }
    }
    c.winding_s = log_uniform(5e-5, 4e-4);
    c.demand_delay_ticks = random() % 2;
    c.imu_delay_ticks = random() % 2;
    return c;
}

}  // namespace Test
