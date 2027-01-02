// The plant's parameters by name, so that a fit to recordings can read and write them.
// One file per board, one "name value" per line, # starts a comment. Every name must be there once.
#pragma once

#include <fstream>
#include <map>
#include <sstream>
#include <string>

#include "gimbal_plant.h"

namespace Sim {

// Calls f(name, value) for every physical parameter. Delays go through a double.
template <typename F> void each_parameter(Plant_Config &c, F f)
{
    const auto axes = [&f](const std::string &name, Vec &v, const char *const (&part)[3]) {
        for (int i = 0; i < 3; i++) f(name + "." + part[i], v[i]);
    };
    const char *const joint[3] = {"roll", "pitch", "yaw"}, *const xyz[3] = {"x", "y", "z"}, *const pair[3] = {"xy", "xz", "yz"};
    axes("torque_nm_per_v", c.torque_nm_per_v, joint);
    axes("back_emf_nms", c.back_emf_nms, joint);
    f("winding_s", c.winding_s);
    f("voltage_limit_v", c.voltage_limit_v);
    axes("torque_limit_nm", c.torque_limit_nm, joint);
    axes("coulomb_nm", c.coulomb_nm, joint);
    axes("viscous_nms", c.viscous_nms, joint);
    axes("cable_nm_per_rad", c.cable_nm_per_rad, joint);
    axes("cable_rest_rad", c.cable_rest_rad, joint);
    axes("camera_inertia", c.camera_inertia, xyz);
    axes("camera_product", c.camera_product, pair);
    axes("camera_moment_kgm", c.camera_moment_kgm, xyz);
    axes("roll_frame_inertia", c.roll_frame_inertia, xyz);
    axes("roll_frame_product", c.roll_frame_product, pair);
    axes("roll_frame_moment_kgm", c.roll_frame_moment_kgm, xyz);
    axes("yaw_frame_inertia", c.yaw_frame_inertia, xyz);
    axes("yaw_frame_product", c.yaw_frame_product, pair);
    axes("yaw_frame_moment_kgm", c.yaw_frame_moment_kgm, xyz);
    for (int i = 0; i < 3; i++) {
        f(std::string("stop_low_rad.") + joint[i], c.stop_rad[i][0]);
        f(std::string("stop_high_rad.") + joint[i], c.stop_rad[i][1]);
    }
    axes("imu_offset_m", c.imu_offset_m, xyz);
    f("gyro_noise_degs", c.gyro_noise_degs);
    f("accel_noise_g", c.accel_noise_g);
    f("gyro_noise_density", c.gyro_noise_density);
    f("accel_noise_density", c.accel_noise_density);
    axes("gyro_bias_degs", c.gyro_bias_degs, xyz);
    axes("encoder_error_rad", c.encoder_error_rad, joint);
    double demand = c.demand_delay_ticks, imu = c.imu_delay_ticks;
    f("demand_delay_ticks", demand);
    f("imu_delay_ticks", imu);
    c.demand_delay_ticks = static_cast<unsigned>(demand), c.imu_delay_ticks = static_cast<unsigned>(imu);
}

// Returns what is wrong, or nothing. The configuration is changed only if all is well.
inline std::string read_plant(std::istream &in, Plant_Config &config)
{
    std::map<std::string, double> given;
    std::string line, wrong;
    while (std::getline(in, line)) {
        std::istringstream words(line.substr(0, line.find('#')));
        std::string name, rest;
        double value;
        if (!(words >> name)) continue;
        if (!(words >> value) || words >> rest) return "no single number: " + line;
        if (!given.emplace(name, value).second) return "twice: " + name;
    }
    Plant_Config c = config;
    each_parameter(c, [&](const std::string &name, double &value) {
        const auto entry = given.find(name);
        if (entry == given.end()) {
            wrong = "missing: " + name;
            return;
        }
        value = entry->second;
        given.erase(entry);
    });
    if (wrong.empty() && !given.empty()) wrong = "unknown: " + given.begin()->first;
    if (wrong.empty()) config = c;
    return wrong;
}

}  // namespace Sim
