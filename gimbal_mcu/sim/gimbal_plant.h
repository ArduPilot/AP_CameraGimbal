// Synthetic three-axis gimbal on a moving base, for host tests only.
//
// Every number here is INVENTED. The A8 Mini's torque constant, winding, inertia,
// balance and friction have not been measured. The structure is real. MuJoCo solves the
// coupled rigid bodies (yaw, roll, pitch from outside in), their weight, dry friction, stops,
// cable and what the accelerometer feels. This layer adds the motor winding with back EMF,
// whole-tick delays, the base's motion, and quantised, noisy sensors.
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <random>

#include "../core/stabiliser.h"

namespace Sim {

using Vec = std::array<double, 3>;
using Mat = std::array<Vec, 3>;

struct Plant_Config {
    // Index order roll, pitch, yaw, as in the core.
    Vec torque_nm_per_v{3.0e-3, 3.0e-3, 3.0e-3};
    Vec back_emf_nms{6.0e-5, 6.0e-5, 6.0e-5};  // drag torque per rad/s from the winding
    Vec coulomb_nm{4.0e-4, 4.0e-4, 4.0e-4};
    Vec viscous_nms{1.0e-5, 1.0e-5, 1.0e-5};
    // Each body about the point where the three axes meet, in its own axes. Masses are not here:
    // about that point only these ten numbers per body can be seen from the outside.
    Vec camera_inertia{1.5e-5, 1.5e-5, 1.5e-5};  // Ixx, Iyy, Izz in kg m^2
    Vec roll_frame_inertia{1.0e-5, 1.0e-5, 1.0e-5};
    Vec yaw_frame_inertia{1.0e-5, 1.0e-5, 1.0e-5};
    Vec camera_product{}, roll_frame_product{}, yaw_frame_product{};  // Ixy, Ixz, Iyz as in the tensor
    Vec camera_moment_kgm{5.0e-6, 2.0e-5, 1.0e-5};                    // mass times centre of gravity offset
    Vec roll_frame_moment_kgm{}, yaw_frame_moment_kgm{};
    Vec cable_nm_per_rad{};   // spring of the cables, off at 0
    Vec cable_rest_rad{};     // joint angle at which they are slack
    Vec imu_offset_m{};       // from that point, in camera axes
    double voltage_limit_v{};    // what the drive can give, 0 is no limit
    Vec torque_limit_nm{};       // torque at the drive's current limit, 0 is no limit
    double winding_s{0.0002};
    unsigned demand_delay_ticks{1};  // on top of the one tick between sample and output
    unsigned imu_delay_ticks{1};
    double gyro_noise_degs{0.08};  // per sample, at any rate
    double accel_noise_g{0.003};
    // White noise as data sheets give it, per root Hz. It adds to the noise per sample.
    double gyro_noise_density{};   // deg/s/sqrt(Hz)
    double accel_noise_density{};  // g/sqrt(Hz)
    Vec gyro_bias_degs{0.1, -0.1, 0.05};
    Vec motor_sign{1.0, 1.0, 1.0};
    Vec encoder_error_rad{};  // once per turn, from a magnet off centre
    double stop_rad[3][2]{{-0.7, 0.7}, {-2.4, 0.9}, {-2.9, 2.9}};
    unsigned tick_hz{4000};
    unsigned substeps{2};
    uint32_t seed{1};
};

// Base attitude as roll, pitch, yaw (about Y, X, Z in order Z, Y, X) and its acceleration.
struct Base_Motion {
    Vec angle_rad{};
    Vec accel_mss{};  // level frame, without gravity
};

class Gimbal_Plant {
public:
    explicit Gimbal_Plant(const Plant_Config &config);
    ~Gimbal_Plant();
    Gimbal_Plant(Gimbal_Plant &&) noexcept;

    void set_base(const Base_Motion &start);
    // Apply q for one tick while the base moves to the given pose.
    void step(const float q_v[3], const Base_Motion &base);

    Gimbal::Imu_Raw imu();  // reads with the calibration of calibration()
    Gimbal::Encoder_Raw encoder() const;
    static Gimbal::Stabiliser_Config controller_config(unsigned tick_hz);

    Gimbal::Euler camera() const;       // true camera attitude in the level frame
    const Vec &joint_rad() const { return joint_; }
    const Vec &joint_rads() const { return speed_; }
    Gimbal::Attitude vehicle(uint64_t time_us, bool inverted = false) const;
    void disturb(const Vec &torque_nm) { outside_ = torque_nm; }
    void set_joint(const Vec &angle_rad) { joint_ = angle_rad, sensed_ = false; }
    void set_speed(const Vec &speed_rads) { speed_ = speed_rads, sensed_ = false; }
    // Call it again for every change: the next step rebuilds the bodies.
    Plant_Config &config() { return changed_ = true, config_; }

private:
    struct Bodies;  // the MuJoCo model and its state
    void rebuild();
    void solve(const Vec &torque_nm, const Vec &added_inertia, bool sense);
    void place_base(const Vec &mean, double after_s, const Vec &w);
    Mat camera_to_base() const;

    Plant_Config config_;
    bool changed_{}, sensed_{};
    std::unique_ptr<Bodies> bodies_;
    Vec joint_{}, speed_{}, motor_nm_{}, outside_{};
    Mat base_{};
    Vec base_w_{}, base_mean_{}, base_dw_{}, accel_{};
    std::deque<Vec> demands_;
    std::deque<std::pair<unsigned, Gimbal::Imu_Raw>> samples_;
    unsigned tick_{};
    std::mt19937 random_;
    std::normal_distribution<double> normal_{0.0, 1.0};
};

}  // namespace Sim
