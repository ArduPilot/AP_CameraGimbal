#include "gimbal_plant.h"
#include "neutral.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

static_assert(mjVERSION_HEADER == 4002000, "another MuJoCo than sim/requirements.txt names");

namespace Sim {

namespace {

constexpr double G = 9.80665;
constexpr double DEG = M_PI / 180.0;
constexpr int R = Gimbal::ROLL, P = Gimbal::PITCH, Y = Gimbal::YAW;

Mat rx(double a) { return {{{1, 0, 0}, {0, std::cos(a), -std::sin(a)}, {0, std::sin(a), std::cos(a)}}}; }
Mat ry(double a) { return {{{std::cos(a), 0, std::sin(a)}, {0, 1, 0}, {-std::sin(a), 0, std::cos(a)}}}; }
Mat rz(double a) { return {{{std::cos(a), -std::sin(a), 0}, {std::sin(a), std::cos(a), 0}, {0, 0, 1}}}; }

Mat mul(const Mat &a, const Mat &b)
{
    Mat c{};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 3; k++) c[i][j] += a[i][k] * b[k][j];
    return c;
}
Vec back(const Mat &a, const Vec &v)  // transpose times v
{
    Vec c{};
    for (int i = 0; i < 3; i++)
        for (int k = 0; k < 3; k++) c[i] += a[k][i] * v[k];
    return c;
}
Vec add(const Vec &a, const Vec &b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vec scale(const Vec &a, double s) { return {a[0] * s, a[1] * s, a[2] * s}; }

Mat base_rotation(const Vec &angle) { return mul(rz(angle[Y]), mul(ry(angle[R]), rx(angle[P]))); }

// The turn from one pose to the next, in the axes of the first.
Vec rotation_vector(const Mat &from, const Mat &to)
{
    double a[4], b[4];
    Vec turn;
    mju_mat2Quat(a, from[0].data());
    mju_mat2Quat(b, to[0].data());
    mju_subQuat(turn.data(), b, a);
    return turn;
}

// MuJoCo wants each body about its centre of gravity. Where the axes meet only the inertia, the
// products and the moment there count, so any mass gives the same motion. 1 kg keeps the shift small.
constexpr double MASS_KG = 1.0;

std::string inertial(const Vec &inertia, const Vec &product, const Vec &moment)
{
    const Vec c = scale(moment, 1 / MASS_KG);
    const double square = c[0] * c[0] + c[1] * c[1] + c[2] * c[2];
    char text[400];
    std::snprintf(text, sizeof text,
                  "<inertial mass='%.17g' pos='%.17g %.17g %.17g' fullinertia='%.17g %.17g %.17g %.17g %.17g %.17g'/>",
                  MASS_KG, c[0], c[1], c[2], inertia[0] - MASS_KG * (square - c[0] * c[0]),
                  inertia[1] - MASS_KG * (square - c[1] * c[1]), inertia[2] - MASS_KG * (square - c[2] * c[2]),
                  product[0] + MASS_KG * c[0] * c[1], product[1] + MASS_KG * c[0] * c[2], product[2] + MASS_KG * c[1] * c[2]);
    return text;
}

constexpr double BASE_INERTIA = 1e3;  // kg m^2, so heavy that the gimbal cannot move the base
constexpr int BASE = 3;               // the base's three speeds come before the joints'
constexpr int ORDER[3] = {Y, R, P};   // joints from outside in

}  // namespace

struct Gimbal_Plant::Bodies {
    mjModel *model{};
    mjData *data{};

    explicit Bodies(const Plant_Config &c)
    {
        const double h = 1.0 / c.tick_hz / c.substeps;
        const Vec *inertia[3] = {&c.yaw_frame_inertia, &c.roll_frame_inertia, &c.camera_inertia};
        const Vec *product[3] = {&c.yaw_frame_product, &c.roll_frame_product, &c.camera_product};
        const Vec *moment[3] = {&c.yaw_frame_moment_kgm, &c.roll_frame_moment_kgm, &c.camera_moment_kgm};
        const char *axis[3] = {"0 0 1", "0 1 0", "1 0 0"};
        char text[900];
        // Friction stops a joint within one substep (2 h, damping 1). A stop takes all speed
        // within one: more damping than 1 or it would throw the joint back. An impedance near 1
        // leaves little creep.
        std::snprintf(text, sizeof text,
                      "<mujoco><compiler angle='radian' autolimits='false'/>"
                      "<option timestep='%.17g' solver='Newton' jacobian='dense' tolerance='1e-14' iterations='50'>"
                      "<flag contact='disable'/></option>"
                      "<default><joint solimplimit='.9999 .9999 1' solimpfriction='.9999 .9999 1' "
                      "solreflimit='%.17g 20' solreffriction='%.17g 1'/></default><worldbody>"
                      "<body><joint type='ball' armature='%g'/><inertial pos='0 0 0' mass='1' diaginertia='1e-5 1e-5 1e-5'/>",
                      h, 2 * h, 2 * h, BASE_INERTIA);
        std::string xml = text;
        for (int n = 0; n < 3; n++) {
            const int i = ORDER[n];
            std::snprintf(text, sizeof text,
                          "<body><joint axis='%s' limited='true' range='%.17g %.17g' frictionloss='%.17g' stiffness='%.17g' "
                          "springref='%.17g'/>", axis[n], c.stop_rad[i][0], c.stop_rad[i][1], c.coulomb_nm[i],
                          c.cable_nm_per_rad[i], c.cable_rest_rad[i]);
            xml += text + inertial(*inertia[n], *product[n], *moment[n]);
        }
        std::snprintf(text, sizeof text, "<site name='imu' pos='%.17g %.17g %.17g'/></body></body></body></body></worldbody>"
                      "<sensor><accelerometer site='imu'/></sensor></mujoco>", c.imu_offset_m[0], c.imu_offset_m[1], c.imu_offset_m[2]);
        xml += text;
        char error[500] = "";
        if (mjSpec *spec = mj_parseXMLString(xml.c_str(), nullptr, error, sizeof error)) {
            model = mj_compile(spec, nullptr);
            if (!model) std::snprintf(error, sizeof error, "%s", mjs_getError(spec));
            mj_deleteSpec(spec);
        }
        if (!model) {
            std::fprintf(stderr, "impossible gimbal: %s\n", error);  // such as an inertia that no solid has
            std::abort();
        }
        data = mj_makeData(model);
    }
    Bodies(const Bodies &) = delete;
    ~Bodies()
    {
        mj_deleteData(data);
        mj_deleteModel(model);
    }
};

Gimbal_Plant::~Gimbal_Plant() = default;
Gimbal_Plant::Gimbal_Plant(Gimbal_Plant &&) noexcept = default;

Gimbal_Plant::Gimbal_Plant(const Plant_Config &config) : config_(config), random_(config.seed)
{
    rebuild();
    set_base({});
}

void Gimbal_Plant::rebuild()
{
    bodies_ = std::make_unique<Bodies>(config_);
    changed_ = sensed_ = false;
}

void Gimbal_Plant::set_base(const Base_Motion &start)
{
    base_ = base_rotation(start.angle_rad);
    accel_ = start.accel_mss;
    base_w_ = base_mean_ = base_dw_ = {};
    sensed_ = false;
}

Mat Gimbal_Plant::camera_to_base() const { return mul(rz(joint_[Y]), mul(ry(joint_[R]), rx(joint_[P]))); }

// Where the base is some time into a tick with mean speed mean, and its speed there.
void Gimbal_Plant::place_base(const Vec &mean, double after_s, const Vec &w)
{
    mjData *d = bodies_->data;
    mju_mat2Quat(d->qpos, base_[0].data());
    mju_quatIntegrate(d->qpos, mean.data(), after_s);
    for (int i = 0; i < 3; i++) {
        d->qvel[i] = w[i];
        d->qfrc_applied[i] = BASE_INERTIA * base_dw_[i];
        // An accelerated base is the same as a sloping weight.
        bodies_->model->opt.gravity[i] = -accel_[i] - (i == 2 ? G : 0);
    }
}

// Accelerations for these joint torques, with friction, stops and coupling.
void Gimbal_Plant::solve(const Vec &torque_nm, const Vec &added_inertia, bool sense)
{
    mjData *d = bodies_->data;
    for (int n = 0; n < 3; n++) {
        const int i = ORDER[n];
        d->qpos[BASE + 1 + n] = joint_[i];
        d->qvel[BASE + n] = speed_[i];
        d->qfrc_applied[BASE + n] = torque_nm[i];
        bodies_->model->dof_armature[BASE + n] = added_inertia[i];
    }
    mj_forwardSkip(bodies_->model, d, mjSTAGE_NONE, !sense);
    mju_copy(d->qacc_warmstart, d->qacc, bodies_->model->nv);
    sensed_ = sense;
}

void Gimbal_Plant::step(const float q_v[3], const Base_Motion &base)
{
    if (changed_) rebuild();
    demands_.push_back({q_v[0], q_v[1], q_v[2]});
    while (demands_.size() > config_.demand_delay_ticks + 1U) demands_.pop_front();
    const Vec demand = demands_.front();
    tick_++;
    const double tick_s = 1.0 / config_.tick_hz, h = tick_s / config_.substeps;
    const Mat next = base_rotation(base.angle_rad);
    const Vec w = scale(rotation_vector(base_, next), 1.0 / tick_s);
    // w is the mean over this tick. The speed at its end follows from the last two means, and the
    // joints must feel the change between the ends, or the camera would lag the base by half a tick.
    const Vec start = base_w_, end = add(scale(w, 1.5), scale(base_mean_, -0.5));
    base_dw_ = scale(add(end, scale(start, -1)), 1.0 / tick_s);
    accel_ = base.accel_mss;

    // The winding obeys tau T' = k V - b w - T. With w in a straight line over the substep its exact
    // mean torque is keep * T + (1 - keep) * (k V - b w) - lag * b * w', so the last term acts as inertia
    // and is solved together with the bodies, friction and stops. Viscous drag likewise.
    const double tau = std::max(config_.winding_s, 1e-9), fade = std::exp(-h / tau);
    const double keep = tau / h * (1 - fade), lag = h / 2 - tau * (1 - keep);
    for (unsigned n = 0; n < config_.substeps; n++) {
        Vec mean, added, aim;
        bool limited[3];
        for (int i = 0; i < 3; i++) {
            // Positive voltage lowers the count. The roll joint angle is minus its count.
            const double toward = (i == R ? 1.0 : -1.0) * config_.motor_sign[i];
            const double most = config_.voltage_limit_v > 0 ? config_.voltage_limit_v : INFINITY;
            aim[i] = config_.torque_nm_per_v[i] * toward * std::clamp(demand[i], -most, most) - config_.back_emf_nms[i] * speed_[i];
            mean[i] = keep * motor_nm_[i] + (1 - keep) * aim[i];
            const double top = config_.torque_limit_nm[i];
            limited[i] = top > 0 && std::fabs(mean[i]) >= top;
            if (limited[i]) mean[i] = std::copysign(top, mean[i]);
            mean[i] += outside_[i] - config_.viscous_nms[i] * speed_[i];
            added[i] = (limited[i] ? 0.0 : lag * config_.back_emf_nms[i]) + config_.viscous_nms[i] * h / 2;
            joint_[i] += speed_[i] * h / 2;  // torques act at the middle of the substep
        }
        const double middle = (n + 0.5) / config_.substeps;
        place_base(w, middle * tick_s, add(scale(start, 1 - middle), scale(end, middle)));
        solve(mean, added, n + 1 == config_.substeps);
        for (int j = 0; j < 3; j++) {
            const int i = ORDER[j];
            const double acc = bodies_->data->qacc[BASE + j], b = config_.back_emf_nms[i], top = config_.torque_limit_nm[i];
            motor_nm_[i] = fade * motor_nm_[i] + (1 - fade) * aim[i] - b * acc * (h - tau * (1 - fade));
            if (top > 0) motor_nm_[i] = std::clamp(motor_nm_[i], -top, top);
            speed_[i] += acc * h;
            joint_[i] += speed_[i] * h / 2;
        }
    }
    base_ = next;
    base_w_ = end;
    base_mean_ = w;
}

Gimbal::Imu_Raw Gimbal_Plant::imu()
{
    if (!sensed_) {  // not after a step
        if (changed_) rebuild();
        place_base({}, 0, base_w_);
        solve(outside_, {}, true);
    }
    const Mat to_base = camera_to_base();
    const double cr = std::cos(joint_[R]), sr = std::sin(joint_[R]), cp = std::cos(joint_[P]), sp = std::sin(joint_[P]);
    const Vec own{speed_[P] - sr * speed_[Y], cp * speed_[R] + sp * cr * speed_[Y],
                  cp * cr * speed_[Y] - sp * speed_[R]};
    const Vec rate = add(own, back(to_base, base_w_));
    const double *force = bodies_->data->sensordata;  // in the middle of the last substep
    // White noise of density n, sampled at f, has a spread of n sqrt(f / 2).
    const double band = std::sqrt(config_.tick_hz / 2.0);
    const double accel_noise = std::hypot(config_.accel_noise_g, config_.accel_noise_density * band);
    const double gyro_noise = std::hypot(config_.gyro_noise_degs, config_.gyro_noise_density * band);
    Vec a, g;
    for (int i = 0; i < 3; i++) {
        a[i] = (force[i] / G + accel_noise * normal_(random_)) * 4096.0;
        g[i] = (rate[i] / DEG + config_.gyro_bias_degs[i] + gyro_noise * normal_(random_)) * 65.536;
    }
    const auto word = [](double v) { return static_cast<int16_t>(std::lround(std::clamp(v, -32768.0, 32767.0))); };
    // Camera axes to sensor axes, the inverse of the map in Imu_Filter.
    if (!samples_.empty() && samples_.back().first == tick_) samples_.pop_back();
    samples_.push_back({tick_, {{word(a[0]), word(a[2]), word(-a[1])}, {word(g[0]), word(g[2]), word(-g[1])}, 3974}});
    while (samples_.size() > 1 && samples_[1].first + config_.imu_delay_ticks <= tick_) samples_.pop_front();
    return samples_.front().second;
}

Gimbal::Encoder_Raw Gimbal_Plant::encoder() const
{
    Gimbal::Encoder_Raw raw{};
    for (int i = 0; i < 3; i++) {
        const double seen = joint_[i] + config_.encoder_error_rad[i] * std::sin(joint_[i] + i);
        const long counts = neutral_count(i) + std::lround((i == R ? -1 : 1) * seen * 4096 / (2 * M_PI));
        raw.count[i] = static_cast<uint16_t>(((counts % 4096) + 4096) % 4096);
    }
    raw.valid_axes = Gimbal::ALL_AXES;
    return raw;
}

Gimbal::Stabiliser_Config Gimbal_Plant::controller_config(unsigned tick_hz)
{
    Gimbal::Stabiliser_Config c{};
    c.tick_hz = tick_hz;
    for (int i = 0; i < 3; i++) c.neutral_count[i] = static_cast<uint16_t>(neutral_count(i));
    c.imu.accel_scale = {1, 1, 1};
    c.imu.gyro_alignment = Gimbal::gyro_alignment(0, 0);
    return c;
}

Gimbal::Euler Gimbal_Plant::camera() const
{
    const Mat r = mul(base_, camera_to_base());
    return {static_cast<float>(std::asin(-r[2][0])), static_cast<float>(std::atan2(r[2][1], r[2][2])),
            static_cast<float>(std::atan2(r[1][0], r[0][0]))};
}

Gimbal::Attitude Gimbal_Plant::vehicle(uint64_t time_us, bool inverted) const
{
    const Mat body = inverted ? mul(base_, ry(-M_PI)) : base_;
    // East-north-up from right-forward-up to north-east-down from forward-right-down.
    const int swap[3] = {1, 0, 2};
    const double sign[3] = {1, 1, -1};
    double n[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) n[i][j] = sign[i] * sign[j] * body[swap[i]][swap[j]];
    Gimbal::Attitude a{};
    const double w = std::sqrt(std::max(1e-9, 1 + n[0][0] + n[1][1] + n[2][2])) / 2;
    a.time_us = time_us;
    a.valid = true;
    a.quaternion_wxyz[0] = static_cast<float>(w);
    a.quaternion_wxyz[1] = static_cast<float>((n[2][1] - n[1][2]) / (4 * w));
    a.quaternion_wxyz[2] = static_cast<float>((n[0][2] - n[2][0]) / (4 * w));
    a.quaternion_wxyz[3] = static_cast<float>((n[1][0] - n[0][1]) / (4 * w));
    return a;
}

}  // namespace Sim
