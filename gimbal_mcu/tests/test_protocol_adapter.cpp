// The adapter against the real controller core.
#include "../core/controller.h"
#include "../protocols/a8_units.h"
#include "../protocols/adapter.h"
#include "../boards/sim_a8/profile.h"
#include "../boards/siyi_a8/hardware/motor_load.h"
#include "../core/motor_load.h"
#include "../protocols/core_settings.h"
#include "model_motor.h"
#include "protocol_check.h"
#include "protocol_vectors.h"
#include <initializer_list>

namespace Protocol_Test {
unsigned failures;
unsigned checks;
}  // namespace Protocol_Test
using namespace Protocol_Test;

// Joined to a camera that may be too old, the link passes no motion on before the camera has
// answered 6B/64 with this start's boot_id.
static void old_camera()
{
    Config config;
    config.system_id = 1;
    config.boot_id = 0x01020304;
    config.camera_must_answer = true;
    Link link(config);
    uint64_t now_us = 1000000;
    const auto asks = [&]() {
        now_us += 1000000;
        link.update(now_us, Status{});
        for (uint8_t byte : Vectors::rate_1_2_private) link.receive_camera(byte, now_us);
        for (uint8_t byte : Vectors::sa_vehicle) link.receive_external(byte, now_us);
        Motion_Command request;
        bool any = false;
        while (link.take_command(now_us, request)) any = true;
        return any;
    };
    const auto answer = [&](uint8_t flags, uint32_t boot_id, size_t size) {
        uint8_t payload[APCAM_GMCU_HEALTH_ANSWER_SIZE], frame[32];
        apcam_gmcu_put_u32(payload, boot_id);
        const size_t total = build_a8(frame, sizeof(frame), flags, 7, APCAM_GMCU_HEALTH, payload, size);
        frame[7] = 0x2C;  // from the camera
        frame[8] = 0x2E;
        put_u16(frame + total - 2, crc16_xmodem(frame, total - 2));
        for (size_t i = 0; i < total; i++) link.receive_camera(frame[i], now_us);
    };
    CHECK(!asks());
    answer(9, config.boot_id ^ 1, 4);
    answer(8, config.boot_id, 4);
    answer(9, config.boot_id, 3);
    CHECK(!asks() && link.counters().refused > 0);
    answer(9, config.boot_id, 4);
    CHECK(asks());
}

static double deg(double radians) { return radians * 180.0 / M_PI; }

struct Memory : Settings_Storage {
    Stored_Settings last{};
    bool save(const Stored_Settings &settings) override
    {
        last = settings;
        return true;
    }
};

// What the camera shows and stores are degrees, and what the controller uses are radians.
static void settings()
{
    Gimbal::Profile profile = Gimbal::sim_a8_profile;
    Gimbal::Gain_Set gains = Gimbal::sim_a8_gains;
    for (uint8_t i = 0; i < 3; i++) {  // a different number everywhere
        profile.axis[i].centre_rad = 0.01f * static_cast<float>(i + 1);
        profile.axis[i].rate_max_rads = 1.0f + 0.1f * static_cast<float>(i);
        profile.axis[i].accel_max_radss = 10.0f + static_cast<float>(i);
    }
    Gimbal::Controller controller{};
    Memory memory;
    Core_Settings fresh(controller, profile, gains, memory);
    CHECK(fresh.begin(nullptr) == Gimbal::Config_Error::NONE && !fresh.failed());
    CHECK(fresh.count() == 24);
    for (uint8_t i = 0; i < 3; i++) {
        const Gimbal::Axis_Profile &axis = profile.axis[i];
        const Gimbal::Axis_Gains &gain = gains.axis[i];
        const double shown[] = {deg(axis.rate_max_rads), deg(axis.accel_max_radss), deg(axis.min_rad), deg(axis.max_rad),
                                deg(axis.centre_rad), gain.kp, gain.ki, gain.kd};
        for (uint8_t field = 0; field < 8; field++) {
            apcam_gmcu_param param{};
            CHECK(fresh.read(static_cast<uint8_t>(8 * i + field), param) && close_to(param.value, shown[field], 1e-3));
            CHECK(param.default_value == param.value && param.writable == (field < 2));
            CHECK(field >= 2 || (param.minimum > 0.0f && param.minimum < param.maximum));
        }
    }

    // One lowered limit changes that axis and that limit only, now and after a restart.
    for (uint8_t i = 0; i < 3; i++) {
        for (uint8_t field = 0; field < 2; field++) {
            Core_Settings one(controller, profile, gains, memory);
            one.begin(nullptr);
            CHECK(one.write(static_cast<uint8_t>(8 * i + field), 45.0f) == APCAM_GMCU_STORED);
            Core_Settings again(controller, profile, gains, memory);
            CHECK(again.begin(&memory.last) == Gimbal::Config_Error::NONE && !again.failed());
            for (const Core_Settings *used : {&one, &again}) {
                const Gimbal::Profile now = used->profile();
                for (uint8_t other = 0; other < 3; other++) {
                    CHECK(close_to(now.axis[other].rate_max_rads, other == i && field == 0 ? rad(45) : profile.axis[other].rate_max_rads, 1e-5));
                    CHECK(close_to(now.axis[other].accel_max_radss, other == i && field == 1 ? rad(45) : profile.axis[other].accel_max_radss, 1e-5));
                }
            }
        }
    }

    // A record that does not fit is refused whole: erased or zeroed flash, and any limit above the compiled one.
    Stored_Settings good = memory.last;
    const auto refused = [&](const Stored_Settings &record) {
        Core_Settings used(controller, profile, gains, memory);
        used.begin(&record);
        const Gimbal::Profile now = used.profile();
        bool same = used.failed();
        for (uint8_t i = 0; i < 3; i++) {
            same = same && now.axis[i].rate_max_rads == profile.axis[i].rate_max_rads && now.axis[i].accel_max_radss == profile.axis[i].accel_max_radss;
        }
        return same;
    };
    CHECK(!refused(good));
    Stored_Settings bad;
    memset(&bad, 0xff, sizeof(bad));
    CHECK(refused(bad));
    memset(&bad, 0, sizeof(bad));
    CHECK(refused(bad));
    bad = good;
    bad.layout++;
    CHECK(refused(bad));
    for (uint8_t i = 0; i < 3; i++) {
        for (const float value : {0.0f, -45.0f, 1.0e6f, static_cast<float>(NAN)}) {
            bad = good;
            bad.rate_max_degs[i] = value;
            CHECK(refused(bad));
            bad = good;
            bad.accel_max_degss[i] = value;
            CHECK(refused(bad));
        }
    }
}

// Stock sends the camera to neutral after 113.971 s above 1.9 V and stops after 173.971 s (measured on 0.4.9).
// After a power-up a motor counts as half way to neutral. Every motor, in both directions.
static void motor_load()
{
    for (uint8_t i = 0; i < 3; i++) {
        for (const float volts : {2.0f, -2.0f}) {
            Gimbal::Motor_Load load;
            load.configure(&Siyi_A8::MOTOR_LOAD, Gimbal::Timing_Rule::FLIGHT);
            float drive[3]{};
            drive[i] = volts;
            uint32_t ms = 0, neutral_ms = 0;
            while (!load.off() && ms < 400000) {
                load.step(drive, 1000);
                ms++;
                neutral_ms = load.recentre() ? ms : neutral_ms;
            }
            CHECK(close_to(neutral_ms, 113971 / 2.0, 2));
            CHECK(close_to(ms, 173971 - 113971 / 2.0, 2));
        }
        // On the bench 10 s above 3 V limits that motor alone to 2 V, until it has cooled.
        Gimbal::Motor_Load load;
        load.configure(&Siyi_A8::MOTOR_LOAD, Gimbal::Timing_Rule::BENCH);
        float drive[3]{};
        drive[i] = -4.0f;
        const auto run = [&](uint32_t ms) { while (ms--) load.step(drive, 1000); };
        const auto limited = [&]() { return (load.limit_v(0, 5) < 5) + 2 * (load.limit_v(1, 5) < 5) + 4 * (load.limit_v(2, 5) < 5); };
        run(9990);
        CHECK(limited() == 0);
        run(20);
        CHECK(limited() == 1 << i && load.limit_v(i, 5.0f) == 2.0f && load.limit_v(i, 1.0f) == 1.0f);
        drive[i] = 0.0f;
        run(20000);
        CHECK(limited() == 1 << i);  // 38 s of heat from the start and the load need 38 s of rest
        run(25000);
        CHECK(limited() == 0 && !load.off());
    }
}

// What the stabiliser measured reaches the links unchanged, and with the sign it had.
static void pointing()
{
    Gimbal::Pointing_Status in{};
    for (uint8_t i = 0; i < 3; i++) {
        in.angle_rad[i] = 0.1f * static_cast<float>(i + 1);
        in.rate_rads[i] = -0.2f * static_cast<float>(i + 1);
    }
    in.aligned = true;
    Status out{};
    in.yaw_mode = Gimbal::Yaw_Mode::LOCK;
    add_pointing(in, 77, out);
    CHECK(out.motion_mode == 0 && out.pose_us == 77 && out.pose_valid);
    for (uint8_t i = 0; i < 3; i++) {
        CHECK(out.angle_rad[i] == in.angle_rad[i] && out.rate_rads[i] == in.rate_rads[i]);
    }
    in.yaw_mode = Gimbal::Yaw_Mode::FOLLOW;
    add_pointing(in, 77, out);
    CHECK(out.motion_mode == 1);
    CHECK(!out.fault_bits && !out.mavlink_failure_flags);
    in.imu_railed = true;  // named, although the motors stay on
    add_pointing(in, 77, out);
    CHECK(out.fault_bits == Gimbal::fault_bit(Gimbal::Fault::AXIS_INVALID) && out.mavlink_failure_flags == 8);

    // Roll is reported too, upright and hanging, in the SDK and in the private pose.
    for (const Mounting mounting : {Mounting::UPRIGHT, Mounting::INVERTED}) {
        Status tilted{};
        tilted.mounting = mounting;
        tilted.angle_rad[ROLL_AXIS] = static_cast<float>(rad(7));
        uint8_t sdk[12], own[6];
        CHECK(sdk_pose(tilted, sdk) && private_pose(tilted, own));
        const int16_t sdk_roll = static_cast<int16_t>(get_u16(sdk + 4)), own_roll = static_cast<int16_t>(get_u16(own + 4));
        CHECK(fabs(fabs(sdk_roll) - 70) <= 1 || fabs(fabs(sdk_roll) - 1730) <= 1);
        CHECK(fabs(fabs(own_roll) - 70) <= 1 || fabs(fabs(own_roll) - 1730) <= 1);
    }
}

static void mavlink_numbers()
{
    CHECK(static_cast<uint8_t>(Mav_Result::ACCEPTED) == Vectors::RESULT_ACCEPTED);
    CHECK(static_cast<uint8_t>(Mav_Result::TEMPORARILY_REJECTED) == Vectors::RESULT_TEMPORARILY_REJECTED);
    CHECK(static_cast<uint8_t>(Mav_Result::DENIED) == Vectors::RESULT_DENIED);
    CHECK(static_cast<uint8_t>(Mav_Result::UNSUPPORTED) == Vectors::RESULT_UNSUPPORTED);
    CHECK(static_cast<uint8_t>(Mav_Result::COMMAND_LONG_ONLY) == Vectors::RESULT_COMMAND_LONG_ONLY);
    CHECK(STABILISED_CAPABILITIES == Vectors::STABILISED);
    // MAVLink sends the widest fields first, so time_boot_ms leads the attitude status.
    uint8_t payload[ATTITUDE_STATUS_SIZE];
    encode_attitude_status(payload, Status{}, 0x01020304);
    CHECK(get_u32(payload) == 0x01020304);
}

int main()
{
    old_camera();
    settings();
    motor_load();
    pointing();
    mavlink_numbers();
    Gimbal::Controller controller{};
    CHECK(controller.init(Gimbal::sim_a8_profile, Gimbal::sim_a8_gains) == Gimbal::Config_Error::NONE);
    Gimbal::Sample sample{};
    sample.valid_axes = sample.calibrated_axes = Gimbal::ALL_AXES;
    Gimbal::Output output{};
    Config config;
    config.system_id = 1;
    Link link(config);
    Reporter reporter;
    uint64_t now_us = 1000000;
    const auto tick = [&]() {
        now_us += 1000;
        sample.time_us = now_us;
        move_joints(Motor::WORKING, output, sample);
        Motion_Command request;
        Gimbal::Command command{};
        const bool any = link.take_command(now_us, request);
        if (any) {
            command = controller_command(request);
        }
        controller.step(now_us, sample, any ? &command : nullptr, output);
        link.update(now_us, reporter.report(now_us, sample, any ? &command : nullptr, output, Mounting::UPRIGHT));
    };
    const auto camera = [&](const uint8_t *data, size_t size) {
        for (size_t i = 0; i < size; i++) link.receive_camera(data[i], now_us);
    };
    tick();
    // Received before arming: refused now, and not remembered afterwards.
    camera(Vectors::angle_1_1_private, sizeof(Vectors::angle_1_1_private));
    tick();
    CHECK(output.command_result == Gimbal::Command_Result::NOT_ACTIVE);
    CHECK(controller.arm(Gimbal::Source::CAMERA));
    tick();
    CHECK(output.state == Gimbal::State::ACTIVE && output.setpoint_rad[Gimbal::YAW] == 0.0f);

    camera(Vectors::rate_1_2_private, sizeof(Vectors::rate_1_2_private));
    tick();
    CHECK(output.command_result == Gimbal::Command_Result::ACCEPTED);
    for (uint8_t i = 0; i < 100; i++) tick();
    CHECK(output.setpoint_rads[Gimbal::YAW] > 0.05f);
    for (int i = 0; i < 1000; i++) tick();
    CHECK(output.setpoint_rads[Gimbal::YAW] == 0.0f);  // both native stops lost
    CHECK(output.state == Gimbal::State::ACTIVE && output.fault_bits == 0);

    // The vehicle takes control from the camera at once. Earth-frame targets are refused.
    for (uint8_t byte : Vectors::sa_vehicle) link.receive_external(byte, now_us);
    tick();
    CHECK(output.command_result == Gimbal::Command_Result::ACCEPTED && output.lease_source == Gimbal::Source::VEHICLE);
    controller.disarm();
    tick();
    tick();
    CHECK(controller.arm(Gimbal::Source::VEHICLE));
    tick();
    for (uint8_t byte : Vectors::sa_lock) link.receive_external(byte, now_us);
    tick();
    CHECK(output.command_result == Gimbal::Command_Result::BAD_FRAME);

    // The reason for a refusal stays in the status for a second, and ends with an accepted command.
    const auto refusal = [&](Gimbal::Command_Result result, uint64_t later_us) {
        Gimbal::Output said = output;
        said.command_result = result;
        return reporter.report(now_us + later_us, sample, nullptr, said, Mounting::UPRIGHT).refusal;
    };
    for (const Gimbal::Command_Result reason : {Gimbal::Command_Result::NO_ATTITUDE, Gimbal::Command_Result::NO_HEADING}) {
        CHECK(refusal(reason, 0) == (reason == Gimbal::Command_Result::NO_ATTITUDE ? 13 : 14));
        CHECK(refusal(Gimbal::Command_Result::NONE, 999999) != 0);
        CHECK(refusal(Gimbal::Command_Result::NONE, 1000000) == 0);
        CHECK(refusal(reason, 0) != 0 && refusal(Gimbal::Command_Result::ACCEPTED, 1000) == 0);
    }
    // An axis that gives way is reported, with its reason, without a fault.
    Gimbal::Output soft = output;
    soft.degraded_axes = 5;
    soft.degraded_reason[Gimbal::ROLL] = Gimbal::Degraded::HELD;
    soft.degraded_reason[Gimbal::YAW] = Gimbal::Degraded::TRACKING;
    const Status yielding = reporter.report(now_us, sample, nullptr, soft, Mounting::UPRIGHT);
    CHECK(yielding.health == 2 && yielding.degraded_axes == (1 | 32) && yielding.fault_bits == 0);
    for (uint8_t byte : Vectors::sa_vehicle) link.receive_external(byte, now_us);
    tick();
    CHECK(output.command_result == Gimbal::Command_Result::ACCEPTED);

    CHECK(controller.state() == Gimbal::State::ACTIVE);

    // Every controller fault reaches the vehicle: a broad flag in the attitude status and
    // the exact code in the heartbeat, which continues without a usable pose.
    output.state = Gimbal::State::FAULT;
    for (uint8_t i = 0; i <= static_cast<uint8_t>(Gimbal::Fault::LAST); i++) {
        const Gimbal::Fault fault = static_cast<Gimbal::Fault>(i);
        output.fault_bits = Gimbal::fault_bit(fault);
        const Status status = reporter.report(now_us, sample, nullptr, output, Mounting::UPRIGHT);
        CHECK(status.health == 3 && status.state == APCAM_GMCU_FAULT && status.mode == 255);
        uint32_t flag = 64;  // software
        switch (fault) {
        case Gimbal::Fault::DRIVE:
        case Gimbal::Fault::OVERSPEED:
        case Gimbal::Fault::OPPOSED:
        case Gimbal::Fault::STALLED:
        case Gimbal::Fault::TRACKING:
        case Gimbal::Fault::OVERLOAD: flag = 32; break;
        case Gimbal::Fault::SAMPLE_FUTURE:
        case Gimbal::Fault::SAMPLE_REVERSED:
        case Gimbal::Fault::SAMPLE_STALE:
        case Gimbal::Fault::AXIS_INVALID:
        case Gimbal::Fault::NON_FINITE:
        case Gimbal::Fault::SENSOR_MISMATCH:
        case Gimbal::Fault::UNCALIBRATED: flag = 8; break;
        default: break;
        }
        uint8_t attitude[ATTITUDE_STATUS_SIZE];
        encode_attitude_status(attitude, status, 1);
        uint8_t heartbeat[HEARTBEAT_SIZE];
        encode_heartbeat(heartbeat, status);
        CHECK(get_u32(attitude + 32) == flag);
        CHECK(get_u32(heartbeat) == output.fault_bits && heartbeat[7] == 5);
    }
    {
        Gimbal::Sample moving{};
        moving.valid_axes = Gimbal::ALL_AXES;
        for (uint8_t i = 0; i < 3; i++) {
            moving.angle_rad[i] = 0.1f * static_cast<float>(i + 1);
            moving.rate_rads[i] = -0.3f * static_cast<float>(i + 1);
        }
        Gimbal::Output idle{};
        idle.stop_reason = Gimbal::Stop_Reason::LEASE_EXPIRED;
        Reporter fresh;
        const Status status = fresh.report(1, moving, nullptr, idle, Mounting::UPRIGHT);
        for (uint8_t i = 0; i < 3; i++) {
            CHECK(status.angle_rad[i] == moving.angle_rad[i] && status.rate_rads[i] == moving.rate_rads[i]);
        }
        CHECK(status.stop_reason == 2);
    }
    printf("%s adapter: %u checks, %u failures\n", failures ? "FAIL" : "PASS", checks, failures);
    return failures ? 1 : 0;
}
