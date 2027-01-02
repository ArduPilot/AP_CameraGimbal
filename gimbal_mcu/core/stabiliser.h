// Attitude stabilisation for a three-axis voltage drive, following SIYI A8 Mini stock
// application 0.4.9: same loop rates, gains, limits, signs and state transitions.
//
// The stabiliser turns sensor samples into target angles and a signed q voltage per axis.
// It does not arm, lease, or judge motors: Gimbal::Controller keeps those decisions and
// may lower voltage_limit_v at any time. Pointing joins the two. Not included from stock: FPV mode, image
// tracking, sideways mounting, the custom follow setting and phase-current folding.
//
// Deliberate differences from stock:
//   1. cos(roll joint) is bounded at 0.5 in the axis mix, and a roll joint held there faults.
//   2. Leaving CENTRE needs a converged attitude. Losing the attitude returns to CENTRE.
//   3. Sensor faults (sensor_guard.h) turn the demand off until clear_faults().
//   4. Mounting is detected again after every OFF, not once per power-up.
//   5. Vehicle attitude older than 0.3 s stops aiding at once.
//   6. A heading target easing into its lower yaw limit slows down. Stock uses the wrong sign
//      for the heading margin there, which makes it speed up, by 45 times in one replay.
//   7. A gyro at its rail for 5 ms returns to CENTRE, and the attitude must converge again. CENTRE uses
//      the encoders alone. It holds the joints at first, and after 250 ms takes them to neutral.
//   8. CENTRE moves a joint that is more than 5 degrees away at rate_max_rads, gathering
//      speed at 150 deg/s^2, not at full drive.
//   9. The voltage limit is an input. It falls at once and recovers at 10 V/s.
//      The vehicle heading steers yaw only after 0.2 s, when its filter has settled.
//      A locked heading survives a change of reference and a knock that LEVEL has to catch.
//      Stock locks the joint's angle then, and may turn a camera that looks more than 90
//      degrees to a side round to the other one. Yaw limits are the joint's, without
//      stock's moving margin. Angles are kept within a few turns, so a day of circling costs
//      no precision. Stock counts turns without end.
//  10. Losing the attitude holds the joints where they are until it has converged again.
//  11. point() adds a roll target and a compass heading. Stock has neither.
//  12. Joint limits. A horizon or heading target beyond one waits there, and is followed
//      again as soon as the joint can reach it. Stock drives into its stop.
//  13. rate_max_rads can lower the speed of every target. The default is stock's 75 deg/s.
//  14. On an axis the controller reports as held, the integral stays within 0.5 V, so that
//      the axis is not thrown when it is let go. A still encoder is no fault until the
//      controller sees the joint at its target again.
//  15. A gyro word on its rail is ignored for 5 ms, then the attitude counts as lost. Stock
//      obeys it, which kicks the joint at 100 deg/s or more.
//  16. A knock that outruns the motor ends, on the bench, in the controller's OVERSPEED fault with the motors
//      off. Stock drives on and recentres, possibly facing the other way.
//  17. hold() gives up what a joint limit kept from being reached, so a stopped camera does
//      not move when the vehicle turns away from that limit. The end of a yaw rate holds yaw only.
//  18. Without the vehicle's attitude, gravity counts less the more the force looks like an
//      acceleration: too strong, or to one side of estimated down. It never stops counting, and a
//      side force that would add up to more than 80 m/s is a wrong horizon after all. Stock takes
//      any force within 5 % of 1 g, which is a 17 degree turn or 0.3 g along a line, and tilts by
//      17 to 19 degrees. What the accelerometer reads at rest is learned, so its scale does not
//      matter. attitude_degraded tells when the horizon rests on the gyro. A start during an
//      acceleration cannot be told from a tilt: it is used, but degraded until the force is 1 g.
//  19. A vehicle heading older than 80 ms is carried on by the gyro. Stock joins it to newer
//      joint angles, so that a heading link that comes and goes throws the camera.
//  20. Timing_Rule::FLIGHT (profile.h) recovers from a short pause. Bench and stock's limits
//      are faults.
//  21. Yaw whose count stands still in LEVEL while the gyro says it turned 5 degrees is held by
//      the gyro. Otherwise a joint with a dead encoder, let go by a hand, turns without end.
//  22. An attitude that was lost and found again is resumed from the pose that was held, and the
//      camera eases back to its target. Stock recentres.
//  23. LEVEL waits at a joint limit as long as it takes. Stock recentres after 10 s at a stop.
//  24. A joint is slowed before its limit and above 310 deg/s. Following turns at most
//      150 deg/s. In CENTRE, a joint that the vehicle swings faster than 170 deg/s is braked.
//  25. The derivative terms skip the step after a pause.
//  26. CENTRE accepts 15 degrees from neutral after 3 s, since a vehicle may never stop rocking.
//  27. A target brakes before its goal as gently as it started. Stock brakes up to 7 times harder.
//      A commanded speed is reached at accel_max_radss, in stock within 0.1 s.
#pragma once

#include "estimator.h"
#include "imu.h"
#include "profile.h"
#include "sensor_guard.h"
#include "stock_pid.h"
#include "vehicle_aid.h"

namespace Gimbal {

// Values equal the stock control mode numbers.
enum class Stabiliser_State : uint8_t {
    STABILISE = 0,
    LEVEL = 1,   // approach level gently
    CENTRE = 2,  // hold the joints at neutral from the encoders
    OFF = 4,
};

enum class Yaw_Mode : uint8_t { LOCK = 0, FOLLOW = 1 };

enum class Mount : uint8_t { UNKNOWN = 0, UPRIGHT = 1, INVERTED = 2 };

struct Stabiliser_Config {
    uint32_t tick_hz;                     // 1000, 2000, 4000 (stock) or 8000
    uint16_t neutral_count[AXIS_COUNT];   // encoder count at each joint's neutral
    Imu_Calibration imu;
    // For the comparison with stock only: lock onto the joint when the heading reference
    // changes or after a knock, and use the vehicle heading before its filter has settled.
    bool stock_heading = false;
    Timing_Rule timing = Timing_Rule::BENCH;
    // Travel in joint_rad signs. The default stays just inside the stops stock assumes.
    float joint_min_rad[AXIS_COUNT] = {-0.4141748f, -2.2549521f, -2.8685445f};
    float joint_max_rad[AXIS_COUNT] = {0.4141748f, 0.7286410f, 2.8685445f};
    // Fastest a target may move, commanded or slewed. At most the stock speed, the default.
    float rate_max_rads[AXIS_COUNT] = {1.3089969f, 1.3089969f, 1.3089969f};
    // How fast a target may gain speed, and brake before a goal. A stop acts at once.
    float accel_max_radss[AXIS_COUNT] = {1.3089969f, 1.3089969f, 1.3089969f};
};

// A complete target. Roll and pitch are relative to the horizon.
struct Pointing_Goal {
    uint8_t axes;  // the others stop
    float roll_rad;
    float pitch_rad;
    float yaw_rad;  // joint angle, or the heading in heading_rad's sense
    bool yaw_is_heading;
};

struct Stabiliser_Input {
    uint64_t time_us;
    Imu_Raw imu;
    bool imu_valid;
    Encoder_Raw encoder;
    Attitude aircraft;
    bool enable;
    Yaw_Mode yaw_mode;
    float rate_rads[AXIS_COUNT];        // commanded. Zero when expired. Yaw is left positive
    float voltage_limit_v[AXIS_COUNT];  // from the controller, never raises stock limits
    uint8_t held_axes;                  // degraded by the controller. Their encoders may stand still
};

struct Stabiliser_Output {
    float q_v[AXIS_COUNT];  // positive lowers every encoder count
    float ceiling_v;        // the most any axis may get in this state, whoever asks. Applied in Pointing::step
    Stabiliser_State state;
    Mount mount;
    Attitude_Status attitude_status;
    uint8_t implausible_axes;      // no life from the encoder, or a joint well beyond its stop
    bool attitude_degraded;        // usable, but the horizon may be off
    Euler attitude;              // relative to the detected mounting
    float joint_rad[AXIS_COUNT];
    float target_rad[AXIS_COUNT];  // yaw is a joint angle
    float error_rad[AXIS_COUNT];   // still to turn, in joint_rad signs. Zero unless driven.
    float heading_rad;             // camera heading in the gimbal's own sense, if heading_valid
    bool heading_valid;            // the vehicle supplies a fresh heading
    bool heading_held;             // a heading goal is being corrected to the vehicle's
    uint8_t limited_axes;          // target out of reach, waiting at a joint limit
    uint32_t faults;             // latched sensor_fault_bit() values
    uint32_t doubts;             // in flight, of sensors that only make the horizon doubtful
    bool aided;
    bool moving;                 // an angle command is still in progress
};

class Stabiliser {
public:
    static constexpr float PITCH_MIN_RAD = -1.5707963f;
    static constexpr float PITCH_MAX_RAD = 0.43633232f;
    static constexpr float YAW_MAX_RAD = 2.3561945f;
    static constexpr float RATE_MAX_RADS = 1.3089969f;

    bool init(const Stabiliser_Config &config);

    // Move to a camera pitch and a yaw joint angle with the stock slew profile.
    // Out of range angles are limited, non-finite ones refused.
    bool command_angle(float pitch_rad, float yaw_rad);
    // Move to a goal from wherever the camera is now. Repeating a goal costs nothing. A
    // heading needs Yaw_Mode::LOCK and heading_valid. If the vehicle heading goes stale the
    // camera keeps the heading it has, and from then on drifts with the gyro bias.
    bool point(const Pointing_Goal &goal);
    // The one end of a motion on these axes: its goal and the smoothing of its speed. Targets stay where they are.
    void stop(uint8_t axes = ALL_AXES);
    // stop(), and a target that waits beyond a joint limit becomes the pose reached there.
    void hold(uint8_t axes = ALL_AXES);  // only these give up a target that is out of reach
    bool pointed() const { return pointed_axes_ != 0; }
    bool recentre() { return command_angle(0.0f, 0.0f); }

    // The sensors must then pass every check again and the joints are centred first.
    void clear_faults();

    void step(const Stabiliser_Input &input, Stabiliser_Output &output);

    const Stock_Pid &angle_loop(uint8_t axis) const { return angle_[axis]; }
    const Stock_Pid &rate_loop(uint8_t axis) const { return rate_[axis]; }
    const Attitude_Estimator &estimator() const { return estimator_; }
    const Imu_Filter &imu() const { return imu_; }

private:
    void restart();
    void enter(Stabiliser_State state);
    void control(const Stabiliser_Input &input);
    void estimate(const Stabiliser_Input &input);
    uint32_t supervise(const Stabiliser_Input &input);

    void shape_targets(const Stabiliser_Input &input);
    void slew(float &target, float goal, float &speed, uint8_t axis);
    void slew_angles(Yaw_Mode mode);
    void slew_to_point(Yaw_Mode mode);
    void slew_in_level(Yaw_Mode mode);
    float heading_goal() const;
    uint32_t pause_max_us() const { return config_.timing == Timing_Rule::FLIGHT ? FLIGHT_PAUSE_MAX_US : 10000U; }
    void find_heading();
    void turn_back();
    float reachable(uint8_t axis, float target_rad, float feedback_rad);
    void hold_heading(float joint_yaw_rad);
    void read_attitude();
    void read_joints();
    void soften_limits();
    void update_limits(const Stabiliser_Input &input);

    void angle_loops(Yaw_Mode mode);
    void yaw_reference(Yaw_Mode mode, float &feedback);
    void level_loops(Yaw_Mode mode);
    void centre_loops();
    void rate_loops(const Camera_Trig &trig, uint8_t held_axes);
    void lose_attitude();
    void resume();

    void run_stabilise(const Stabiliser_Input &input);
    void run_level(const Stabiliser_Input &input);
    void run_centre(const Stabiliser_Input &input);
    bool overloaded();
    Mount detect_mount() const;
    bool at_stop() const;
    uint32_t ticks_from_ms(uint32_t ms) const { return ms * ticks_per_ms_; }

    Stabiliser_Config config_{};
    Imu_Filter imu_{};
    Attitude_Estimator estimator_{};
    Vehicle_Aid vehicle_{};
    Sensor_Guard guard_{};
    Stock_Pid angle_[AXIS_COUNT]{};
    Stock_Pid rate_[AXIS_COUNT]{};

    Stabiliser_State state_{Stabiliser_State::OFF};
    Mount mount_{Mount::UNKNOWN};
    Joint_Trig trig_{};
    Euler attitude_{};
    Vector3 level_accel_g_{};  // at the last estimator update, for mounting
    uint16_t count_[AXIS_COUNT]{};
    float joint_counts_[AXIS_COUNT]{};  // signed encoder difference from neutral
    float joint_rad_[AXIS_COUNT]{};
    float q_v_[AXIS_COUNT]{};
    float limit_v_[AXIS_COUNT]{};

    float target_pitch_{}, target_yaw_{};
    float target_roll_{}, goal_roll_{}, slew_roll_{}, roll_rads_{};
    float goal_pitch_{}, goal_yaw_{}, goal_heading_{};
    float slew_pitch_{}, slew_yaw_{};
    float stick_pitch_{}, stick_yaw_{};
    Camera_Trig target_trig_{0.0f, 1.0f, 0.0f, 1.0f}, camera_trig_{0.0f, 1.0f, 0.0f, 1.0f};
    float yaw_reference_{}, yaw_feedback_{};
    float heading_{}, heading_offset_{};
    bool resume_{}, gap_{};
    float last_joint_rad_[AXIS_COUNT]{}, joint_rads_[AXIS_COUNT]{}, excess_rads_[AXIS_COUNT]{};
    float yaw_turned_{}, previous_yaw_{}, camera_yaw_{};
    float follow_lp_{}, turn_left_{};
    float centre_lp_[AXIS_COUNT]{}, centre_aim_[AXIS_COUNT]{}, centre_rads_{};

    uint64_t last_us_{}, last_estimate_us_{};
    uint32_t tick_{}, state_ticks_{}, stall_ticks_{}, centre_ticks_{}, stop_ticks_{}, tick_us_{};  // longer than a tick only for a pause
    uint32_t faults_{};
    uint16_t ticks_per_ms_{}, ticks_per_angle_{}, angle_tick_{};
    Yaw_Mode previous_mode_{Yaw_Mode::FOLLOW};
    bool configured_{}, centre_start_{true}, detect_mount_{true}, angle_active_{}, angle_started_{}, half_rate_{};
    bool heading_goal_{}, holding_{}, returning_{};
    uint8_t limited_axes_{}, pointed_axes_{};  // pointed: on the way to a goal of point(), or at it
    Lasting overloaded_{};
    bool aided_{}, previous_aided_{}, overload_{}, roll_guarded_{};
};

}  // namespace Gimbal
