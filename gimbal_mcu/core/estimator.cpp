#include "estimator.h"

#include <math.h>

#include "units.h"

namespace Gimbal {

namespace {

float limited_asin(float value)
{
    return asinf(clamp(value, 1.0f));
}

Vector3 gravity_of(const float q[4])
{
    return {2.0f * (q[1] * q[3] - q[0] * q[2]), 2.0f * (q[2] * q[3] + q[0] * q[1]),
            1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])};
}

void normalise(float *values, uint8_t count)
{
    float sum = 0.0f;
    for (uint8_t i = 0; i < count; i++) {
        sum += values[i] * values[i];
    }
    const float scale = 1.0f / sqrtf(sum);
    for (uint8_t i = 0; i < count; i++) {
        values[i] *= scale;
    }
}

}  // namespace

void Attitude_Estimator::Accumulator::add(float step, float limit)
{
    const float wanted = step - remainder;
    const float next = value + wanted;
    remainder = (next - value) - wanted;
    value = next;
    if (fabsf(value) >= limit) {
        value = copysignf(limit, value);
        remainder = 0.0f;
    }
}

void Attitude_Estimator::Window::add(uint8_t index, float value)
{
    ring[index] = value;
    lap += value;
    if (index == SIZE - 1) {
        // Restart from an exact sum every lap so rounding cannot build up over a flight.
        sum = lap - ring[0];
        lap = 0.0f;
    } else {
        sum += value - ring[index + 1];
    }
}

void Attitude_Estimator::reset()
{
    const bool stock = stock_;
    *this = Attitude_Estimator{};
    stock_ = stock;
    q_[0] = 1.0f;
    norm_error_lp_ = 0.03f;
    reacquire();
}

void Attitude_Estimator::reacquire()
{
    for (float &p : covariance_) {
        p = 0.0f;
    }
    covariance_[0] = covariance_[3] = covariance_[5] = 17.5f;
    noise_ = 35.0f;
    startup_left_ = 10000;
    disagreement_ = boost_left_ = agree_ms_ = contradict_ms_ = 0;
    coast_ms_ = 0;
    unsure_ms_ = converging_ms_ = 0;
    residual_slow_ = {};
    over_lp_ = over_spread_ = 0.0f;
    doubt_ = belief_ = speed_[0] = speed_[1] = 0.0f;
    reject_ = unsure_ = tilted_ = implausible_ = false;
    status_ = Attitude_Status::CONVERGING;
}

void Attitude_Estimator::set_attitude(float roll, float pitch, float yaw)
{
    const float sr = sinf(0.5f * roll), cr = cosf(0.5f * roll);
    const float sp = sinf(0.5f * pitch), cp = cosf(0.5f * pitch);
    const float sy = sinf(0.5f * yaw), cy = cosf(0.5f * yaw);
    q_[0] = cp * cr * cy + sp * sr * sy;
    q_[1] = sp * cr * cy - cp * sr * sy;
    q_[2] = cp * sr * cy + sp * cr * sy;
    q_[3] = cp * cr * sy - sp * sr * cy;
    normalise(q_, 4);
    attitude_ = {roll, pitch, yaw};
}

void Attitude_Estimator::update(const Vector3 &accel_g, const Vector3 &gyro_rads, float dt_s,
                                const Vector3 *aid_gravity)
{
    const Vector3 &measured = aid_gravity ? *aid_gravity : accel_g;
    const float length = norm(measured);
    if (!finite(accel_g) || !finite(gyro_rads) || !finite(measured) || !(dt_s >= 0.0f && dt_s <= 0.01f)) {
        reset();
        return;
    }

    // Bias: integral of the rotation from measured to predicted gravity.
    if (!reject_) {
        const Vector3 down = gravity_of(q_);
        const float weight = linear_norm_ < 0.2f ? 1.1f - 5.5f * linear_norm_ : 0.0f;
        const float gain = 0.02f * weight * dt_s * (1.0f - doubt_);
        bias_[0].add((measured.y * down.z - measured.z * down.y) * gain, BIAS_LIMIT_RADS);
        bias_[1].add((measured.z * down.x - measured.x * down.z) * gain, BIAS_LIMIT_RADS);
        bias_[2].add((measured.x * down.y - measured.y * down.x) * gain, BIAS_LIMIT_RADS);
    }
    const Vector3 rate = {gyro_rads.x + bias_[0].value, gyro_rads.y + bias_[1].value,
                          gyro_rads.z + bias_[2].value};

    const float w = q_[0], x = q_[1], y = q_[2], z = q_[3], half = 0.5f * dt_s;
    q_[0] = w - (x * rate.x + y * rate.y + z * rate.z) * half;
    q_[1] = x + (w * rate.x + y * rate.z - z * rate.y) * half;
    q_[2] = y + (w * rate.y - x * rate.z + z * rate.x) * half;
    q_[3] = z + (w * rate.z + x * rate.y - y * rate.x) * half;
    normalise(q_, 4);

    // Predict the covariance: P = A P A' + 2 dt^2 I with A = I - [rate x] dt.
    {
        const float a = rate.x * dt_s, b = rate.y * dt_s, c = rate.z * dt_s;
        const float A[3][3] = {{1.0f, c, -b}, {-c, 1.0f, a}, {b, -a, 1.0f}};
        const float *p = covariance_;
        const float P[3][3] = {{p[0], p[1], p[2]}, {p[1], p[3], p[4]}, {p[2], p[4], p[5]}};
        float AP[3][3];
        for (uint8_t i = 0; i < 3; i++) {
            for (uint8_t j = 0; j < 3; j++) {
                AP[i][j] = A[i][0] * P[0][j] + A[i][1] * P[1][j] + A[i][2] * P[2][j];
            }
        }
        uint8_t k = 0;
        for (uint8_t i = 0; i < 3; i++) {
            for (uint8_t j = i; j < 3; j++) {
                covariance_[k++] = AP[i][0] * A[j][0] + AP[i][1] * A[j][1] + AP[i][2] * A[j][2] +
                                   (i == j ? 2.0f * dt_s * dt_s : 0.0f);
            }
        }
    }

    const Vector3 predicted = gravity_of(q_);
    float gravity[3] = {predicted.x, predicted.y, predicted.z};
    const bool usable = length > 1.0e-6f;
    // Stock makes each sample 1 g long. Under vibration, the mean of those points the wrong way.
    const bool starting = !valid() && converging_ms_ < 1000;  // the mean is not full yet
    const float size = stock_ || starting || mean_norm_ < 0.5f ? length : mean_norm_;
    const Vector3 unit = usable ? Vector3{measured.x / size, measured.y / size, measured.z / size} : predicted;
    if (!reject_ && usable) {
        correct(unit, gravity);
    }
    normalise(gravity, 3);

    // Yaw comes from the propagated quaternion, roll and pitch from corrected gravity.
    const float yaw = atan2f(2.0f * (q_[1] * q_[2] + q_[0] * q_[3]), 1.0f - 2.0f * (q_[2] * q_[2] + q_[3] * q_[3]));
    set_attitude(-limited_asin(gravity[0]), atan2f(gravity[1], gravity[2]), yaw);

    schedule_noise(measured, gyro_rads, aid_gravity != nullptr);
    average(accel_g);
    weigh(static_cast<uint32_t>(dt_s * 1000.0f + 0.5f), aid_gravity != nullptr);
    judge(unit, gravity, dt_s);
    if (!(fabsf(q_[0]) <= 1.01f) || !(covariance_[0] >= 0.0f && covariance_[0] < 100.0f)) {
        reset();
    }
}

// Kalman step for a direct measurement of the state with noise R I. The gain is
// K = P (P + R I)^-1 and the new covariance is exactly R K, which stays symmetric.
void Attitude_Estimator::correct(const Vector3 &measured, float gravity[3])
{
    float *p = covariance_;
    const float a = p[0] + noise_, b = p[1], c = p[2], d = p[3] + noise_, e = p[4], f = p[5] + noise_;
    const float caa = d * f - e * e, cab = c * e - b * f, cac = b * e - c * d;
    const float scale = 1.0f / (a * caa + b * cab + c * cac);
    const float inverse[3][3] = {{caa * scale, cab * scale, cac * scale},
                                 {cab * scale, (a * f - c * c) * scale, (b * c - a * e) * scale},
                                 {cac * scale, (b * c - a * e) * scale, (a * d - b * b) * scale}};
    const float P[3][3] = {{p[0], p[1], p[2]}, {p[1], p[3], p[4]}, {p[2], p[4], p[5]}};
    const float error[3] = {measured.x - gravity[0], measured.y - gravity[1], measured.z - gravity[2]};
    uint8_t k = 0;
    for (uint8_t i = 0; i < 3; i++) {
        float gain[3];
        for (uint8_t j = 0; j < 3; j++) {
            gain[j] = P[i][0] * inverse[0][j] + P[i][1] * inverse[1][j] + P[i][2] * inverse[2][j];
        }
        gravity[i] += gain[0] * error[0] + gain[1] * error[1] + gain[2] * error[2];
        for (uint8_t j = i; j < 3; j++) {
            p[k++] = noise_ * gain[j];
        }
    }
}

// Measurement noise and acceptance of gravity for the next update.
void Attitude_Estimator::schedule_noise(const Vector3 &measured, const Vector3 &gyro_rads, bool aided)
{
    const Vector3 down = gravity_of(q_);
    const Vector3 error = {down.x - measured.x, down.y - measured.y, down.z - measured.z};
    const float residual = lesser(norm(error), 0.25f);
    // A sample that vibration makes long must weigh as much as the short one that follows, or their
    // mean leans. So only stock looks at the length of a single sample.
    const float length = stock_ || unsure_ || !valid() ? norm(measured) : mean_norm_ / reference_g_;
    const float excess = fabsf(length - 1.0f);

    const float blend = static_cast<float>(disagreement_) * 0.001f;
    const float distance = (1.0f - blend) * residual + blend * excess;
    const float root = 1.0f + 20.0f * distance;
    noise_ = lesser(30.0f * root * root, 1000.0f);

    const float mean_excess = stock_ || unsure_ ? mean_norm_ - 1.0f : mean_norm_ / reference_g_ - 1.0f;
    norm_error_lp_ = 0.998f * norm_error_lp_ + 0.002f * mean_excess;
    if (fabsf(mean_excess) >= 0.05f) {
        reject_ = true;
        disagreement_ = 0;
    } else if (fabsf(norm_error_lp_) < 0.035f) {
        reject_ = false;
        if (residual > 3.0f * excess + 0.05f) {
            disagreement_ = disagreement_ < 1000 ? static_cast<uint16_t>(disagreement_ + 1U) : uint16_t{1000};
        } else if (disagreement_ > 0) {
            disagreement_--;
        }
    }

    if (!stock_ && !implausible_ && !unsure_ && valid()) {
        reject_ = false;  // weigh() only slows the correction
    }

    gyro_norm_lp_ = 0.9f * gyro_norm_lp_ + 0.1f * deg_from_radians(norm(gyro_rads));
    if (aided) {
        noise_ = 12.0f - lesser(0.1f * gyro_norm_lp_, 10.0f);
        reject_ = false;
    }
    if (boost_request_ && !reject_) {
        boost_request_ = false;
        boost_left_ = 5000;
    }
    if (boost_left_ > 0 && !reject_) {
        boost_left_--;
        noise_ = greater(0.1f * noise_, 1.0f);
    } else {
        boost_left_ = 0;
    }
    if (startup_left_ > 0) {
        startup_left_ = static_cast<uint16_t>(startup_left_ - (stock_ || valid() ? 1U : 0U));
        noise_ = 1.0f;
        reject_ = false;
    }
    if (!aided && !stock_) {
        const float square = doubt_ * doubt_;
        noise_ += belief_ * (lesser(noise_, 3.0f) - noise_);
        noise_ *= 1.0f + 10000.0f * square * square;
    }
}

void Attitude_Estimator::average(const Vector3 &accel_g)
{
    window_[0].add(window_index_, accel_g.x);
    window_[1].add(window_index_, accel_g.y);
    window_[2].add(window_index_, accel_g.z);
    window_index_ = window_index_ == Window::SIZE - 1 ? uint8_t{0} : static_cast<uint8_t>(window_index_ + 1U);
    constexpr float SCALE = 1.0f / static_cast<float>(Window::SIZE);
    mean_accel_ = {window_[0].sum * SCALE, window_[1].sum * SCALE, window_[2].sum * SCALE};
    mean_norm_ = norm(mean_accel_);
    // Removing 1 g along estimated vertical leaves the same length in either frame.
    const Vector3 down = gravity_of(q_);
    linear_norm_ = norm({mean_accel_.x - down.x, mean_accel_.y - down.y, mean_accel_.z - down.z});
}

// How far the accelerometer can be believed. Stock takes any force within 5 % of 1 g for gravity
// and ignores the rest. A level turn at 17 degrees of bank or 0.3 g along a line stays within
// that, and tilts its horizon. Size and direction together tell more. While the vehicle
// accelerates and the estimate is right, the force along estimated down is 1 g and the total is
// more. While it rests and the estimate is wrong, the total is 1 g and the part along down less.
// Doubt only makes the correction slower. Where the two look the same, stock's law stays.
void Attitude_Estimator::weigh(uint32_t elapsed_ms, bool aided)
{
    const bool usable = status_ == Attitude_Status::VALID || status_ == Attitude_Status::COASTING;
    if (stock_ || !usable) {
        doubt_ = belief_ = side_ = speed_[0] = speed_[1] = 0.0f;
        tilted_ = implausible_ = false;
        still_ms_ = 0;
        return;
    }
    const float dt_s = static_cast<float>(elapsed_ms) * 0.001f;
    const Vector3 down = gravity_of(q_);
    const float scale = 1.0f / reference_g_, total = greater(mean_norm_ * scale, 0.01f);
    const float along = (mean_accel_.x * down.x + mean_accel_.y * down.y + mean_accel_.z * down.z) * scale;
    const float side = sqrtf(greater(total * total - along * along, 0.0f)) / total;  // sine of the angle between them
    const float over = total - 1.0f, under = 1.0f - along;
    const float steep = within((side - 0.04f) * 33.3f, 0.0f, 1.0f);  // from 2.3 to 4 degrees
    tilted_ = steep > 0.5f && !aided;
    side_ = side;

    // What the accelerometer reads at rest. Sudden rest cannot be told from a steady force in the
    // first seconds, so a start that read something else than 1 g waits until no vehicle could
    // have accelerated for so long.
    still_ms_ = steep < 0.5f ? still_ms_ + elapsed_ms : 0U;
    const bool waited = unsure_ && still_ms_ >= STILL_MS;
    const bool known_down = aided ? fabsf(along - 1.0f) < 0.05f : steep <= 0.0f && fabsf(over) < 0.08f && !unsure_;
    if (known_down || waited) {
        const float gain = waited ? 1.0f : 0.05f;  // per second
        const float seen = aided ? along * reference_g_ : mean_norm_;
        reference_g_ = within(reference_g_ + gain * dt_s * (seen - reference_g_), 0.95f, 1.03f);
        learned_ms_ = learned_ms_ < 40000U ? learned_ms_ + elapsed_ms : learned_ms_;
    }

    if (aided) {
        doubt_ = belief_ = speed_[0] = speed_[1] = 0.0f;
        implausible_ = unsure_ = false;
        return;
    }
    if (unsure_) {
        // Nothing but the accelerometer has shown a direction yet, so follow it until it reads 1 g.
        unsure_ms_ = fabsf(over) > 0.01f || tilted_ ? uint16_t{0} : static_cast<uint16_t>(unsure_ms_ + elapsed_ms);
        unsure_ = unsure_ms_ < 1000;
    }

    // A force to one side adds up to a speed, which turns with the vehicle in a circle. Beyond
    // any speed of this vehicle it was no acceleration, and the horizon is what is wrong.
    constexpr float G = 9.81f, SPEED_MAX = 80.0f;
    if (tilted_) {
        const float w = q_[0], x = q_[1], y = q_[2], z = q_[3];
        const Vector3 &a = mean_accel_;
        speed_[0] += G * dt_s * ((1.0f - 2.0f * (y * y + z * z)) * a.x + 2.0f * (x * y - w * z) * a.y + 2.0f * (x * z + w * y) * a.z);
        speed_[1] += G * dt_s * (2.0f * (x * y + w * z) * a.x + (1.0f - 2.0f * (x * x + z * z)) * a.y + 2.0f * (y * z - w * x) * a.z);
        implausible_ = implausible_ || speed_[0] * speed_[0] + speed_[1] * speed_[1] > SPEED_MAX * SPEED_MAX;
    } else {
        speed_[0] -= 0.5f * dt_s * speed_[0];
        speed_[1] -= 0.5f * dt_s * speed_[1];
        implausible_ = false;
    }

    // The accelerometer's own error has to stay below the evidence.
    over_lp_ += lesser(dt_s, 1.0f) * (over - over_lp_);
    if (steep <= 0.0f) {
        over_spread_ += 0.25f * dt_s * (fabsf(over - over_lp_) - over_spread_);
    }
    const float error = 0.012f - 0.008f * static_cast<float>(learned_ms_) * (1.0f / 40000.0f) + 1.5f * over_spread_;
    const float share = 4.0f / greater(side * side, 1.0e-4f);
    const float turning = within((over - error - greater(under, 0.0f)) * share, 0.0f, 1.0f);
    const float shaken = within((fabsf(over) - 0.03f) * 33.3f, 0.0f, 1.0f);
    const float wanted = implausible_ || unsure_ ? 0.0f : steep * greater(turning, shaken);
    doubt_ += lesser(dt_s * (wanted > doubt_ ? 20.0f : 3.3f), 1.0f) * (wanted - doubt_);
    const float wrong = steep * within((under - error - greater(over, 0.0f)) * share, 0.0f, 1.0f);
    belief_ += dt_s * (wrong - belief_);
}

void Attitude_Estimator::judge(const Vector3 &unit, const float gravity[3], float dt_s)
{
    const uint32_t elapsed_ms = static_cast<uint32_t>(dt_s * 1000.0f + 0.5f);
    constexpr float SMOOTH = 0.05f;
    residual_lp_.x += SMOOTH * (unit.x - gravity[0] - residual_lp_.x);
    residual_lp_.y += SMOOTH * (unit.y - gravity[1] - residual_lp_.y);
    residual_lp_.z += SMOOTH * (unit.z - gravity[2] - residual_lp_.z);
    const float disagreement = norm(residual_lp_);
    const bool near_one_g = fabsf(mean_norm_ - 1.0f) < 0.05f;

    if (status_ == Attitude_Status::CONVERGING || status_ == Attitude_Status::LOST) {
        // A vehicle that shakes never agrees for long. Its average does.
        constexpr float SLOW = 0.002f;
        constexpr uint16_t SHAKEN_MS = 2000;
        residual_slow_.x += SLOW * (unit.x - gravity[0] - residual_slow_.x);
        residual_slow_.y += SLOW * (unit.y - gravity[1] - residual_slow_.y);
        residual_slow_.z += SLOW * (unit.z - gravity[2] - residual_slow_.z);
        converging_ms_ = converging_ms_ < SHAKEN_MS ? static_cast<uint16_t>(converging_ms_ + elapsed_ms) : converging_ms_;
        const bool shaken = !stock_ && converging_ms_ >= SHAKEN_MS;
        const bool steady = near_one_g && !reject_ && (disagreement < 0.02f || (shaken && norm(residual_slow_) < 0.03f));
        // 1 % of 1 g too much is 0.14 g to the side, which tilts the first horizon by 8 degrees.
        const bool sure = stock_ || fabsf(mean_norm_ - reference_g_) < 0.01f || (shaken && fabsf(norm_error_lp_) < 0.01f);
        unsure_ms_ = steady ? static_cast<uint16_t>(unsure_ms_ + elapsed_ms) : uint16_t{0};
        const bool agrees = steady && (sure || unsure_ms_ >= UNSURE_MS);
        agree_ms_ = agrees ? static_cast<uint16_t>(agree_ms_ + elapsed_ms) : uint16_t{0};
        if (agree_ms_ >= CONVERGE_MS) {
            unsure_ = !sure;
            unsure_ms_ = 0;
            status_ = sure ? Attitude_Status::VALID : Attitude_Status::COASTING;
            agree_ms_ = contradict_ms_ = 0;
            coast_ms_ = 0;
        }
        return;
    }
    // Stock follows the accelerometer closely for its first 10 s. A turn in that time tilts its horizon.
    if (!stock_ && !unsure_ && startup_left_ > SETTLE_MS) {
        startup_left_ = SETTLE_MS;
    }
    const bool coasting = reject_ || unsure_ || tilted_ || doubt_ > 0.5f;
    coast_ms_ = coasting ? coast_ms_ + elapsed_ms : 0U;
    // About 20 degrees, although the correction had time: the gyro cannot be right.
    const bool contradicts = side_ > 0.35f && belief_ > 0.5f;
    contradict_ms_ = contradicts ? static_cast<uint16_t>(contradict_ms_ + elapsed_ms) : uint16_t{0};
    if (!stock_ && contradict_ms_ >= CONTRADICT_MS) {
        reacquire();
        status_ = Attitude_Status::LOST;
    } else {
        status_ = coasting ? Attitude_Status::COASTING : Attitude_Status::VALID;
    }
}

}  // namespace Gimbal
