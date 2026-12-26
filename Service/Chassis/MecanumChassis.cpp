/**
 * @file    MecanumChassis.cpp
 * @brief   麦轮底盘速度控制与车体级惯量前馈。
 *
 * @author  kZ_Yi
 * @date    2026-12-24
 *
 * @details
 * 对标准 X 型滚子布置的刚性底盘，轮速方程和力矩分配是精确的。惯性前馈
 * 只知道平移质量和偏航转动惯量；轮毂、转子惯量和轮端阻尼不在模型中，
 * 这些部分需要由反馈补足。四轮力矩取 L2 最小范数解。只有三个轮子反馈
 * 新鲜时，利用力矩零空间分量把缺失轮力矩压到零，并通过刚体相容关系重建
 * 车体速度。新鲜轮子少于三个时，本拍不驱动。
 */
#include "MecanumChassis.hpp"
#include "irq_guard.hpp"

#include <algorithm>
#include <bit>
#include <cmath>

namespace {
using Wheels = std::array<float, 4>;
using Body = std::array<float, 3>;

// [FL, BL, BR, FR]。刚体运动时轮速满足：
// FL - BL - BR + FR = 0。同一方向也是力矩零空间，
// 改变轮端力矩而不会改变车体广义力。
constexpr Wheels compatibility{1.0f, -1.0f, -1.0f, 1.0f};

Wheels completeWheelSpeeds(Wheels speed, unsigned mask) noexcept {
    if (std::popcount(mask) != 3)
        return speed;

    for (unsigned missing = 0; missing < speed.size(); ++missing) {
        if (mask & (1u << missing))
            continue;

        float sum = 0.0f;
        for (unsigned i = 0; i < speed.size(); ++i)
            if (i != missing)
                sum += compatibility[i] * speed[i];
        speed[missing] = -sum / compatibility[missing];
        break;
    }
    return speed;
}

Body forwardKinematics(const Wheels& speed, float radius, float k) noexcept {
    const float quarter_radius = radius * 0.25f;
    return {
        quarter_radius * (speed[0] + speed[1] + speed[2] + speed[3]),
        quarter_radius * (-speed[0] - speed[1] + speed[2] + speed[3]),
        radius / (4.0f * k) * (-speed[0] + speed[1] - speed[2] + speed[3])};
}

Body bodyFeedforward(const std::array<float, 6>& target, float mass,
                     float yaw_inertia) noexcept {
    return {
        mass * (target[3] - target[2] * target[1]),
        mass * (target[4] + target[2] * target[0]),
        yaw_inertia * target[5]};
}

Wheels distributeWheelTorque(const Body& wrench, float radius, float k,
                             unsigned mask) noexcept {
    const float quarter_radius = radius * 0.25f;
    const float yaw = wrench[2] / k;
    Wheels torque{
        quarter_radius * (wrench[0] - wrench[1] - yaw),
        quarter_radius * (wrench[0] - wrench[1] + yaw),
        quarter_radius * (wrench[0] + wrench[1] - yaw),
        quarter_radius * (wrench[0] + wrench[1] + yaw)};

    if (std::popcount(mask) != 3)
        return torque;

    for (unsigned missing = 0; missing < torque.size(); ++missing) {
        if (mask & (1u << missing))
            continue;

        // 保持车体广义力不变，同时把缺失轮的力矩压到零。
        const float lambda = -torque[missing] / compatibility[missing];
        for (unsigned i = 0; i < torque.size(); ++i)
            torque[i] += lambda * compatibility[i];
        torque[missing] = 0.0f;
        break;
    }
    return torque;
}
} // 匿名命名空间

MecanumChassis::MecanumChassis(Motor& m1, Motor& m2, Motor& m3, Motor& m4,
                               std::array<std::int8_t, 4> motor_signs) noexcept
    : motors_{&m1, &m2, &m3, &m4}, motor_signs_(motor_signs) {}

bool MecanumChassis::parametersValid() noexcept {
    return std::isfinite(wheel_radius_m_) && wheel_radius_m_ > 0.0f &&
           std::isfinite(wheelbase_m_) && wheelbase_m_ > 0.0f &&
           std::isfinite(track_width_m_) && track_width_m_ > 0.0f &&
           std::isfinite(mass_kg_) && mass_kg_ > 0.0f &&
           std::isfinite(yaw_inertia_kg_m2_) && yaw_inertia_kg_m2_ > 0.0f &&
           std::isfinite(gear_ratio_) && gear_ratio_ > 0.0f &&
           std::isfinite(transmission_efficiency_) && transmission_efficiency_ > 0.0f &&
           transmission_efficiency_ <= 1.0f;
}

void MecanumChassis::Init() noexcept {
    IrqGuard guard;
    target_ = {};
    enabled_ = {};
    previous_mask_ = 0;
    odometry_ = {};
    vx_pid_.Reset();
    vy_pid_.Reset();
    wz_pid_.Reset();

    bool signs_valid = true;
    for (const auto sign : motor_signs_)
        signs_valid = signs_valid && (sign == 1 || sign == -1);
    const bool can_enable = signs_valid && parametersValid();

    for (unsigned i = 0; i < motors_.size(); ++i) {
        const bool cleared = motors_[i]->setTorque(0.0f);
        enabled_[i] = can_enable && cleared && motors_[i]->enable();
    }
}

bool MecanumChassis::SetTarget(float vx_mps, float vy_mps, float wz_rad_s) noexcept {
    return SetTarget(vx_mps, vy_mps, wz_rad_s, 0.0f, 0.0f, 0.0f);
}

bool MecanumChassis::SetTarget(float vx_mps, float vy_mps, float wz_rad_s,
                               float ax_mps2, float ay_mps2,
                               float alpha_rad_s2) noexcept {
    if (!std::isfinite(vx_mps) || !std::isfinite(vy_mps) || !std::isfinite(wz_rad_s) ||
        !std::isfinite(ax_mps2) || !std::isfinite(ay_mps2) ||
        !std::isfinite(alpha_rad_s2))
        return false;

    IrqGuard guard;
    target_ = {vx_mps, vy_mps, wz_rad_s, ax_mps2, ay_mps2, alpha_rad_s2};
    return true;
}

void MecanumChassis::Tick() noexcept {
    std::array<float, 6> target;
    std::array<MotorFeedback, 4> feedback;
    std::uint32_t now;
    {
        IrqGuard guard;
        target = target_;
        for (unsigned i = 0; i < motors_.size(); ++i)
            feedback[i] = motors_[i]->feedback();
        now = HAL_GetTick();
    }

    if (!parametersValid()) {
        for (auto* motor : motors_)
            motor->setTorque(0.0f);
        IrqGuard guard;
        odometry_ = {};
        odometry_.sample_time_ms = now;
        return;
    }

    Wheels speed{};
    unsigned mask = 0;
    std::uint32_t oldest_age_ms = 0;
    for (unsigned i = 0; i < motors_.size(); ++i) {
        const auto& sample = feedback[i];
        if (!enabled_[i] || !sample.valid || !std::isfinite(sample.velocity_rad_s) ||
            now - sample.last_rx_ms > offline_timeout_ms_)
            continue;

        const float wheel_speed = sample.velocity_rad_s * motor_signs_[i] / gear_ratio_;
        if (!std::isfinite(wheel_speed))
            continue;
        mask |= 1u << i;
        speed[i] = wheel_speed;
        oldest_age_ms = std::max(oldest_age_ms, now - sample.last_rx_ms);
    }

    if (mask != previous_mask_) {
        vx_pid_.Reset();
        vy_pid_.Reset();
        wz_pid_.Reset();
        previous_mask_ = mask;
    }

    Wheels torque{};
    Body observed{};
    const unsigned online = static_cast<unsigned>(std::popcount(mask));
    if (online >= 3) {
        const float k = 0.5f * (wheelbase_m_ + track_width_m_);
        const Wheels complete = completeWheelSpeeds(speed, mask);
        observed = forwardKinematics(complete, wheel_radius_m_, k);

        const Body feedforward = bodyFeedforward(target, mass_kg_, yaw_inertia_kg_m2_);
        const Body wrench{
            feedforward[0] + vx_pid_.Calculate(target[0], observed[0]),
            feedforward[1] + vy_pid_.Calculate(target[1], observed[1]),
            feedforward[2] + wz_pid_.Calculate(target[2], observed[2])};

        if (std::isfinite(wrench[0]) && std::isfinite(wrench[1]) &&
            std::isfinite(wrench[2]))
            torque = distributeWheelTorque(wrench, wheel_radius_m_, k, mask);
    }

    const float wheel_to_motor = 1.0f / (gear_ratio_ * transmission_efficiency_);
    for (unsigned i = 0; i < motors_.size(); ++i) {
        const float motor_torque = torque[i] * motor_signs_[i] * wheel_to_motor;
        motors_[i]->setTorque(std::isfinite(motor_torque) ? motor_torque : 0.0f);
    }

    {
        IrqGuard guard;
        odometry_.sample_time_ms = now;
        odometry_.valid = online >= 3;
        odometry_.oldest_rx_age_ms = online >= 3 ? oldest_age_ms : 0U;
        odometry_.vx_mps = online >= 3 ? observed[0] : 0.0f;
        odometry_.vy_mps = online >= 3 ? observed[1] : 0.0f;
        odometry_.wz_rad_s = online >= 3 ? observed[2] : 0.0f;
    }
}

MecanumChassis::Odometry MecanumChassis::odometry() const noexcept {
    IrqGuard guard;
    return odometry_;
}
