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
constexpr Wheels kCompatibility{1.0f, -1.0f, -1.0f, 1.0f};

Wheels completeWheelSpeeds(Wheels speed, unsigned mask) noexcept {
    if (std::popcount(mask) != 3)
        return speed;

    for (unsigned missing = 0; missing < speed.size(); ++missing) {
        if (mask & (1u << missing))
            continue;

        float sum = 0.0f;
        for (unsigned i = 0; i < speed.size(); ++i)
            if (i != missing)
                sum += kCompatibility[i] * speed[i];
        speed[missing] = -sum / kCompatibility[missing];
        break;
    }
    return speed;
}

// 标准 X 型麦轮（轮序 FL、BL、BR、FR），+x 前、+y 左、+z 逆时针：
// w = (vx - vy - k*wz, vx + vy - k*wz, vx - vy + k*wz, vx + vy + k*wz) / r。
Body forwardKinematics(const Wheels& speed, float radius, float k) noexcept {
    const float quarter_radius = radius * 0.25f;
    return {
        quarter_radius * (speed[0] + speed[1] + speed[2] + speed[3]),
        quarter_radius * (-speed[0] + speed[1] - speed[2] + speed[3]),
        radius / (4.0f * k) * (-speed[0] - speed[1] + speed[2] + speed[3])};
}

// 四个轮缘的目标线速度（m/s），轮序 FL、BL、BR、FR。
Wheels inverseKinematicsWheelLinear(const std::array<float, 6>& target,
                                    float k) noexcept {
    const float vx = target[0];
    const float vy = target[1];
    const float yaw = k * target[2];
    return {vx - vy - yaw, vx + vy - yaw, vx - vy + yaw, vx + vy + yaw};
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
        quarter_radius * (wrench[0] + wrench[1] - yaw),
        quarter_radius * (wrench[0] - wrench[1] + yaw),
        quarter_radius * (wrench[0] + wrench[1] + yaw)};

    if (std::popcount(mask) != 3)
        return torque;

    for (unsigned missing = 0; missing < torque.size(); ++missing) {
        if (mask & (1u << missing))
            continue;

        // 保持车体广义力不变，同时把缺失轮的力矩压到零。
        const float lambda = -torque[missing] / kCompatibility[missing];
        for (unsigned i = 0; i < torque.size(); ++i)
            torque[i] += lambda * kCompatibility[i];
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
    return std::isfinite(kWheelRadiusM) && kWheelRadiusM > 0.0f &&
           std::isfinite(kWheelbaseM) && kWheelbaseM > 0.0f &&
           std::isfinite(kTrackWidthM) && kTrackWidthM > 0.0f &&
           std::isfinite(kMassKg) && kMassKg > 0.0f &&
           std::isfinite(kYawInertiaKgM2) && kYawInertiaKgM2 >= 0.0f &&
           std::isfinite(kGearRatio) && kGearRatio > 0.0f &&
           std::isfinite(kTransmissionEfficiency) && kTransmissionEfficiency > 0.0f &&
           kTransmissionEfficiency <= 1.0f;
}

void MecanumChassis::resetBodyPids() noexcept {
    VxPid_.Reset();
    VyPid_.Reset();
    WzPid_.Reset();
}

void MecanumChassis::resetWheelPids() noexcept {
    WheelFLPid_.Reset();
    WheelBLPid_.Reset();
    WheelBRPid_.Reset();
    WheelFRPid_.Reset();
}

void MecanumChassis::resetWheelPid(unsigned index) noexcept {
    switch (index) {
    case 0U: WheelFLPid_.Reset(); break;
    case 1U: WheelBLPid_.Reset(); break;
    case 2U: WheelBRPid_.Reset(); break;
    case 3U: WheelFRPid_.Reset(); break;
    default: break;
    }
}

void MecanumChassis::init() noexcept {
    IrqGuard Guard;
    target_ = {};
    external_yaw_rate_rad_s_ = 0.0f;
    external_yaw_rate_valid_ = false;
    per_wheel_speed_ = false;
    enabled_ = {};
    previous_mask_ = 0;
    Odometry_ = {};
    resetBodyPids();
    resetWheelPids();

    bool signs_valid = true;
    for (const auto sign : motor_signs_)
        signs_valid = signs_valid && (sign == 1 || sign == -1);
    const bool can_enable = signs_valid && parametersValid();

    for (unsigned i = 0; i < motors_.size(); ++i) {
        const bool cleared = motors_[i]->setTorque(0.0f);
        enabled_[i] = can_enable && cleared && motors_[i]->enable();
    }
}

bool MecanumChassis::setTarget(float vx_mps, float vy_mps, float wz_rad_s) noexcept {
    return setTarget(vx_mps, vy_mps, wz_rad_s, 0.0f, 0.0f, 0.0f);
}

bool MecanumChassis::setTarget(float vx_mps, float vy_mps, float wz_rad_s,
                               float ax_mps2, float ay_mps2,
                               float alpha_rad_s2) noexcept {
    if (!std::isfinite(vx_mps) || !std::isfinite(vy_mps) || !std::isfinite(wz_rad_s) ||
        !std::isfinite(ax_mps2) || !std::isfinite(ay_mps2) ||
        !std::isfinite(alpha_rad_s2))
        return false;

    IrqGuard Guard;
    target_ = {vx_mps, vy_mps, wz_rad_s, ax_mps2, ay_mps2, alpha_rad_s2};
    return true;
}

void MecanumChassis::setYawRateFeedback(float wz_rad_s, bool valid) noexcept {
    IrqGuard Guard;
    external_yaw_rate_valid_ = valid && std::isfinite(wz_rad_s);
    external_yaw_rate_rad_s_ = external_yaw_rate_valid_ ? wz_rad_s : 0.0f;
}

bool MecanumChassis::applyOpenLoopYawTorque(float yaw_torque_nm) noexcept {
    if (!parametersValid() || !std::isfinite(yaw_torque_nm)) {
        for (auto* motor : motors_)
            motor->setTorque(0.0f);
        return false;
    }

    bool all_enabled = true;
    for (const auto enabled : enabled_)
        all_enabled = all_enabled && enabled;
    if (!all_enabled) {
        for (auto* motor : motors_)
            motor->setTorque(0.0f);
        return false;
    }

    const float k = 0.5f * (kWheelbaseM + kTrackWidthM);
    const Wheels wheel_torque =
        distributeWheelTorque(Body{0.0f, 0.0f, yaw_torque_nm}, kWheelRadiusM, k, 0b1111U);
    const float wheel_to_motor = 1.0f / (kGearRatio * kTransmissionEfficiency);
    for (unsigned i = 0; i < motors_.size(); ++i) {
        const float motor_torque = wheel_torque[i] * motor_signs_[i] * wheel_to_motor;
        motors_[i]->setTorque(std::isfinite(motor_torque) ? motor_torque : 0.0f);
    }
    return true;
}

void MecanumChassis::setPerWheelSpeedControl(bool enabled) noexcept {
    IrqGuard Guard;
    if (enabled == per_wheel_speed_) return;
    per_wheel_speed_ = enabled;
    resetBodyPids();
    resetWheelPids();
}

void MecanumChassis::resetController() noexcept {
    IrqGuard Guard;
    target_ = {};
    external_yaw_rate_rad_s_ = 0.0f;
    external_yaw_rate_valid_ = false;
    resetBodyPids();
    resetWheelPids();
}

void MecanumChassis::tick() noexcept {
    std::array<float, 6> target;
    std::array<MotorFeedback, 4> feedback;
    std::uint32_t now;
    float external_yaw_rate = 0.0f;
    bool external_yaw_valid = false;
    bool per_wheel_speed = false;
    {
        IrqGuard Guard;
        target = target_;
        for (unsigned i = 0; i < motors_.size(); ++i)
            feedback[i] = motors_[i]->feedback();
        external_yaw_rate = external_yaw_rate_rad_s_;
        external_yaw_valid = external_yaw_rate_valid_;
        per_wheel_speed = per_wheel_speed_;
        now = HAL_GetTick();
    }

    if (!parametersValid()) {
        for (auto* motor : motors_)
            motor->setTorque(0.0f);
        IrqGuard Guard;
        Odometry_ = {};
        Odometry_.sample_time_ms = now;
        return;
    }

    Wheels speed{};
    unsigned mask = 0;
    std::uint32_t oldest_age_ms = 0;
    for (unsigned i = 0; i < motors_.size(); ++i) {
        const auto& sample = feedback[i];
        if (!enabled_[i] || !sample.valid || !std::isfinite(sample.velocity_rad_s) ||
            now - sample.last_rx_ms > kOfflineTimeoutMs)
            continue;

        const float wheel_speed = sample.velocity_rad_s * motor_signs_[i] / kGearRatio;
        if (!std::isfinite(wheel_speed))
            continue;
        mask |= 1u << i;
        speed[i] = wheel_speed;
        oldest_age_ms = std::max(oldest_age_ms, now - sample.last_rx_ms);
    }

    if (mask != previous_mask_) {
        if (!per_wheel_speed) resetBodyPids();
        for (unsigned i = 0; i < motors_.size(); ++i) {
            if (((mask ^ previous_mask_) & (1u << i)) != 0U) {
                resetWheelPid(i);
            }
        }
        previous_mask_ = mask;
    }

    Wheels torque{};
    Body observed{};
    const unsigned online = static_cast<unsigned>(std::popcount(mask));
    if (online >= 3) {
        const float k = 0.5f * (kWheelbaseM + kTrackWidthM);
        const Wheels complete = completeWheelSpeeds(speed, mask);
        observed = forwardKinematics(complete, kWheelRadiusM, k);

        if (per_wheel_speed) {
            // 升起工况：四轮各自跟踪轮缘速度，不再把轮速抽象成车体速度环。
            const Wheels target_wheel_linear =
                inverseKinematicsWheelLinear(target, k);
            for (unsigned i = 0; i < motors_.size(); ++i) {
                if ((mask & (1u << i)) == 0U) continue;
                const float feedback_linear_mps = speed[i] * kWheelRadiusM;
                float force_n = 0.0f;
                switch (i) {
                case 0U: force_n = WheelFLPid_.Calculate(
                                   target_wheel_linear[0], feedback_linear_mps); break;
                case 1U: force_n = WheelBLPid_.Calculate(
                                   target_wheel_linear[1], feedback_linear_mps); break;
                case 2U: force_n = WheelBRPid_.Calculate(
                                   target_wheel_linear[2], feedback_linear_mps); break;
                case 3U: force_n = WheelFRPid_.Calculate(
                                   target_wheel_linear[3], feedback_linear_mps); break;
                default: break;
                }
                torque[i] = force_n * kWheelRadiusM;
            }
        } else {
            const Body feedforward = bodyFeedforward(target, kMassKg, kYawInertiaKgM2);
            const float yaw_rate_feedback = external_yaw_valid ? external_yaw_rate : observed[2];
            const Body wrench{
                feedforward[0] + VxPid_.Calculate(target[0], observed[0]),
                feedforward[1] + VyPid_.Calculate(target[1], observed[1]),
                feedforward[2] + WzPid_.Calculate(target[2], yaw_rate_feedback)};

            if (std::isfinite(wrench[0]) && std::isfinite(wrench[1]) &&
                std::isfinite(wrench[2]))
                torque = distributeWheelTorque(wrench, kWheelRadiusM, k, mask);
        }
    }

    const float wheel_to_motor = 1.0f / (kGearRatio * kTransmissionEfficiency);
    for (unsigned i = 0; i < motors_.size(); ++i) {
        const float motor_torque = torque[i] * motor_signs_[i] * wheel_to_motor;
        motors_[i]->setTorque(std::isfinite(motor_torque) ? motor_torque : 0.0f);
    }

    {
        IrqGuard Guard;
        Odometry_.sample_time_ms = now;
        Odometry_.valid = online >= 3;
        Odometry_.oldest_rx_age_ms = online >= 3 ? oldest_age_ms : 0U;
        Odometry_.vx_mps = online >= 3 ? observed[0] : 0.0f;
        Odometry_.vy_mps = online >= 3 ? observed[1] : 0.0f;
        Odometry_.wz_rad_s = online >= 3 ? observed[2] : 0.0f;
    }
}

MecanumChassis::Odometry MecanumChassis::odometry() const noexcept {
    IrqGuard Guard;
    return Odometry_;
}
