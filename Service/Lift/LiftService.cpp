/**
 * @file    LiftService.cpp
 * @brief   四腿同步升降与两轮接近驱动的基础机构服务。
 */
#include "LiftService.hpp"

#include "dm_motor.hpp"
#include "irq_guard.hpp"
#include "m3508.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace {
constexpr float kDtS = 0.001f;
constexpr std::uint32_t kFeedbackTimeoutMs = 50U;
constexpr float kPositionKpMax = 500.0f;

constexpr std::uint8_t kFrontMask = 0x03U;
constexpr std::uint8_t kRearMask = 0x0cU;
constexpr std::uint8_t kAllMask = 0x0fU;

bool positiveFinite(float value) noexcept {
    return std::isfinite(value) && value > 0.0f;
}

bool nonnegativeFinite(float value) noexcept {
    return std::isfinite(value) && value >= 0.0f;
}

struct PidGains {
    float kp{};
    float ki{};
    float kd{};
};

// 外环和内环共用的位置/速度 PID。积分项采用条件抗饱和，前馈也计入输出限幅。
float updatePid(float& integral, float& previous_error, bool& has_previous,
                const PidGains& gains, float error, float feedforward, float limit) noexcept {
    if (!positiveFinite(limit)) return 0.0f;
    const float derivative =
        (gains.kd != 0.0f && has_previous) ? gains.kd * (error - previous_error) / kDtS : 0.0f;

    float output = gains.kp * error + integral + derivative + feedforward;
    if (gains.ki != 0.0f) {
        const bool saturated_high = output >= limit && error > 0.0f;
        const bool saturated_low = output <= -limit && error < 0.0f;
        if (!saturated_high && !saturated_low) {
            integral = std::clamp(integral + gains.ki * error * kDtS, -limit, limit);
        }
        output = gains.kp * error + integral + derivative + feedforward;
    }
    previous_error = error;
    has_previous = true;
    return std::clamp(output, -limit, limit);
}

bool feedbackFresh(const MotorFeedback& feedback, std::uint32_t now_ms) noexcept {
    return feedback.valid && (now_ms - feedback.last_rx_ms) <= kFeedbackTimeoutMs;
}

std::uint8_t groupMask(LiftService::Group group) noexcept {
    switch (group) {
    case LiftService::Group::All:
        return kAllMask;
    case LiftService::Group::Front:
        return kFrontMask;
    case LiftService::Group::Rear:
        return kRearMask;
    }
    return 0U;
}

struct ProfileStep {
    float reference_rad;
    float speed_rad_s;
};

// 速度受限、加速度受限的公共轨迹；接近目标时按制动距离降速，跨过目标时直接停在目标值。
ProfileStep advanceProfile(float reference_rad, float speed_rad_s, float target_rad,
                           float max_speed_rad_s, float max_accel_rad_s2) noexcept {
    const float error_rad = target_rad - reference_rad;
    if (error_rad == 0.0f) return {target_rad, 0.0f};

    const float braking_speed = std::sqrt(2.0f * max_accel_rad_s2 * std::abs(error_rad));
    const float desired_magnitude = std::min(max_speed_rad_s, braking_speed);
    const float desired_speed = std::copysign(desired_magnitude, error_rad);
    const float max_speed_change = max_accel_rad_s2 * kDtS;
    const float next_speed =
        speed_rad_s + std::clamp(desired_speed - speed_rad_s, -max_speed_change, max_speed_change);
    const float next_reference = reference_rad + next_speed * kDtS;

    if ((error_rad > 0.0f && next_reference >= target_rad) ||
        (error_rad < 0.0f && next_reference <= target_rad)) {
        return {target_rad, 0.0f};
    }
    return {next_reference, next_speed};
}
} // 匿名命名空间

LiftService::LiftService(std::array<DmMotor*, kLegCount> legs,
                         std::array<M3508*, kDriveCount> wheels,
                         const Config& config) noexcept
    : legs_(legs), wheels_(wheels), config_(config) {}

bool LiftService::configValid() const noexcept {
    for (const auto& leg : config_.legs) {
        if ((leg.direction != 1 && leg.direction != -1) ||
            !positiveFinite(leg.position_kp) || leg.position_kp > kPositionKpMax ||
            !nonnegativeFinite(leg.position_ki) || !nonnegativeFinite(leg.position_kd) ||
            !positiveFinite(leg.velocity_kp) ||
            !nonnegativeFinite(leg.velocity_ki) || !nonnegativeFinite(leg.velocity_kd) ||
            !std::isfinite(leg.zero_offset_rad)) {
            return false;
        }
    }
    for (const auto direction : config_.wheel_direction) {
        if (direction != 1 && direction != -1) return false;
    }

    return positiveFinite(config_.max_extension_rad) &&
           positiveFinite(config_.max_speed_rad_s) &&
           config_.max_speed_rad_s <= DmMotor::kVMax &&
           positiveFinite(config_.max_accel_rad_s2) &&
           positiveFinite(config_.sync_tolerance_rad) &&
           positiveFinite(config_.sync_gain) &&
           positiveFinite(config_.sync_correction_limit_rad) &&
           positiveFinite(config_.position_tolerance_rad) &&
           positiveFinite(config_.settle_speed_rad_s) &&
           positiveFinite(config_.max_leg_torque_nm) &&
           positiveFinite(config_.max_wheel_torque_nm);
}

bool LiftService::init() noexcept {
    if (initialized_ || !configValid()) return false;
    for (const auto* leg : legs_) {
        if (!leg) return false;
    }
    for (const auto* wheel : wheels_) {
        if (!wheel) return false;
    }

    std::array<float, kLegCount> initial_extension_rad{};
    const std::uint32_t now_ms = HAL_GetTick();
    bool all_feedback_fresh = true;
    for (std::size_t i = 0; i < kLegCount; ++i) {
        const MotorFeedback feedback = legs_[i]->feedback();
        if (!feedbackFresh(feedback, now_ms)) {
            all_feedback_fresh = false;
            continue;
        }
        // 电机绝对零点减去固定软件偏置得到逻辑伸出角；不以本次上电位置做零点。
        initial_extension_rad[i] = static_cast<float>(
            static_cast<double>(config_.legs[i].direction) * feedback.multi_turn_rad -
            config_.legs[i].zero_offset_rad);
    }
    if (!all_feedback_fresh) {
        // DM 反馈是问询式的：未使能时不会主动周期上报，先发零力矩查询促使反馈返回。
        for (DmMotor* leg : legs_) {
            (void)leg->pollFeedback();
        }
        return false;
    }

    // 力矩模式下先写零目标再使能；随后由 tick() 的串级 PID 接管。
    for (DmMotor* leg : legs_) {
        if (!leg->setTorque(0.0f)) return false;
    }
    for (std::size_t i = 0; i < kDriveCount; ++i) {
        if (!wheels_[i]->setTorque(0.0f)) return false;
    }

    // 烧录/调试期间 MCU 停发超过驱动器的 CAN Timeout 时间后，DM 会报故障并拒绝使能。
    // 启动时先清一次故障，再按已有流程使能；若故障源仍存在，驱动器会再次报错。
    for (DmMotor* leg : legs_) {
        if (!leg->clearFault()) return false;
    }

    std::array<bool, kLegCount> legs_enabled{};
    std::array<bool, kDriveCount> wheels_enabled{};

    for (std::size_t i = 0; i < kLegCount; ++i) {
        if (!legs_[i]->enable()) {
            for (std::size_t j = 0; j < i; ++j) {
                if (legs_enabled[j]) (void)legs_[j]->disable();
            }
            return false;
        }
        legs_enabled[i] = true;
    }
    for (std::size_t i = 0; i < kDriveCount; ++i) {
        if (!wheels_[i]->enable()) {
            for (std::size_t j = 0; j < kLegCount; ++j) {
                if (legs_enabled[j]) (void)legs_[j]->disable();
            }
            for (std::size_t j = 0; j < i; ++j) {
                if (wheels_enabled[j]) (void)wheels_[j]->disable();
            }
            return false;
        }
        wheels_enabled[i] = true;
    }

    {
        IrqGuard guard;
        initialized_ = true;
        // 未收到运动命令前，保持在上电时的绝对伸出角。
        measured_extension_rad_ = initial_extension_rad;
        leg_target_extension_rad_ = initial_extension_rad;
        speed_target_rad_s_.fill(0.0f);
        speed_feedback_rad_s_.fill(0.0f);
        feedback_valid_.fill(true);
        wheel_torque_nm_.fill(0.0f);
        position_pid_.fill(PidState{});
        velocity_pid_.fill(PidState{});
        last_torque_nm_.fill(0.0f);

        moving_ = false;
        active_group_ = Group::All;
        active_mask_ = 0U;
        group_target_extension_rad_ = 0.0f;
        reference_rad_ = 0.0f;
        reference_speed_rad_s_ = 0.0f;
        sync_error_rad_ = 0.0f;
        wheel_command_nm_.fill(0.0f);
        lift_generation_ = 0U;
    }
    return true;
}

bool LiftService::setExtension(Group group, float extension_rad) noexcept {
    if (!std::isfinite(extension_rad) ||
        extension_rad < 0.0f || extension_rad > config_.max_extension_rad) {
        return false;
    }
    const std::uint8_t mask = groupMask(group);
    if (mask == 0U) return false;

    IrqGuard guard;
    if (!initialized_ || moving_) return false;

    const std::uint32_t now_ms = HAL_GetTick();
    double sum_rad = 0.0;
    float minimum_rad = 0.0f;
    float maximum_rad = 0.0f;
    bool first = true;
    unsigned count = 0;
    for (std::size_t i = 0; i < kLegCount; ++i) {
        if ((mask & (1U << i)) == 0U) continue;
        const MotorFeedback feedback = legs_[i]->feedback();
        if (!feedbackFresh(feedback, now_ms)) return false;
        const float extension_rad = static_cast<float>(
            static_cast<double>(config_.legs[i].direction) * feedback.multi_turn_rad -
            config_.legs[i].zero_offset_rad);
        sum_rad += static_cast<double>(extension_rad);
        if (first) {
            minimum_rad = extension_rad;
            maximum_rad = extension_rad;
            first = false;
        } else {
            minimum_rad = std::min(minimum_rad, extension_rad);
            maximum_rad = std::max(maximum_rad, extension_rad);
        }
        ++count;
    }
    if (count == 0U) return false;

    // 已有固定的零点偏置时，启动瞬间各腿逻辑高度可能并不相等。此时直接把参考放到
    // 目标位置，让各腿通过位置误差自行追平，避免参考从平均值缓升时把已经到位的腿
    // 一起往下拉。正常同步运行时腿间差在容差内，仍使用原有分段轨迹。
    const bool starts_spread = (maximum_rad - minimum_rad) > config_.sync_tolerance_rad;
    reference_rad_ = starts_spread
                         ? extension_rad
                         : static_cast<float>(sum_rad / static_cast<double>(count));
    reference_speed_rad_s_ = 0.0f;
    group_target_extension_rad_ = extension_rad;
    active_mask_ = mask;
    active_group_ = group;
    sync_error_rad_ = 0.0f;
    moving_ = true;
    ++lift_generation_;
    return true;
}

bool LiftService::retargetExtension(Group group, float extension_rad) noexcept {
    if (!std::isfinite(extension_rad) ||
        extension_rad < 0.0f || extension_rad > config_.max_extension_rad) {
        return false;
    }
    const std::uint8_t mask = groupMask(group);
    if (mask == 0U) return false;

    IrqGuard guard;
    if (!initialized_ || !moving_ || group != active_group_ || mask != active_mask_) {
        return false;
    }

    const std::uint32_t now_ms = HAL_GetTick();
    for (std::size_t i = 0; i < kLegCount; ++i) {
        if ((mask & (1U << i)) == 0U) continue;
        const MotorFeedback feedback = legs_[i]->feedback();
        if (!feedbackFresh(feedback, now_ms)) return false;
    }

    group_target_extension_rad_ = extension_rad;
    ++lift_generation_;
    return true;
}

bool LiftService::lowerAll() noexcept {
    return setExtension(Group::All, 0.0f);
}

bool LiftService::setDriveTorque(float forward_torque_nm) noexcept {
    return setDriveWheelTorques(forward_torque_nm, forward_torque_nm);
}

bool LiftService::setDriveWheelTorques(float left_forward_torque_nm,
                                       float right_forward_torque_nm) noexcept {
    if (!std::isfinite(left_forward_torque_nm) ||
        !std::isfinite(right_forward_torque_nm)) return false;

    IrqGuard guard;
    if (!initialized_) return false;
    wheel_command_nm_[0] = std::clamp(
        left_forward_torque_nm, -config_.max_wheel_torque_nm, config_.max_wheel_torque_nm);
    wheel_command_nm_[1] = std::clamp(
        right_forward_torque_nm, -config_.max_wheel_torque_nm, config_.max_wheel_torque_nm);
    return true;
}

void LiftService::stop() noexcept {
    IrqGuard guard;
    if (!initialized_) return;

    moving_ = false;
    active_mask_ = 0U;
    reference_speed_rad_s_ = 0.0f;
    sync_error_rad_ = 0.0f;
    wheel_command_nm_.fill(0.0f);
    position_pid_.fill(PidState{});  // 保持位置时清掉外环历史，速度环积分保留以承重。
    for (std::size_t i = 0; i < kLegCount; ++i) {
        leg_target_extension_rad_[i] = measured_extension_rad_[i];
    }
    ++lift_generation_;
}

void LiftService::tick() noexcept {
    std::array<float, kLegCount> leg_targets{};
    float group_target_rad = 0.0f;
    float reference_rad = 0.0f;
    float reference_speed_rad_s = 0.0f;
    std::uint8_t active_mask = 0U;
    bool moving = false;
    std::uint32_t generation = 0U;
    std::array<float, kDriveCount> wheel_command_nm{};

    {
        IrqGuard guard;
        if (!initialized_) return;

        leg_targets = leg_target_extension_rad_;
        group_target_rad = group_target_extension_rad_;
        reference_rad = reference_rad_;
        reference_speed_rad_s = reference_speed_rad_s_;
        active_mask = active_mask_;
        moving = moving_;
        generation = lift_generation_;
        wheel_command_nm = wheel_command_nm_;
    }

    const std::uint32_t now_ms = HAL_GetTick();
    std::array<float, kLegCount> measured_rad{};
    std::array<float, kLegCount> measured_speed_rad_s{};
    std::array<bool, kLegCount> fresh{};

    for (std::size_t i = 0; i < kLegCount; ++i) {
        const MotorFeedback feedback = legs_[i]->feedback();
        fresh[i] = feedbackFresh(feedback, now_ms);
        if (!fresh[i]) continue;

        measured_rad[i] = static_cast<float>(
            static_cast<double>(config_.legs[i].direction) * feedback.multi_turn_rad -
            config_.legs[i].zero_offset_rad);
        measured_speed_rad_s[i] =
            static_cast<float>(config_.legs[i].direction) * feedback.velocity_rad_s;
    }

    bool active_feedback_ok = true;
    if (moving) {
        for (std::size_t i = 0; i < kLegCount; ++i) {
            if ((active_mask & (1U << i)) != 0U && !fresh[i]) {
                active_feedback_ok = false;
                break;
            }
        }
    }

    float sync_error_rad = 0.0f;
    bool sync_error_known = false;
    float next_reference_rad = reference_rad;
    float next_reference_speed_rad_s = moving ? reference_speed_rad_s : 0.0f;
    std::array<float, kLegCount> next_leg_targets = leg_targets;
    bool next_moving = moving;
    std::uint8_t next_active_mask = active_mask;

    if (moving) {
        if (active_feedback_ok) {
            bool first = true;
            float minimum_rad = 0.0f;
            float maximum_rad = 0.0f;
            for (std::size_t i = 0; i < kLegCount; ++i) {
                if ((active_mask & (1U << i)) == 0U) continue;
                if (first) {
                    minimum_rad = measured_rad[i];
                    maximum_rad = measured_rad[i];
                    first = false;
                } else {
                    minimum_rad = std::min(minimum_rad, measured_rad[i]);
                    maximum_rad = std::max(maximum_rad, measured_rad[i]);
                }
            }
            sync_error_rad = maximum_rad - minimum_rad;
            sync_error_known = true;

            if (sync_error_rad <= config_.sync_tolerance_rad) {
                const ProfileStep step = advanceProfile(
                    reference_rad, reference_speed_rad_s, group_target_rad,
                    config_.max_speed_rad_s, config_.max_accel_rad_s2);
                next_reference_rad = step.reference_rad;
                next_reference_speed_rad_s = step.speed_rad_s;
            } else {
                // 腿间差过大时冻结公共参考，但继续用下面的修正目标把腿拉回同一高度。
                next_reference_speed_rad_s = 0.0f;
            }

            bool arrived = next_reference_rad == group_target_rad &&
                           next_reference_speed_rad_s == 0.0f &&
                           sync_error_rad <= config_.sync_tolerance_rad;
            if (arrived) {
                for (std::size_t i = 0; i < kLegCount; ++i) {
                    if ((active_mask & (1U << i)) == 0U) continue;
                    if (std::abs(measured_rad[i] - group_target_rad) >
                            config_.position_tolerance_rad ||
                        std::abs(measured_speed_rad_s[i]) > config_.settle_speed_rad_s) {
                        arrived = false;
                        break;
                    }
                }
            }

            if (arrived) {
                next_reference_rad = group_target_rad;
                next_reference_speed_rad_s = 0.0f;
                for (std::size_t i = 0; i < kLegCount; ++i) {
                    if ((active_mask & (1U << i)) != 0U) {
                        next_leg_targets[i] = group_target_rad;
                    }
                }
                next_moving = false;
                next_active_mask = 0U;
            } else {
                float mean_rad = 0.0f;
                unsigned count = 0U;
                for (std::size_t i = 0; i < kLegCount; ++i) {
                    if ((active_mask & (1U << i)) == 0U) continue;
                    mean_rad += measured_rad[i];
                    ++count;
                }
                if (count > 0U) mean_rad /= static_cast<float>(count);

                for (std::size_t i = 0; i < kLegCount; ++i) {
                    if ((active_mask & (1U << i)) == 0U) continue;
                    const float correction = std::clamp(
                        config_.sync_gain * (mean_rad - measured_rad[i]),
                        -config_.sync_correction_limit_rad,
                        config_.sync_correction_limit_rad);
                    next_leg_targets[i] = std::clamp(
                        next_reference_rad + correction,
                        0.0f, config_.max_extension_rad);
                }
            }
        } else {
            next_reference_speed_rad_s = 0.0f;
        }
    } else {
        next_reference_speed_rad_s = 0.0f;
    }

    std::array<float, kDriveCount> wheel_outputs{};
    for (std::size_t i = 0; i < kDriveCount; ++i) {
        const float wheel_command = std::clamp(
            wheel_command_nm[i], -config_.max_wheel_torque_nm, config_.max_wheel_torque_nm);
        wheel_outputs[i] =
            wheel_command * static_cast<float>(config_.wheel_direction[i]);
    }

    std::array<float, kLegCount> motor_torque_commands{};
    std::array<float, kLegCount> next_speed_target_rad_s{};
    bool committed = false;
    {
        IrqGuard guard;
        if (initialized_ && lift_generation_ == generation) {
            moving_ = next_moving;
            active_mask_ = next_active_mask;
            reference_rad_ = next_reference_rad;
            reference_speed_rad_s_ = next_reference_speed_rad_s;
            leg_target_extension_rad_ = next_leg_targets;
            for (std::size_t i = 0; i < kLegCount; ++i) {
                feedback_valid_[i] = fresh[i];
                if (fresh[i]) measured_extension_rad_[i] = measured_rad[i];
            }
            if (!next_moving) {
                sync_error_rad_ = 0.0f;
            } else if (sync_error_known) {
                sync_error_rad_ = sync_error_rad;
            }
            wheel_torque_nm_ = wheel_outputs;
            speed_feedback_rad_s_ = measured_speed_rad_s;

            motor_torque_commands = last_torque_nm_;
            for (std::size_t i = 0; i < kLegCount; ++i) {
                if (!fresh[i]) {
                    // 反馈缺失时冻结 PID、保持最近一次力矩，避免把积分继续推高。
                    position_pid_[i].has_previous = false;
                    velocity_pid_[i].has_previous = false;
                    continue;
                }

                const PidGains position_gains{
                    config_.legs[i].position_kp,
                    config_.legs[i].position_ki,
                    config_.legs[i].position_kd,
                };
                const float position_error_rad = next_leg_targets[i] - measured_rad[i];
                const float position_ff_rad_s =
                    (next_moving && active_feedback_ok && (next_active_mask & (1U << i)) != 0U)
                        ? next_reference_speed_rad_s
                        : 0.0f;
                const float velocity_target_rad_s = updatePid(
                    position_pid_[i].integral, position_pid_[i].previous_error,
                    position_pid_[i].has_previous, position_gains, position_error_rad,
                    position_ff_rad_s, config_.max_speed_rad_s);
                next_speed_target_rad_s[i] = velocity_target_rad_s;

                const PidGains velocity_gains{
                    config_.legs[i].velocity_kp,
                    config_.legs[i].velocity_ki,
                    config_.legs[i].velocity_kd,
                };
                const float velocity_error_rad_s = velocity_target_rad_s - measured_speed_rad_s[i];
                const float extension_torque_nm = updatePid(
                    velocity_pid_[i].integral, velocity_pid_[i].previous_error,
                    velocity_pid_[i].has_previous, velocity_gains, velocity_error_rad_s,
                    0.0f, config_.max_leg_torque_nm);
                motor_torque_commands[i] = static_cast<float>(config_.legs[i].direction) *
                                           extension_torque_nm;
            }
            last_torque_nm_ = motor_torque_commands;
            speed_target_rad_s_ = next_speed_target_rad_s;
            committed = true;
        }
    }
    if (!committed) return;

    // DM 的 MIT 位置/速度增益都置零，力矩指令由内环速度 PID 的 t_ff 给出。
    for (std::size_t i = 0; i < kLegCount; ++i) {
        (void)legs_[i]->setTorque(motor_torque_commands[i]);
    }
    for (std::size_t i = 0; i < kDriveCount; ++i) {
        (void)wheels_[i]->setTorque(wheel_outputs[i]);
    }
}

LiftService::Status LiftService::status() const noexcept {
    IrqGuard guard;
    Status result{};
    result.initialized = initialized_;
    result.moving = moving_;
    result.active_group = active_group_;
    result.sync_error_rad = sync_error_rad_;
    result.extension_rad = measured_extension_rad_;
    result.target_extension_rad = leg_target_extension_rad_;
    result.speed_target_rad_s = speed_target_rad_s_;
    result.speed_feedback_rad_s = speed_feedback_rad_s_;
    result.feedback_valid = feedback_valid_;
    result.wheel_torque_nm = wheel_torque_nm_;
    return result;
}
