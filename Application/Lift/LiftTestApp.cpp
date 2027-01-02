#include "LiftTestApp.hpp"

#include "LiftService.hpp"
#include "LiftTestConfig.hpp"
#include "RcSnapshot.h"
#include "dm_models.hpp"
#include "fdcan.h"
#include "main.h"
#include "m3508.hpp"
#include "pid.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

extern "C" {
LiftTestApp::Telemetry g_lift_test_telemetry;
}

namespace {
struct Device {
    Dm4340 FrontLeftMotor{&hfdcan2,
                          lift_test_config::kFrontLeftCommandId,
                          lift_test_config::kFrontLeftFeedbackId};
    Dm4340 FrontRightMotor{&hfdcan2,
                           lift_test_config::kFrontRightCommandId,
                           lift_test_config::kFrontRightFeedbackId};
    Dm4340 RearLeftMotor{&hfdcan2,
                         lift_test_config::kRearLeftCommandId,
                         lift_test_config::kRearLeftFeedbackId};
    Dm4340 RearRightMotor{&hfdcan2,
                          lift_test_config::kRearRightCommandId,
                          lift_test_config::kRearRightFeedbackId};

    M3508 LeftWheel{&hfdcan1, lift_test_config::kLeftWheelId};
    M3508 RightWheel{&hfdcan1, lift_test_config::kRightWheelId};

    LiftService Lift{{&FrontLeftMotor, &FrontRightMotor, &RearLeftMotor, &RearRightMotor},
                     {&LeftWheel, &RightWheel},
                     lift_test_config::kLiftServiceConfig};

    bool service_ready{};
    bool active{};
    bool target_valid{};
    bool last_armed{};
    float requested_target_rad{};
    float target_rad{};
    std::uint32_t last_init_attempt_ms{};

    // CH7/CH8 升降状态输入及消抖后的两位状态码。
    std::uint8_t raw_state_code{};
    std::uint8_t channel_state_code{};
    std::uint8_t state_code{};
    std::uint32_t raw_state_change_ms{};
    // CH7/CH8 消抖完成前不切状态、不下发目标。
    bool state_input_ready{};
    // 已下发的目标状态（不是实测位置）；状态可自由切换，按前后两对的差值补目标。
    bool applied_valid{};
    bool applied_front_raised{};
    bool applied_rear_raised{};
    // 11 从任意初态进入等场景一次需要分别移动前后两对腿：先发一组，第二组等待或超时再发。
    bool deferred_active{};
    std::uint8_t deferred_group{};  // 1 Front, 2 Rear
    std::uint8_t deferred_state{};
    float deferred_target_rad{};
    std::uint32_t deferred_since_ms{};

    // 接近轮轮速 PID。目标/反馈都在前进坐标系，单位为电机转子 rad/s；
    // 输出是前进方向力矩，由 LiftService::setDriveWheelTorques 换到电机方向。
    PositionalPID ApproachLeftPid{lift_test_config::kApproachWheelSpeedKp,
                                  lift_test_config::kApproachWheelSpeedKi,
                                  lift_test_config::kApproachWheelSpeedKd,
                                  lift_test_config::kApproachWheelSpeedIntegralLimit,
                                  0.001f, lift_test_config::kMaxWheelTorqueNm};
    PositionalPID ApproachRightPid{lift_test_config::kApproachWheelSpeedKp,
                                   lift_test_config::kApproachWheelSpeedKi,
                                   lift_test_config::kApproachWheelSpeedKd,
                                   lift_test_config::kApproachWheelSpeedIntegralLimit,
                                   0.001f, lift_test_config::kMaxWheelTorqueNm};
    float approach_target_rad_s[2]{};
    float approach_feedback_rad_s[2]{};
    float approach_torque_nm[2]{};
};

constexpr std::uint8_t kLiftStateNotRaised = 0x00U;       // 00
constexpr std::uint8_t kLiftStateRaised = 0x02U;          // 10
constexpr std::uint8_t kLiftStateFrontRetracted = 0x03U;  // 11
constexpr std::uint8_t kLiftStateRearRetracted = 0x01U;   // 01

// 状态表：
// 00 未升起    : 前0、后0
// 10 升起      : 前196、后196
// 11 收前腿    : 前0、后196
// 01 收后腿    : 前0、后0（前腿在 11 已收）
bool frontRaisedForState(std::uint8_t state) noexcept {
    return state == kLiftStateRaised;
}

bool rearRaisedForState(std::uint8_t state) noexcept {
    return state == kLiftStateRaised || state == kLiftStateFrontRetracted;
}

Device& devices() noexcept {
    static Device Instance;
    return Instance;
}

void resetApproachWheels(Device& device) noexcept {
    device.ApproachLeftPid.Reset();
    device.ApproachRightPid.Reset();
    device.approach_target_rad_s[0] = 0.0f;
    device.approach_target_rad_s[1] = 0.0f;
    device.approach_feedback_rad_s[0] = 0.0f;
    device.approach_feedback_rad_s[1] = 0.0f;
    device.approach_torque_nm[0] = 0.0f;
    device.approach_torque_nm[1] = 0.0f;
    (void)device.Lift.setDriveWheelTorques(0.0f, 0.0f);
}

// 任意非未升起状态都启用接近轮速度环；目标线性速度取底盘前进目标。
void updateApproachWheels(Device& device, std::uint32_t now_ms,
                          float forward_speed_mps) noexcept {
    const bool active = device.state_input_ready &&
                        device.state_code != kLiftStateNotRaised;
    const M3508Feedback left = device.LeftWheel.feedback();
    const M3508Feedback right = device.RightWheel.feedback();
    const bool feedback_fresh =
        left.valid && right.valid &&
        std::isfinite(left.velocity_rad_s) && std::isfinite(right.velocity_rad_s) &&
        (now_ms - left.last_rx_ms) <= lift_test_config::kApproachWheelFeedbackTimeoutMs &&
        (now_ms - right.last_rx_ms) <= lift_test_config::kApproachWheelFeedbackTimeoutMs;
    if (!active || !feedback_fresh) {
        resetApproachWheels(device);
        return;
    }

    const float target_rad_s =
        std::isfinite(forward_speed_mps)
            ? forward_speed_mps / lift_test_config::kApproachWheelRadiusM *
                  lift_test_config::kApproachWheelGearRatio
            : 0.0f;
    const auto& direction = lift_test_config::kLiftServiceConfig.wheel_direction;
    const float left_feedback_rad_s =
        left.velocity_rad_s * static_cast<float>(direction[0]);
    const float right_feedback_rad_s =
        right.velocity_rad_s * static_cast<float>(direction[1]);
    const float left_torque_nm =
        device.ApproachLeftPid.Calculate(target_rad_s, left_feedback_rad_s);
    const float right_torque_nm =
        device.ApproachRightPid.Calculate(target_rad_s, right_feedback_rad_s);

    (void)device.Lift.setDriveWheelTorques(left_torque_nm, right_torque_nm);
    device.approach_target_rad_s[0] = target_rad_s;
    device.approach_target_rad_s[1] = target_rad_s;
    device.approach_feedback_rad_s[0] = left_feedback_rad_s;
    device.approach_feedback_rad_s[1] = right_feedback_rad_s;
    device.approach_torque_nm[0] = left_torque_nm;
    device.approach_torque_nm[1] = right_torque_nm;
}

// 下发一个组目标。group_code: 0=All, 1=Front, 2=Rear。
// 先 stop() 释放当前活动组；不等待上一段动作到位，避免到位判据卡住切换。
bool commandGroup(Device& device, std::uint8_t group_code, float target_rad) noexcept {
    LiftService::Group group = LiftService::Group::All;
    if (group_code == 1U) {
        group = LiftService::Group::Front;
    } else if (group_code == 2U) {
        group = LiftService::Group::Rear;
    }

    device.Lift.stop();
    if (!device.Lift.setExtension(group, target_rad)) {
        device.target_valid = false;
        return false;
    }
    device.target_valid = true;
    device.target_rad = target_rad;
    return true;
}

// 旧的 CH5/CH6 连续高度控制已停用，由 CH7/CH8 升降状态机替代。
/*
float mapHeightTarget(const RcSnapshot& snapshot) noexcept {
    const float coarse =
        (std::clamp(snapshot.normalised(lift_test_config::kCoarseChannel,
                                        lift_test_config::kKnobDeadband) *
                        lift_test_config::kCoarseSign,
                    -1.0f, 1.0f) +
         1.0f) *
        0.5f * lift_test_config::kMaxHeightMm;
    const float fine =
        std::clamp(snapshot.normalised(lift_test_config::kFineChannel,
                                       lift_test_config::kKnobDeadband) *
                       lift_test_config::kFineSign,
                   -1.0f, 1.0f) *
        lift_test_config::kFineTrimMm;
    return std::clamp(coarse + fine, 0.0f, lift_test_config::kMaxHeightMm);
}
*/

void publishTelemetry(Device& device, std::uint32_t now_ms, bool armed) noexcept {
    const LiftService::Status Status = device.Lift.status();
    auto& Telemetry = g_lift_test_telemetry;

    Telemetry.initialized = device.service_ready ? 1U : 0U;
    Telemetry.armed = armed ? 1U : 0U;
    Telemetry.active = device.active ? 1U : 0U;
    Telemetry.target_mm = lift_test_config::radToMm(device.requested_target_rad);
    Telemetry.sync_error_mm = lift_test_config::radToMm(Status.sync_error_rad);
    Telemetry.feedback_valid_mask = 0U;
    Telemetry.dm_status[0] = device.FrontLeftMotor.lastStatus();
    Telemetry.dm_status[1] = device.FrontRightMotor.lastStatus();
    Telemetry.dm_status[2] = device.RearLeftMotor.lastStatus();
    Telemetry.dm_status[3] = device.RearRightMotor.lastStatus();
    Telemetry.state_code = device.state_code;
    Telemetry.driving_enabled = (device.active && device.state_code != kLiftStateNotRaised) ? 1U : 0U;
    for (std::size_t i = 0U; i < 2U; ++i) {
        Telemetry.approach_speed_target_rad_s[i] = device.approach_target_rad_s[i];
        Telemetry.approach_speed_feedback_rad_s[i] = device.approach_feedback_rad_s[i];
        Telemetry.approach_torque_nm[i] = device.approach_torque_nm[i];
    }

    for (std::size_t i = 0; i < LiftService::kLegCount; ++i) {
        Telemetry.speed_target_rad_s[i] = Status.speed_target_rad_s[i];
        Telemetry.speed_feedback_rad_s[i] = Status.speed_feedback_rad_s[i];
    }

    bool all_feedback_valid = device.service_ready;
    float minimum_mm = 0.0f;
    for (std::size_t i = 0; i < LiftService::kLegCount; ++i) {
        const float height_mm = lift_test_config::radToMm(Status.extension_rad[i]);
        Telemetry.extension_mm[i] = height_mm;
        if (Status.feedback_valid[i]) {
            Telemetry.feedback_valid_mask |= static_cast<std::uint8_t>(1U << i);
            Telemetry.max_extension_mm[i] =
                std::max(Telemetry.max_extension_mm[i], height_mm);
        } else {
            all_feedback_valid = false;
        }
        if (i == 0U || height_mm < minimum_mm) minimum_mm = height_mm;
    }
    if (all_feedback_valid) {
        Telemetry.max_common_extension_mm =
            std::max(Telemetry.max_common_extension_mm, minimum_mm);
    }

    ++Telemetry.sample_count;
    Telemetry.last_update_ms = now_ms;
}

void resetTelemetry() noexcept {
    g_lift_test_telemetry = {};
    g_lift_test_telemetry.magic = LiftTestApp::kTelemetryMagic;
    g_lift_test_telemetry.version = LiftTestApp::kTelemetryVersion;
}
}  // 匿名命名空间

bool LiftTestApp::Init() noexcept {
    Device& DeviceInstance = devices();

    bool ok = DeviceInstance.FrontLeftMotor.init();
    ok = DeviceInstance.FrontRightMotor.init() && ok;
    ok = DeviceInstance.RearLeftMotor.init() && ok;
    ok = DeviceInstance.RearRightMotor.init() && ok;
    ok = DeviceInstance.LeftWheel.init() && ok;
    ok = DeviceInstance.RightWheel.init() && ok;
    if (!ok) return false;

    DeviceInstance.service_ready = false;
    DeviceInstance.active = false;
    DeviceInstance.target_valid = false;
    DeviceInstance.last_armed = false;
    DeviceInstance.requested_target_rad = 0.0f;
    DeviceInstance.target_rad = 0.0f;
    DeviceInstance.last_init_attempt_ms = 0U;
    DeviceInstance.raw_state_code = 0U;
    DeviceInstance.channel_state_code = 0U;
    DeviceInstance.state_code = 0U;
    DeviceInstance.raw_state_change_ms = 0U;
    DeviceInstance.state_input_ready = false;
    DeviceInstance.applied_valid = false;
    DeviceInstance.applied_front_raised = false;
    DeviceInstance.applied_rear_raised = false;
    DeviceInstance.deferred_active = false;
    DeviceInstance.deferred_group = 0U;
    DeviceInstance.deferred_state = 0U;
    DeviceInstance.deferred_target_rad = 0.0f;
    DeviceInstance.deferred_since_ms = 0U;
    resetApproachWheels(DeviceInstance);

    resetTelemetry();
    return true;
}

void LiftTestApp::Tick(const RcSnapshot& snapshot, std::uint32_t now_ms, bool armed,
                       float forward_speed_mps) noexcept {
    Device& DeviceInstance = devices();

    if (!DeviceInstance.service_ready) {
        if ((now_ms - DeviceInstance.last_init_attempt_ms) >=
            lift_test_config::kInitRetryMs) {
            DeviceInstance.last_init_attempt_ms = now_ms;
            if (DeviceInstance.Lift.init()) {
                DeviceInstance.service_ready = true;
                DeviceInstance.active = false;
                DeviceInstance.target_valid = false;
                DeviceInstance.requested_target_rad = 0.0f;
                DeviceInstance.target_rad = 0.0f;
                DeviceInstance.state_input_ready = false;
                DeviceInstance.applied_valid = false;
                DeviceInstance.applied_front_raised = false;
                DeviceInstance.applied_rear_raised = false;
                DeviceInstance.deferred_active = false;
                DeviceInstance.deferred_group = 0U;
                DeviceInstance.deferred_state = 0U;
                DeviceInstance.deferred_target_rad = 0.0f;
                DeviceInstance.deferred_since_ms = 0U;
                DeviceInstance.raw_state_code = 0U;
                DeviceInstance.channel_state_code = 0U;
                DeviceInstance.state_code = 0U;
                DeviceInstance.raw_state_change_ms = 0U;
                resetApproachWheels(DeviceInstance);
                g_lift_test_telemetry.max_common_extension_mm = 0.0f;
                for (float& maximum_mm : g_lift_test_telemetry.max_extension_mm) {
                    maximum_mm = 0.0f;
                }
            }
        }
        if (!DeviceInstance.service_ready) {
            DeviceInstance.active = false;
            DeviceInstance.last_armed = armed;
            publishTelemetry(DeviceInstance, now_ms, armed);
            return;
        }
    }

    const LiftService::Status BeforeTick = DeviceInstance.Lift.status();
    bool all_feedback_valid = true;
    for (const bool valid : BeforeTick.feedback_valid) {
        all_feedback_valid = all_feedback_valid && valid;
    }

    const bool state_channels_usable =
        snapshot.usable(lift_test_config::kStateFrontChannel, now_ms) &&
        snapshot.usable(lift_test_config::kStateRearChannel, now_ms);
    if (state_channels_usable) {
        const bool front_high =
            snapshot.normalised(lift_test_config::kStateFrontChannel,
                                lift_test_config::kKnobDeadband) >
            lift_test_config::kStateChannelThreshold;
        const bool rear_high =
            snapshot.normalised(lift_test_config::kStateRearChannel,
                                lift_test_config::kKnobDeadband) >
            lift_test_config::kStateChannelThreshold;
        const std::uint8_t code = static_cast<std::uint8_t>(
            (front_high ? 0x02U : 0x00U) | (rear_high ? 0x01U : 0x00U));
        if (code != DeviceInstance.raw_state_code) {
            DeviceInstance.raw_state_code = code;
            DeviceInstance.raw_state_change_ms = now_ms;
        } else if ((now_ms - DeviceInstance.raw_state_change_ms) >=
                   lift_test_config::kStateDebounceMs) {
            DeviceInstance.channel_state_code = code;
            DeviceInstance.state_input_ready = true;
        }
    }

    const float raised_rad = lift_test_config::mmToRad(lift_test_config::kRaisedHeightMm);
    if (DeviceInstance.state_input_ready) {
        // CH7/CH8 两位组合直接对应状态，可自由切换（楼梯上下方向由操作顺序决定）。
        DeviceInstance.state_code = DeviceInstance.channel_state_code;
    }

    const bool should_follow = armed && state_channels_usable && all_feedback_valid;
    if (!should_follow) {
        if (DeviceInstance.active || BeforeTick.moving) {
            DeviceInstance.Lift.stop();
        }
        DeviceInstance.active = false;
        DeviceInstance.target_valid = false;
        DeviceInstance.applied_valid = false;
        DeviceInstance.deferred_active = false;
        resetApproachWheels(DeviceInstance);
    } else {
        DeviceInstance.active = true;

        if (DeviceInstance.state_input_ready) {
            const bool desired_front = frontRaisedForState(DeviceInstance.state_code);
            const bool desired_rear = rearRaisedForState(DeviceInstance.state_code);

            if (!DeviceInstance.applied_valid) {
                // 重新解锁/反馈恢复后强制按当前状态目标再下发一次。
                DeviceInstance.applied_front_raised = !desired_front;
                DeviceInstance.applied_rear_raised = !desired_rear;
                DeviceInstance.applied_valid = true;
            }

            bool deferred_waiting = false;
            if (DeviceInstance.deferred_active) {
                if (DeviceInstance.deferred_state != DeviceInstance.state_code) {
                    DeviceInstance.deferred_active = false;
                } else {
                    const bool deferred_ready =
                        !BeforeTick.moving ||
                        (now_ms - DeviceInstance.deferred_since_ms) >=
                            lift_test_config::kDeferredGroupTimeoutMs;
                    if (deferred_ready) {
                        if (commandGroup(DeviceInstance, DeviceInstance.deferred_group,
                                         DeviceInstance.deferred_target_rad)) {
                            if (DeviceInstance.deferred_group == 1U) {
                                DeviceInstance.applied_front_raised = desired_front;
                            } else {
                                DeviceInstance.applied_rear_raised = desired_rear;
                            }
                            DeviceInstance.deferred_active = false;
                        } else {
                            deferred_waiting = true;
                        }
                    } else {
                        deferred_waiting = true;
                    }
                }
            }

            if (!deferred_waiting) {
                const bool front_needs =
                    desired_front != DeviceInstance.applied_front_raised;
                const bool rear_needs =
                    desired_rear != DeviceInstance.applied_rear_raised;

                if (front_needs && rear_needs) {
                    if (desired_front == desired_rear) {
                        if (commandGroup(DeviceInstance, 0U,
                                         desired_front ? raised_rad : 0.0f)) {
                            DeviceInstance.applied_front_raised = desired_front;
                            DeviceInstance.applied_rear_raised = desired_rear;
                        }
                    } else if (commandGroup(DeviceInstance, 1U,
                                            desired_front ? raised_rad : 0.0f)) {
                        // 11 在前后两对目标都需改变时，先动前腿，再在首组到位或超时后
                        // 动后腿。
                        DeviceInstance.applied_front_raised = desired_front;
                        DeviceInstance.deferred_active = true;
                        DeviceInstance.deferred_group = 2U;
                        DeviceInstance.deferred_state = DeviceInstance.state_code;
                        DeviceInstance.deferred_target_rad =
                            desired_rear ? raised_rad : 0.0f;
                        DeviceInstance.deferred_since_ms = now_ms;
                    }
                } else if (front_needs) {
                    if (commandGroup(DeviceInstance, 1U,
                                     desired_front ? raised_rad : 0.0f)) {
                        DeviceInstance.applied_front_raised = desired_front;
                    }
                } else if (rear_needs) {
                    if (commandGroup(DeviceInstance, 2U,
                                     desired_rear ? raised_rad : 0.0f)) {
                        DeviceInstance.applied_rear_raised = desired_rear;
                    }
                }
            }

        }
        updateApproachWheels(DeviceInstance, now_ms, forward_speed_mps);
    }

    const bool state_raised = DeviceInstance.state_code == kLiftStateRaised ||
                              DeviceInstance.state_code == kLiftStateFrontRetracted;
    DeviceInstance.requested_target_rad = state_raised ? raised_rad : 0.0f;

    DeviceInstance.Lift.tick();
    DeviceInstance.last_armed = armed;
    publishTelemetry(DeviceInstance, now_ms, armed);
}

void LiftTestApp::Suspend() noexcept {
    Device& DeviceInstance = devices();
    if (!DeviceInstance.service_ready) return;

    const LiftService::Status Status = DeviceInstance.Lift.status();
    if (DeviceInstance.active || Status.moving) {
        DeviceInstance.Lift.stop();
    }
    DeviceInstance.active = false;
    DeviceInstance.target_valid = false;
    DeviceInstance.applied_valid = false;
    DeviceInstance.deferred_active = false;
    resetApproachWheels(DeviceInstance);
    DeviceInstance.Lift.tick();
    publishTelemetry(DeviceInstance, HAL_GetTick(), DeviceInstance.last_armed);
}

bool LiftTestApp::DrivingEnabled() noexcept {
    return devices().state_code != kLiftStateNotRaised;
}
