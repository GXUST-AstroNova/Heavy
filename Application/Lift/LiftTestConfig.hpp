#pragma once

#include "LiftService.hpp"

#include <cstddef>
#include <cstdint>
#include <numbers>

// 升降调试专用参数。实机首次运行前按机械和负载情况检查方向、增益与速度。
namespace lift_test_config {

inline constexpr std::uint16_t kFrontLeftCommandId = 0x0bU;
inline constexpr std::uint16_t kFrontLeftFeedbackId = 0x21U;
inline constexpr std::uint16_t kFrontRightCommandId = 0x0dU;
inline constexpr std::uint16_t kFrontRightFeedbackId = 0x23U;
inline constexpr std::uint16_t kRearLeftCommandId = 0x0aU;
inline constexpr std::uint16_t kRearLeftFeedbackId = 0x20U;
inline constexpr std::uint16_t kRearRightCommandId = 0x0cU;
inline constexpr std::uint16_t kRearRightFeedbackId = 0x22U;

inline constexpr std::uint8_t kLeftWheelId = 5U;
inline constexpr std::uint8_t kRightWheelId = 6U;

// 旧的 CH5/CH6 连续高度控制已停用，通道号保留作参考。
inline constexpr std::size_t kCoarseChannel = 4U;  // CH5
inline constexpr std::size_t kFineChannel = 5U;    // CH6
inline constexpr float kKnobDeadband = 0.02f;
inline constexpr float kCoarseSign = 1.0f;
inline constexpr float kFineSign = 1.0f;
// 新的升降状态输入：CH7 前腿位，CH8 后腿位（0 基下标 6/7）。
inline constexpr std::size_t kStateFrontChannel = 6U;  // CH7
inline constexpr std::size_t kStateRearChannel = 7U;   // CH8
inline constexpr float kStateChannelThreshold = 0.25f;
inline constexpr std::uint32_t kStateDebounceMs = 20U;
// 单次状态需要分别动前后两对腿时（例如从任意位置进入 11），第二组等待首组
// 到位或该超时后再发，避免两组目标互相打断。
inline constexpr std::uint32_t kDeferredGroupTimeoutMs = 3000U;

// DM 输出轴每转升起的高度（实测约值）。
inline constexpr float kMmPerOutputTurn = 207.35f;
inline constexpr float kMaxHeightMm = 260.0f;
inline constexpr float kFineTrimMm = 5.0f;
// 实测四腿公共最高点
inline constexpr float kRaisedHeightMm = 240.0f;
inline constexpr float kRadPerMm =
    (2.0f * std::numbers::pi_v<float>) / kMmPerOutputTurn;
inline constexpr float kTargetEpsilonRad = 0.0001f;

constexpr float mmToRad(float height_mm) noexcept {
    return height_mm * kRadPerMm;
}

constexpr float radToMm(float extension_rad) noexcept {
    return extension_rad / kRadPerMm;
}

// 传统串级 PID：外环位置 PID 输出速度目标，内环速度 PID 输出力矩指令，
// DM MIT 仅作为力矩执行（kp=0、kd=0、t_ff=力矩）。
inline constexpr float kLegPositionKp = 1.5f;  // (rad/s)/rad
inline constexpr float kLegPositionKi = 0.25f;
inline constexpr float kLegPositionKd = 0.0f;
inline constexpr float kLegVelocityKp = 1.0f + 0.185274655139509f;   // N·m·s/rad
inline constexpr float kLegVelocityKi = 10.0f + 20.6267612203663f;  // N·m/rad
inline constexpr float kLegVelocityKd = 0.0f + 0.00041604565872381f;
inline constexpr float kMaxLegTorqueNm = 7.5f;  // 每腿软件力矩限幅
inline constexpr float kMaxSpeedRadS = 9.5f;
inline constexpr float kMaxAccelRadS2 = 100.0f;
// 0.05 rad（约 1.65 mm）比实机静态腿间差还小，会把公共参考永久锁死；调试先放宽到约 5 mm。
inline constexpr float kSyncToleranceRad = 0.15f;
inline constexpr float kSyncGain = 0.8f;
inline constexpr float kSyncCorrectionLimitRad = 0.08f;
inline constexpr float kPositionToleranceRad = 0.02f;
inline constexpr float kSettleSpeedRadS = 0.03f;
inline constexpr float kMaxWheelTorqueNm = 0.1f;
// 接近轮速度环：目标线性速度与底盘前进目标相同，按 M3508 轮速换算。
// 这里暂按与底盘 M3508 相同的轮径/减速比；若接近轮机械尺寸不同，改这两个值。
inline constexpr float kApproachWheelRadiusM = 0.075f;
inline constexpr float kApproachWheelGearRatio = 268.0f / 17.0f;
// 速度误差单位为电机转子 rad/s；输出为电机力矩 N·m。
inline constexpr float kApproachWheelSpeedKp = 0.001f;
inline constexpr float kApproachWheelSpeedKi = 0.005f;
inline constexpr float kApproachWheelSpeedKd = 0.0f;
inline constexpr float kApproachWheelSpeedIntegralLimit = 20.0f;
inline constexpr std::uint32_t kApproachWheelFeedbackTimeoutMs = 50U;
// 后两腿固定软件零点偏置：目标 0 时后腿比电机绝对零点再伸出 40 mm。
// 仅改软件零点坐标，不改电机驱动器里保存的零点。
inline constexpr float kRearZeroOffsetRad = mmToRad(40.0f);
// 必须小于 LiftService 的 50 ms 反馈有效期，轮询后的反馈才能在下一次尝试时仍然新鲜。
inline constexpr std::uint32_t kInitRetryMs = 20U;

// 腿序：前左、前右、后左、后右。
// 已确认：0x0a/0x0b（左后/左前）逆时针向上，0x0c/0x0d（右后/右前）顺时针向上。
inline constexpr LiftService::Config kLiftServiceConfig{
    .legs = {{
        {.direction = 1, .position_kp = kLegPositionKp, .position_ki = kLegPositionKi,
         .position_kd = kLegPositionKd, .velocity_kp = kLegVelocityKp,
         .velocity_ki = kLegVelocityKi, .velocity_kd = kLegVelocityKd,
         .zero_offset_rad = 0.0f},   // 前左 0x0b：逆时针向上
        {.direction = -1, .position_kp = kLegPositionKp, .position_ki = kLegPositionKi,
         .position_kd = kLegPositionKd, .velocity_kp = kLegVelocityKp,
         .velocity_ki = kLegVelocityKi, .velocity_kd = kLegVelocityKd,
         .zero_offset_rad = 0.0f},  // 前右 0x0d：顺时针向上
        {.direction = 1, .position_kp = kLegPositionKp, .position_ki = kLegPositionKi,
         .position_kd = kLegPositionKd, .velocity_kp = kLegVelocityKp,
         .velocity_ki = kLegVelocityKi, .velocity_kd = kLegVelocityKd,
         .zero_offset_rad = kRearZeroOffsetRad},   // 后左 0x0a：逆时针向上
        {.direction = -1, .position_kp = kLegPositionKp, .position_ki = kLegPositionKi,
         .position_kd = kLegPositionKd, .velocity_kp = kLegVelocityKp,
         .velocity_ki = kLegVelocityKi, .velocity_kd = kLegVelocityKd,
         .zero_offset_rad = kRearZeroOffsetRad},  // 后右 0x0c：顺时针向上
    }},
    // 实车确认：左 ID5 逆时针、右 ID6 顺时针前进；CH2 正向时接近轮必须向前。
    .wheel_direction = {1, -1},
    .max_extension_rad = mmToRad(kMaxHeightMm),
    .max_speed_rad_s = kMaxSpeedRadS,
    .max_accel_rad_s2 = kMaxAccelRadS2,
    .sync_tolerance_rad = kSyncToleranceRad,
    .sync_gain = kSyncGain,
    .sync_correction_limit_rad = kSyncCorrectionLimitRad,
    .position_tolerance_rad = kPositionToleranceRad,
    .settle_speed_rad_s = kSettleSpeedRadS,
    .max_leg_torque_nm = kMaxLegTorqueNm,
    .max_wheel_torque_nm = kMaxWheelTorqueNm,
};

}  // namespace lift_test_config
