#pragma once

#include <cstddef>
#include <cstdint>

// FDCAN2 上第二台辅助 DM4340：CH9 高挡时按恒定速度逆时针旋转；
// CH9 高挡且 CH8 高挡时目标反向，作为卸弹功能。
namespace spin_config {

inline constexpr std::uint16_t kCommandId = 0x0fU;
inline constexpr std::uint16_t kMasterId = 0x25U;

inline constexpr std::size_t kUnloadChannel = 7U;  // CH8
inline constexpr float kUnloadDeadband = 0.02f;
inline constexpr float kUnloadThreshold = 0.25f;
inline constexpr std::uint32_t kUnloadDebounceMs = 20U;

// 电机正转按逆时针处理；如果实车方向相反，把该符号取反。
inline constexpr float kMotorToCounterClockwiseSign = 1.0f;
// 逆时针坐标系下的目标速度；卸弹时取相反数。
inline constexpr float kTargetSpeedRadS = 1.0f;

// 速度环：目标/反馈为电机转子 rad/s，输出为电机力矩 N·m。
// 初值沿用升降支路已验证过的内环速度 PID 量级。
inline constexpr float kSpeedKp = 1.185274655f;
inline constexpr float kSpeedKi = 30.62676122f;
inline constexpr float kSpeedKd = 0.000416046f;
inline constexpr float kSpeedIntegralLimit = 0.2f;
inline constexpr float kMaxTorqueNm = 6.0f;

inline constexpr float kControlDtS = 0.001f;
inline constexpr std::uint32_t kFeedbackTimeoutMs = 50U;
inline constexpr std::uint32_t kInitRetryMs = 20U;

}  // namespace spin_config
