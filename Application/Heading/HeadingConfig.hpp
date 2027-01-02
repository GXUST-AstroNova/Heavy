#pragma once

#include <cstddef>
#include <cstdint>

// 另一结构航向角电机的调试参数。电机在 FDCAN2 上，命令 ID 0x0e，反馈 Master ID 0x24。
namespace heading_config {

inline constexpr std::uint16_t kCommandId = 0x0eU;
inline constexpr std::uint16_t kMasterId = 0x24U;

inline constexpr std::size_t kYawChannel = 0U;  // CH1：右摇杆水平
inline constexpr float kStickDeadband = 0.02f;

// 目标航向以顺时针右转为正。DM 正转按逆时针安装处理，所以航向坐标 = -电机角。
// 如果实车右摇杆向右反而左转，把该符号取反。
inline constexpr float kMotorToClockwiseSign = -1.0f;
// 右摇杆右打为正，目标航向顺时针增加。
inline constexpr float kStickToClockwiseSign = 1.0f;

inline constexpr float kMaxSpeedRadS = 1.0f;
// 相对角度 PD：位置误差->力矩，速度误差提供阻尼和目标速度前馈。
inline constexpr float kPositionKp = 150.0f;
inline constexpr float kVelocityKd = 3.0f;
inline constexpr float kMaxTorqueNm = 8.0f;

inline constexpr float kControlDtS = 0.001f;
inline constexpr std::uint32_t kFeedbackTimeoutMs = 50U;
inline constexpr std::uint32_t kInitRetryMs = 20U;

}  // namespace heading_config
