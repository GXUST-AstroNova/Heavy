#pragma once

#include <cstdint>

struct RcSnapshot;

// 另一结构的航向角电机（DM4340，FDCAN2）。
// 首次收到反馈时把当前位置记为相对原点；仅在 jog_enabled 为真时由右摇杆水平累加
// 相对目标角，松杆或退出高挡后目标保持，电机继续做位置保持。
namespace HeadingApp {

struct Status {
    bool initialized{};
    bool ready{};
    bool feedback_valid{};
    bool jog_enabled{};
    std::uint8_t motor_status{};
    float stick{};
    float target_heading_rad{};
    float feedback_heading_rad{};
    float target_speed_rad_s{};
    float feedback_speed_rad_s{};
    float torque_nm{};
};

// 注册航向电机。反馈尚未到达时由 Tick 查询，之后自动清故障并使能。
bool Init() noexcept;

// 1 kHz 调用。jog_enabled 仅在 CH9 高挡且 CH10 已解锁时为真。
void Tick(const RcSnapshot& snapshot, std::uint32_t now_ms, bool jog_enabled) noexcept;

}  // namespace HeadingApp

extern "C" HeadingApp::Status g_heading_status;
