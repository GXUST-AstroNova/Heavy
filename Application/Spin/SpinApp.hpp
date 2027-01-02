#pragma once

#include <cstdint>

struct RcSnapshot;

// FDCAN2 第二台 DM4340：CH9 高挡且 CH10 解锁时恒速逆时针旋转；
// 此时 CH8 高挡选择反向旋转（卸弹）；其他模式目标速度为零，速度环保持零速。
namespace SpinApp {

struct Status {
    bool initialized{};
    bool ready{};
    bool feedback_valid{};
    bool enabled{};
    bool reverse{};
    std::uint8_t motor_status{};
    float target_speed_rad_s{};
    float feedback_speed_rad_s{};
    float torque_nm{};
};

bool Init() noexcept;
void Tick(const RcSnapshot& snapshot, std::uint32_t now_ms, bool enabled) noexcept;

}  // namespace SpinApp

extern "C" SpinApp::Status g_spin_status;
