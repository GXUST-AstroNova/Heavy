#pragma once

#include <cstdint>

struct RcSnapshot;

// 与底盘并行运行的升降调试应用。它复用底盘 App 的遥控快照和 1 kHz 节拍，
namespace LiftTestApp {

inline constexpr std::uint32_t kTelemetryMagic = 0x4C465431U;  // "LFT1"
inline constexpr std::uint32_t kTelemetryVersion = 5U;

struct Telemetry {
    std::uint32_t magic;
    std::uint32_t version;
    std::uint32_t sample_count;
    std::uint32_t last_update_ms;

    std::uint8_t initialized;
    std::uint8_t armed;
    std::uint8_t active;
    std::uint8_t feedback_valid_mask;

    // 当前遥控目标，单位 mm；初始化前和停止后的值不参与控制。
    float target_mm;
    float extension_mm[4];          // 前左、前右、后左、后右的实测高度
    float max_extension_mm[4];      // 各腿历史最高实测高度
    float max_common_extension_mm;  // 四腿公共高度的历史最大值
    float sync_error_mm;            // 活动腿最大高度差
    std::uint8_t dm_status[4];      // 各腿最近一次 DM 反馈的 ERR 字段：0 失能、1 使能、>=8 故障
    float speed_target_rad_s[4];    // 速度环目标（外环位置 PID 输出）
    float speed_feedback_rad_s[4];  // 速度环反馈（伸出角坐标系，已乘安装方向）
    std::uint8_t state_code;        // CH7/CH8 解码：0x00 未升起、0x02 升起、0x03 收前腿、0x01 收后腿
    std::uint8_t driving_enabled;   // 当前非未升起且四腿反馈有效、允许接近轮驱动
    float approach_speed_target_rad_s[2];    // 接近轮电机速度目标（前进坐标系）
    float approach_speed_feedback_rad_s[2];  // 接近轮电机速度反馈（前进坐标系）
    float approach_torque_nm[2];             // 速度环输出（车辆前进方向力矩）
};

// 注册四台 DM 和两台 M3508，应用启动时调用一次；不使能升降电机。
bool Init() noexcept;

// 1 kHz 调用，与底盘共用 Snapshot 和 armed 状态。forward_speed_mps 是底盘前进目标速度。
void Tick(const RcSnapshot& snapshot, std::uint32_t now_ms, bool armed,
          float forward_speed_mps) noexcept;

// 当前底盘状态非“未升起”时返回 true：底盘原转向功能应禁用，接近轮可前后驱动。
[[nodiscard]] bool DrivingEnabled() noexcept;

// 底盘 yaw 测试接管时调用：停止升降目标更新并保持当前高度。
void Suspend() noexcept;

}  // namespace LiftTestApp

// 调试器读取：p g_lift_test_telemetry。所有字段由控制节拍更新。
extern "C" LiftTestApp::Telemetry g_lift_test_telemetry;
