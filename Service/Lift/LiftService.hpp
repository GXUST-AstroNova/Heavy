/**
 * @file    LiftService.hpp
 * @brief   四腿同步升降与两轮接近驱动的基础机构服务。
 *
 * @details
 * 本类只提供机构原语：四条腿按给定伸出角同步移动，两台 M3508 输出前进/后退力矩。
 * 登阶先后顺序、接触判断、距离判断、接近轮速度环及其启停联锁由上层业务逻辑负责；
 * 本类只接受前进方向力矩（可左右轮独立）并按安装方向输出。
 *
 * 腿序固定为前左、前右、后左、后右。伸出角零点使用 DM 驱动器保存的电机绝对零位，
 * 再叠加各腿固定的软件零点偏置；单位是 DM 输出轴转角（rad），不在本类中换算成直线高度。
 * 四台电机必须先在实际机械零位用 DM 的“保存位置零点”标定，且零点要保存到驱动器；
 * 本类不再用上电位置做零点。
 *
 * 控制采用软件串级 PID：外环位置 PID 按伸出角误差生成速度目标，内环速度 PID 按
 * 速度误差生成力矩指令，DM 只用 MIT 的力矩前馈（kp=0、kd=0）。本类只写电机目标，不启动总线、
 * 不初始化电机、不发送 CAN。调用方须在 1 kHz 控制节拍中调用 tick()，并在所有控制服务
 * 写完后统一调用 DmMotor::sendAll() 和 DjiMotorGroup::sendAll()。使用前由应用启动
 * FDCAN2、注册电机并以零力矩初始化两台 M3508；本类在 init() 时要求四条腿反馈有效且新鲜。
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

class DmMotor;
class M3508;

class LiftService {
public:
    static constexpr std::size_t kLegCount = 4;
    static constexpr std::size_t kDriveCount = 2;

    // All 驱动四条腿；Front/Rear 只驱动对应一对，另外两条腿保持当前目标。
    enum class Group : std::uint8_t {
        All,
        Front,
        Rear,
    };

    struct LegConfig {
        // +1 表示电机正转角对应伸出角增加；-1 表示反向安装。
        std::int8_t direction{};
        // 外环位置 PID：输出速度目标，Kp 单位 (rad/s)/rad。
        float position_kp{};
        float position_ki{};
        float position_kd{};
        // 内环速度 PID：输出力矩指令，Kp 单位 N·m·s/rad。
        float velocity_kp{};
        float velocity_ki{};
        float velocity_kd{};
        // 固定软件零点偏置（伸出角坐标）。逻辑伸出角 = 方向×电机绝对角 - 偏置；
        // 正值表示目标 0 比电机绝对零点多伸出该角度。
        float zero_offset_rad{};
    };

    struct Config {
        std::array<LegConfig, kLegCount> legs{};
        // +1 表示正力矩推动车辆前进；-1 表示电机反向安装。
        std::array<std::int8_t, kDriveCount> wheel_direction{};

        float max_extension_rad{};          // 允许的最大伸出角
        float max_speed_rad_s{};            // 公共轨迹及外环速度指令的最大速度
        float max_accel_rad_s2{};           // 伸出角轨迹最大加速度
        float sync_tolerance_rad{};         // 停止推进公共轨迹的腿间差门限
        float sync_gain{};                  // 同步修正增益，无量纲
        float sync_correction_limit_rad{};  // 单腿同步目标修正限幅
        float position_tolerance_rad{};     // 到位判定位置容差
        float settle_speed_rad_s{};         // 到位判定低速阈值
        float max_leg_torque_nm{};          // 每条腿内环速度 PID 输出的力矩限幅
        float max_wheel_torque_nm{};        // 前进/后退力矩限幅
    };

    struct Status {
        bool initialized{};
        bool moving{};
        Group active_group{Group::All};
        float sync_error_rad{};  // 当前活动腿的最大高度差；未移动时为 0
        std::array<float, kLegCount> extension_rad{};         // 相对零点的实际伸出角
        std::array<float, kLegCount> target_extension_rad{};  // 各腿当前目标伸出角
        // 速度 PID 的输入：外环输出的速度目标，以及伸出角坐标系下的反馈速度。
        std::array<float, kLegCount> speed_target_rad_s{};
        std::array<float, kLegCount> speed_feedback_rad_s{};
        std::array<bool, kLegCount> feedback_valid{};         // 最近一拍各腿反馈是否新鲜
        // 最近一次写入电机的力矩，已包含各轮安装方向。
        std::array<float, kDriveCount> wheel_torque_nm{};
    };

    LiftService(std::array<DmMotor*, kLegCount> legs,
                std::array<M3508*, kDriveCount> wheels,
                const Config& config) noexcept;
    LiftService(const LiftService&) = delete;
    LiftService& operator=(const LiftService&) = delete;

    // 以 DM 电机自身零点叠加各腿软件偏置为零点，读取四条腿当前逻辑伸出角；以零力矩
    // 方式使能四条腿，并把当前逻辑伸出角作为保持目标；两台接近轮置零力矩并使能。
    // 位置保持/跟踪由 tick() 中的串级 PID 完成。要求四腿反馈全部有效；失败时不留下部分使能。
    // 首次反馈未到达时会发送零力矩查询并返回 false，调用方需在 50 ms 内重试以取得反馈。
    bool init() noexcept;

    // 从当前组内平均伸出角启动一次同步移动。目标单位为 rad，范围为 [0, max_extension_rad]。
    // 移动过程中拒绝新命令；完成后保持目标，由 status().moving 判断是否结束。
    bool setExtension(Group group, float extension_rad) noexcept;

    // 移动过程中更新同一活动组的目标，不重置参考轨迹、同步修正或速度。
    // 活动腿反馈失效、组别不一致或当前未移动时返回 false；空闲时请用 setExtension()。
    bool retargetExtension(Group group, float extension_rad) noexcept;

    // 四条腿一起同步下降到电机绝对零点，等价于 setExtension(Group::All, 0)。
    bool lowerAll() noexcept;

    // 给定车辆前进方向力矩（N·m），同时写给两台 M3508，按安装方向换算并限幅。
    // 本服务不做速度环，也不根据升降位置决定是否允许驱动。
    bool setDriveTorque(float forward_torque_nm) noexcept;
    // 左右接近轮独立的前进方向力矩（N·m）；左 ID5 在前，右 ID6 在后。
    // 用于上层分别做轮速 PID；本服务只负责按 wheel_direction 换算和限幅。
    bool setDriveWheelTorques(float left_forward_torque_nm,
                              float right_forward_torque_nm) noexcept;

    // 停止当前升降移动：四条腿保持最近一次实测位置，接近轮目标清零；不自动失能。
    void stop() noexcept;

    // 以 1 kHz 调用。只更新电机目标，CAN 发送由调用方完成。
    void tick() noexcept;

    [[nodiscard]] Status status() const noexcept;

private:
    struct PidState {
        float integral{};
        float previous_error{};
        bool has_previous{};
    };

    bool configValid() const noexcept;

    std::array<DmMotor*, kLegCount> legs_;
    std::array<M3508*, kDriveCount> wheels_;
    Config config_;

    std::array<float, kLegCount> measured_extension_rad_{};
    std::array<float, kLegCount> leg_target_extension_rad_{};
    std::array<float, kLegCount> speed_target_rad_s_{};
    std::array<float, kLegCount> speed_feedback_rad_s_{};
    std::array<bool, kLegCount> feedback_valid_{};
    std::array<float, kDriveCount> wheel_torque_nm_{};
    std::array<PidState, kLegCount> position_pid_{};
    std::array<PidState, kLegCount> velocity_pid_{};
    std::array<float, kLegCount> last_torque_nm_{};  // 电机坐标系下最近一次力矩指令

    bool initialized_{};
    bool moving_{};
    Group active_group_{Group::All};
    std::uint8_t active_mask_{};  // 位 i 对应腿 i；0 表示当前没有活动腿

    float group_target_extension_rad_{};  // 活动组共同目标
    float reference_rad_{};               // 活动组公共参考位置
    float reference_speed_rad_s_{};       // 公共参考速度
    float sync_error_rad_{};              // 活动组腿间差
    std::array<float, kDriveCount> wheel_command_nm_{};  // 左右轮在车辆前进方向的目标力矩
    std::uint32_t lift_generation_{};     // 用于避免 tick 覆盖并发的升降命令
};
