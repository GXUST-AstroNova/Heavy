/**
 * @file    MecanumChassis.hpp
 * @brief   麦轮底盘速度控制与车体级惯量前馈。
 *
 * @author  kZ_Yi
 * @date    2026-12-24
 *
 * @details
 * 轮序为左前、左后、右后、右前，与 PowerLimit::Apply 一致。车体系为
 * +x 向前、+y 向左、+z 向上，偏航逆时针为正。运动学按标准 X 型滚子布置。
 * 逆动力学前馈只包含平移质量和偏航转动惯量；轮毂、转子惯量和轮端阻尼
 * 有意不建模。升起工况可切换为四轮独立轮速 PID（见 setPerWheelSpeedControl）。
 *
 * @note
 * 调用 init() 前先填写私有物理常量。轮径、轴距、轮距、质量、减速比和传动
 * 效率必须为正；偏航转动惯量可以为 0，此时禁用偏航角加速度前馈。必要参数
 * 为 0 或非法时，底盘保持未使能，tick() 持续下发零力矩。单电机力矩和功率
 * 限制不在本类内；请在 tick() 之后调用 PowerLimit::Apply，与 OmniChassis
 * 参考实现一致。
 */
#pragma once

#include "motor.hpp"
#include "pid.hpp"

#include <array>
#include <cstdint>

class MecanumChassis {
public:
    enum class WheelId : std::uint8_t {
        FL = 1, ///< 左前
        BL = 4, ///< 左后
        BR = 3, ///< 右后
        FR = 2, ///< 右前
    };

    // 左前、左后、右后、右前。
    // +1 表示电机正转方向与运动学方程中轮速的正方向一致；
    // 四个符号都为 +1 时，正轮速驱动车体向 +x 运动。
    MecanumChassis(Motor& m1, Motor& m2, Motor& m3, Motor& m4,
                   std::array<std::int8_t, 4> motor_signs) noexcept;

    void init() noexcept;
    void tick() noexcept; // 以 1 kHz 调用，位于电机组发送命令之前。

    // 右手车体系：+x 向前、+y 向左、+z 向上；偏航逆时针为正。
    bool setTarget(float vx_mps, float vy_mps, float wz_rad_s) noexcept;
    // 可选的惯量前馈。后三个参数是车体速度分量对时间的导数；
    // 三参数重载将这三个目标加速度置零。偏航惯量为 0 时，偏航角加速度前馈
    // 按 0 处理。
    bool setTarget(float vx_mps, float vy_mps, float wz_rad_s,
                   float ax_mps2, float ay_mps2, float alpha_rad_s2) noexcept;
    // 可选的外部偏航角速度反馈（例如 BMI088 的 gyro z）。valid=false 时回退到
    // 轮速解算的 yaw rate；该反馈只替换 yaw 速度环的测量值，不改变 Odometry。
    void setYawRateFeedback(float wz_rad_s, bool valid) noexcept;

    // 测试/开环用：绕过速度环和功率限制，直接下发纯 yaw 力矩。
    // 不更新 Odometry；调用者负责在之后调用 DjiMotorGroup::sendAll()。
    bool applyOpenLoopYawTorque(float yaw_torque_nm) noexcept;
    // 升起工况：关闭车体 Vx/Vy/Wz 抽象速度环和惯量前馈，改为四个轮子各自
    // 的轮速 PID（目标为轮缘线速度 m/s，输出为轮缘驱动力 N）。
    // 进入/退出或反馈轮集合变化时清对应 PID；不改变 Odometry 和发送点。
    void setPerWheelSpeedControl(bool enabled) noexcept;
    // 测试接管/释放时清空目标、PID 积分和外部 yaw 反馈。
    void resetController() noexcept;

    struct Odometry {
        float vx_mps{};                 // +x 向前
        float vy_mps{};                 // +y 向左
        float wz_rad_s{};               // +z 向上，逆时针为正
        bool valid{};                   // 至少三个轮子反馈新鲜且参与解算
        std::uint32_t sample_time_ms{}; // 本拍 HAL_GetTick()
        // 参与解算的轮子中最陈旧的反馈年龄，单位 ms；无效时为 0。
        std::uint32_t oldest_rx_age_ms{};
    };
    [[nodiscard]] Odometry odometry() const noexcept;

    // 车体速度环 PID。输出为广义力：N 和 N·m。
    // 初值沿用 OmniChassis 参考实现，物理常量填好后必须针对本车重新调参。
    PositionalPID VxPid_{50, 80, 0.0001, 0.02, kDtS, 100};
    PositionalPID VyPid_{50, 80, 0.0001, 0.02, kDtS, 100};
    PositionalPID WzPid_{30, 60, 0.0001, 0.1, kDtS, 100};
    // 升起工况四轮独立速度环。输入是轮缘线速度 m/s，输出是轮缘驱动力 N；
    // 初值沿用底盘速度环的量纲，需按实车分别整定。
    PositionalPID WheelFLPid_{50, 80, 0.0001, 0.02, kDtS, 100};
    PositionalPID WheelBLPid_{50, 80, 0.0001, 0.02, kDtS, 100};
    PositionalPID WheelBRPid_{50, 80, 0.0001, 0.02, kDtS, 100};
    PositionalPID WheelFRPid_{50, 80, 0.0001, 0.02, kDtS, 100};

private:
    [[nodiscard]] static bool parametersValid() noexcept;
    void resetBodyPids() noexcept;
    void resetWheelPids() noexcept;
    void resetWheelPid(unsigned index) noexcept;

    static constexpr float kDtS = 0.001f;
    static constexpr std::uint32_t kOfflineTimeoutMs = 500;

    // 物理参数。kYawInertiaKgM2 为 0 时禁用偏航角加速度前馈。
    static constexpr float kWheelRadiusM                = 0.075f;
    static constexpr float kWheelbaseM                  = 0.351f;             // 前轴到后轴的整车轴距（轮轴距）
    static constexpr float kTrackWidthM                 = 0.465f;             // 左右轮中心线的整车轮距（轮间距）
    static constexpr float kMassKg                      = 35.0f;
    static constexpr float kYawInertiaKgM2              = 0.0f;               // 绕质心竖轴；0 = 暂不启用偏航加速度前馈
    static constexpr float kGearRatio                   = 268.0f / 17.0f;     // 电机转数 / 车轮转数
    static constexpr float kTransmissionEfficiency      = 0.95f;              // 减速器的机械效率(估算)

    static_assert(kDtS > 0.0f, "kDtS 必须为正");
    static_assert(kOfflineTimeoutMs > 0U, "kOfflineTimeoutMs 必须为正");

    std::array<Motor*, 4> motors_;
    const std::array<std::int8_t, 4> motor_signs_;
    std::array<bool, 4> enabled_{};
    unsigned previous_mask_{};
    // [vx, vy, wz, dvx/dt, dvy/dt, dwz/dt]，车体系。
    std::array<float, 6> target_{};
    float external_yaw_rate_rad_s_{};
    bool external_yaw_rate_valid_{};
    bool per_wheel_speed_{};
    Odometry Odometry_{};
};
