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
 * 有意不建模。
 *
 * @note
 * 调用 Init() 前先填写私有物理常量。任一项为 0 或非法时，底盘保持未使能，
 * Tick() 持续下发零力矩。单电机力矩和功率限制不在本类内；请在 Tick() 之后
 * 调用 PowerLimit::Apply，与 OmniChassis 参考实现一致。
 */
#pragma once

#include "motor.hpp"
#include "pid.hpp"

#include <array>
#include <cstdint>

class MecanumChassis {
public:
    enum class Wheel_ID : std::uint8_t {
        FL = 0, ///< 左前
        BL = 1, ///< 左后
        BR = 2, ///< 右后
        FR = 3, ///< 右前
    };

    // 左前、左后、右后、右前。
    // +1 表示电机正转方向与运动学方程中轮速的正方向一致；
    // 四个符号都为 +1 时，正轮速驱动车体向 +x 运动。
    MecanumChassis(Motor& m1, Motor& m2, Motor& m3, Motor& m4,
                   std::array<std::int8_t, 4> motor_signs) noexcept;

    void Init() noexcept;
    void Tick() noexcept; // 以 1 kHz 调用，位于电机组发送命令之前。

    // 右手车体系：+x 向前、+y 向左、+z 向上；偏航逆时针为正。
    bool SetTarget(float vx_mps, float vy_mps, float wz_rad_s) noexcept;
    // 可选的惯量前馈。后三个参数是车体速度分量对时间的导数；
    // 三参数重载将这三个目标加速度置零。
    bool SetTarget(float vx_mps, float vy_mps, float wz_rad_s,
                   float ax_mps2, float ay_mps2, float alpha_rad_s2) noexcept;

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
    PositionalPID vx_pid_{50, 80, 0.0001, 0.02, dt_s_, 100};
    PositionalPID vy_pid_{50, 80, 0.0001, 0.02, dt_s_, 100};
    PositionalPID wz_pid_{30, 60, 0.0001, 0.02, dt_s_, 100};

private:
    [[nodiscard]] static bool parametersValid() noexcept;

    static constexpr float dt_s_ = 0.001f;
    static constexpr std::uint32_t offline_timeout_ms_ = 500;

    // TODO: 待填：实测物理参数。全部为 0 时底盘保持未使能。
    static constexpr float wheel_radius_m_ = 0.0f;
    static constexpr float wheelbase_m_ = 0.0f;          // 前轴到后轴的整车轴距
    static constexpr float track_width_m_ = 0.0f;        // 左右轮中心线的整车轮距
    static constexpr float mass_kg_ = 0.0f;
    static constexpr float yaw_inertia_kg_m2_ = 0.0f;    // 绕质心竖轴
    static constexpr float gear_ratio_ = 0.0f;           // 电机转数 / 车轮转数
    // 自制减速器的机械效率，不是电机电气效率。
    static constexpr float transmission_efficiency_ = 0.0f;

    static_assert(dt_s_ > 0.0f, "dt_s_ 必须为正");
    static_assert(offline_timeout_ms_ > 0U, "offline_timeout_ms_ 必须为正");

    std::array<Motor*, 4> motors_;
    const std::array<std::int8_t, 4> motor_signs_;
    std::array<bool, 4> enabled_{};
    unsigned previous_mask_{};
    // [vx, vy, wz, dvx/dt, dvy/dt, dwz/dt]，车体系。
    std::array<float, 6> target_{};
    Odometry odometry_{};
};
