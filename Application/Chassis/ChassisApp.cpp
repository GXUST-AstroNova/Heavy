#include "ChassisApp.h"

#include "MecanumChassis.hpp"
#include "PowerLimit/PowerLimit.hpp"
#include "SbusApp.hpp"
#include "bmi088.h"
#include "fdcan.h"
#include "main.h"
#include "m3508.hpp"
#include "spi.h"
#include "usart.h"

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace {
// 遥控通道使用 0 基下标：左摇杆平移，右摇杆水平转向。
// 通道对应：CH1(0) 转向，CH2(1) 前进，CH4(3) 横移，CH9(8) 低/高量程，CH10(9) 解锁。
// CH10 归一化值需大于 kArmThreshold 才允许驱动，实测拨杆低位约 240、高位约 1800。
// CH9 只作手动量程开关，不按当前速度自动切换。
constexpr std::size_t kForwardChannel   = 1;
constexpr std::size_t kStrafeChannel    = 3;
constexpr std::size_t kYawChannel       = 0;
constexpr std::size_t kRangeChannel     = 8;
constexpr std::size_t kArmChannel       = 9;

constexpr float kArmThreshold           = 0.25f;
constexpr float kRangeThreshold         = 0.25f;
constexpr float kLowMaxLinearSpeedMps   = 1.0f;
constexpr float kLowMaxYawRateRadS      = 1.5f;
constexpr float kMaxLinearSpeedMps      = 5.0f;
constexpr float kMaxYawRateRadS         = 10.0f;
constexpr float kRangeBlendTauS         = 0.1f;
constexpr float kControlPeriodS         = 0.001f; // TIM7 tick 周期

// BMI088 gyro z：先按车体偏航轴取 Z，符号在装调时确认。
constexpr std::size_t kGyroYawAxis               = 2;
constexpr float kGyroYawSign                     = 1.0f;
constexpr std::uint32_t kImuTimeoutMs            = 50U;
constexpr std::uint32_t kGyroCalibrationTicks    = 500U; // 1 kHz 下约 0.5 s
constexpr float kGyroCalibrationMaxRateRadS      = 0.2f;
constexpr float kGyroBiasTauS                    = 2.0f;
constexpr float kGyroYawFilterTauS               = 0.005f; // 约 30 Hz 一阶低通
constexpr float kStationaryLinearMps             = 0.02f;
constexpr float kStationaryYawRateRadS           = 0.02f;
constexpr std::uint32_t kOdometryFreshMs         = 50U;

struct Device {
    M3508 FrontLeftMotor{&hfdcan1,
                         static_cast<std::uint8_t>(MecanumChassis::WheelId::FL)};
    M3508 FrontRightMotor{&hfdcan1,
                          static_cast<std::uint8_t>(MecanumChassis::WheelId::FR)};
    M3508 BackLeftMotor{&hfdcan1,
                        static_cast<std::uint8_t>(MecanumChassis::WheelId::BL)};
    M3508 BackRightMotor{&hfdcan1,
                         static_cast<std::uint8_t>(MecanumChassis::WheelId::BR)};
    MecanumChassis Chassis{FrontLeftMotor, BackLeftMotor, BackRightMotor,
                           FrontRightMotor, {-1, -1, 1, 1}};
    SbusApp Receiver{&huart5};
    Bmi088 Imu{&hspi2};

    bool ImuReady{};
    bool GyroCalibrated{};
    float GyroBiasRadS{};
    float GyroYawRateRadS{};
    float GyroCalibrationSumRadS{};
    std::uint32_t GyroCalibrationSamples{};
    float RangeBlend{};
};

Device& devices() noexcept {
    static Device Instance;
    return Instance;
}
} // 匿名命名空间

bool ChassisApp::Init() noexcept {
    Device& DeviceInstance = devices();

    bool ok = DeviceInstance.FrontLeftMotor.init();
    ok = DeviceInstance.FrontRightMotor.init() && ok;
    ok = DeviceInstance.BackLeftMotor.init() && ok;
    ok = DeviceInstance.BackRightMotor.init() && ok;
    if (!ok)
        return false;

    DeviceInstance.Receiver.init();
    DeviceInstance.Chassis.init();

    DeviceInstance.ImuReady = DeviceInstance.Imu.init();
    DeviceInstance.GyroCalibrated = false;
    DeviceInstance.GyroBiasRadS = 0.0f;
    DeviceInstance.GyroYawRateRadS = 0.0f;
    DeviceInstance.GyroCalibrationSumRadS = 0.0f;
    DeviceInstance.GyroCalibrationSamples = 0U;
    DeviceInstance.RangeBlend = 0.0f;
    return true;
}

void ChassisApp::Loop() noexcept {
    Device& DeviceInstance = devices();
    if (DeviceInstance.ImuReady)
        (void)DeviceInstance.Imu.process();
    DeviceInstance.Receiver.loop();
}

void ChassisApp::Tick() noexcept {
    Device& DeviceInstance = devices();
    if (DeviceInstance.ImuReady)
        (void)DeviceInstance.Imu.start();

    const std::uint32_t now_ms = HAL_GetTick();
    const RcSnapshot Snapshot = DeviceInstance.Receiver.snapshot();

    const bool arm_usable = Snapshot.usable(kArmChannel, now_ms);
    const bool armed = arm_usable && Snapshot.normalised(kArmChannel) > kArmThreshold;

    // CH9 只手动选择低/高速度量程；量程通道不可用时退回低量程。
    const bool range_usable = Snapshot.usable(kRangeChannel, now_ms);
    const float range_target =
        (range_usable && Snapshot.normalised(kRangeChannel) > kRangeThreshold) ? 1.0f : 0.0f;
    const float range_alpha = 1.0f - std::exp(-kControlPeriodS / kRangeBlendTauS);
    DeviceInstance.RangeBlend += (range_target - DeviceInstance.RangeBlend) * range_alpha;
    const float linear_speed_limit =
        kLowMaxLinearSpeedMps +
        (kMaxLinearSpeedMps - kLowMaxLinearSpeedMps) * DeviceInstance.RangeBlend;
    const float yaw_rate_limit =
        kLowMaxYawRateRadS + (kMaxYawRateRadS - kLowMaxYawRateRadS) * DeviceInstance.RangeBlend;

    float vx_mps    = 0.0f;
    float vy_mps    = 0.0f;
    float wz_rad_s  = 0.0f;
    if (armed) {
        vx_mps      = Snapshot.normalised(kForwardChannel) * linear_speed_limit;
        vy_mps      = -Snapshot.normalised(kStrafeChannel) * linear_speed_limit;
        wz_rad_s    = -Snapshot.normalised(kYawChannel) * yaw_rate_limit;
    }

    // 只有未解锁且里程计确认静止时才做零偏标定，避免把车体运动当成陀螺零偏。
    const MecanumChassis::Odometry ChassisOdometry = DeviceInstance.Chassis.odometry();
    const bool odometry_fresh =
        ChassisOdometry.valid && (now_ms - ChassisOdometry.sample_time_ms) <= kOdometryFreshMs;
    const bool stationary =
        odometry_fresh && std::abs(ChassisOdometry.vx_mps) <= kStationaryLinearMps &&
        std::abs(ChassisOdometry.vy_mps) <= kStationaryLinearMps &&
        std::abs(ChassisOdometry.wz_rad_s) <= kStationaryYawRateRadS;
    const bool can_calibrate = arm_usable && !armed && stationary;

    const bool imu_online = DeviceInstance.ImuReady && DeviceInstance.Imu.online(kImuTimeoutMs);
    if (imu_online) {
        const ImuFeedback ImuSample = DeviceInstance.Imu.feedback();
        const float gyro_yaw_rate = ImuSample.gyro_rad_s[kGyroYawAxis] * kGyroYawSign;

        if (!DeviceInstance.GyroCalibrated) {
            if (can_calibrate &&
                std::abs(gyro_yaw_rate) <= kGyroCalibrationMaxRateRadS) {
                DeviceInstance.GyroCalibrationSumRadS += gyro_yaw_rate;
                ++DeviceInstance.GyroCalibrationSamples;
                if (DeviceInstance.GyroCalibrationSamples >= kGyroCalibrationTicks) {
                    DeviceInstance.GyroBiasRadS =
                        DeviceInstance.GyroCalibrationSumRadS /
                        static_cast<float>(DeviceInstance.GyroCalibrationSamples);
                    DeviceInstance.GyroYawRateRadS =
                        gyro_yaw_rate - DeviceInstance.GyroBiasRadS;
                    DeviceInstance.GyroCalibrated = true;
                }
            } else {
                DeviceInstance.GyroCalibrationSumRadS = 0.0f;
                DeviceInstance.GyroCalibrationSamples = 0U;
            }
        } else {
            if (can_calibrate &&
                std::abs(gyro_yaw_rate) <= kGyroCalibrationMaxRateRadS) {
                const float bias_alpha = kControlPeriodS / kGyroBiasTauS;
                DeviceInstance.GyroBiasRadS +=
                    (gyro_yaw_rate - DeviceInstance.GyroBiasRadS) * bias_alpha;
            }
            const float yaw_alpha =
                1.0f - std::exp(-kControlPeriodS / kGyroYawFilterTauS);
            DeviceInstance.GyroYawRateRadS +=
                ((gyro_yaw_rate - DeviceInstance.GyroBiasRadS) -
                 DeviceInstance.GyroYawRateRadS) * yaw_alpha;
        }
    } else if (!DeviceInstance.GyroCalibrated) {
        DeviceInstance.GyroCalibrationSumRadS = 0.0f;
        DeviceInstance.GyroCalibrationSamples = 0U;
    }

    const bool yaw_feedback_valid = imu_online && DeviceInstance.GyroCalibrated;
    DeviceInstance.Chassis.setYawRateFeedback(DeviceInstance.GyroYawRateRadS,
                                             yaw_feedback_valid);
    (void)DeviceInstance.Chassis.setTarget(vx_mps, vy_mps, wz_rad_s);
    DeviceInstance.Chassis.tick();
    (void)power_limit::Apply(&DeviceInstance.FrontLeftMotor,
                             &DeviceInstance.BackLeftMotor,
                             &DeviceInstance.BackRightMotor,
                             &DeviceInstance.FrontRightMotor, {});
    (void)DjiMotorGroup::sendAll();
}
