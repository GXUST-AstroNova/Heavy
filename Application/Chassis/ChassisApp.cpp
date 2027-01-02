#include "ChassisApp.h"

#include "MecanumChassis.hpp"
#include "PowerLimit/PowerLimit.hpp"
#include "SbusApp.hpp"
#include "ChassisYawInertiaTest.hpp"
#include "HeadingApp.hpp"
#include "LiftTestApp.hpp"
#include "SpinApp.hpp"
#include "RcLink.hpp"
#include "bmi088.h"
#include "dm_motor.hpp"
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
// 通道对应：CH1(0) 转向，CH2(1) 前进，CH4(3) 横移，CH8(7) 高挡下的反转卸弹，
// CH10(9) 解锁。
// CH10 归一化值需大于 kArmThreshold 才允许驱动，实测拨杆低位约 240、高位约 1800。
constexpr std::size_t kForwardChannel   = 1;
constexpr std::size_t kStrafeChannel    = 3;
constexpr std::size_t kYawChannel       = 0;
constexpr std::size_t kModeChannel      = 8;  // CH9：低=本车底盘，中=转发，高=转发+航向点动+恒速旋转
constexpr std::size_t kArmChannel       = 9;

constexpr float kArmThreshold           = 0.25f;
constexpr float kModeThreshold          = 0.25f;
constexpr float kModeDeadband           = 0.02f;
constexpr std::uint32_t kModeDebounceMs = 20U;
constexpr float kMaxLinearSpeedMps      = 5.0f;
constexpr float kMaxYawRateRadS         = 10.0f;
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
constexpr std::uint32_t kTestMotorTimeoutMs      = 50U;

enum class ControlMode : std::uint8_t {
    Unknown,
    Low,
    Mid,
    High,
};
// 模式注释：Low 本车控制；Mid 转发；High 转发并允许航向点动和恒速旋转电机，
// 其中 CH8 高挡选择旋转电机反向（卸弹）。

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
    RcLink RcForward{hfdcan3};

    ControlMode RawMode{ControlMode::Unknown};
    ControlMode Mode{ControlMode::Unknown};
    std::uint32_t ModeChangeMs{};
    bool ImuReady{};
    bool GyroCalibrated{};
    float GyroBiasRadS{};
    float GyroYawRateRadS{};
    float GyroCalibrationSumRadS{};
    std::uint32_t GyroCalibrationSamples{};
    bool TestTakeover{};
};

Device& devices() noexcept {
    static Device Instance;
    return Instance;
}

ControlMode readControlMode(const RcSnapshot& snapshot, std::uint32_t now_ms) noexcept {
    if (!snapshot.usable(kModeChannel, now_ms)) return ControlMode::Unknown;
    const float value = snapshot.normalised(kModeChannel, kModeDeadband);
    if (value < -kModeThreshold) return ControlMode::Low;
    if (value > kModeThreshold) return ControlMode::High;
    return ControlMode::Mid;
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
    DeviceInstance.TestTakeover = false;
    DeviceInstance.RawMode = ControlMode::Unknown;
    DeviceInstance.Mode = ControlMode::Unknown;
    DeviceInstance.ModeChangeMs = 0U;
    yaw_test::YawInertiaTest::instance().init();
    if (!LiftTestApp::Init() || !HeadingApp::Init() || !SpinApp::Init())
        return false;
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

    // CH7 已改作升降状态的前腿位，原 yaw 惯性测试的 CH7 触发停用。
    const bool test_rc_ok = Snapshot.usable(yaw_test::kTriggerChannel, now_ms);
    const bool test_trigger_high = false;
    const bool test_imu_ok =
        DeviceInstance.ImuReady && DeviceInstance.Imu.online(kImuTimeoutMs);
    ImuFeedback TestImuSample{};
    if (test_imu_ok)
        TestImuSample = DeviceInstance.Imu.feedback();

    const M3508Feedback TestFrontLeft = DeviceInstance.FrontLeftMotor.feedback();
    const M3508Feedback TestBackLeft = DeviceInstance.BackLeftMotor.feedback();
    const M3508Feedback TestBackRight = DeviceInstance.BackRightMotor.feedback();
    const M3508Feedback TestFrontRight = DeviceInstance.FrontRightMotor.feedback();
    const auto feedbackFresh = [now_ms](const M3508Feedback& feedback) noexcept {
        return feedback.valid && (now_ms - feedback.last_rx_ms) <= kTestMotorTimeoutMs;
    };
    const bool test_motors_ok = feedbackFresh(TestFrontLeft) &&
                                feedbackFresh(TestBackLeft) &&
                                feedbackFresh(TestBackRight) &&
                                feedbackFresh(TestFrontRight);

    yaw_test::Input test_input{};
    test_input.now_ms = now_ms;
    test_input.rc_ok = test_rc_ok;
    test_input.trigger_high = test_trigger_high;
    test_input.imu_ok = test_imu_ok;
    test_input.motors_ok = test_motors_ok;
    test_input.gyro_z_rad_s =
        test_imu_ok ? (TestImuSample.gyro_rad_s[kGyroYawAxis] * kGyroYawSign) : 0.0f;
    test_input.motor_torque_nm = {TestFrontLeft.torque_nm, TestBackLeft.torque_nm,
                                  TestBackRight.torque_nm, TestFrontRight.torque_nm};

    const yaw_test::Output test_output =
        yaw_test::YawInertiaTest::instance().tick(test_input);
    if (test_output.take_over) {
        if (!DeviceInstance.TestTakeover) {
            DeviceInstance.TestTakeover = true;
            DeviceInstance.Chassis.resetController();
        }
        LiftTestApp::Suspend();
        (void)DeviceInstance.Chassis.applyOpenLoopYawTorque(test_output.yaw_torque_nm);
        (void)DjiMotorGroup::sendAll();
        (void)DmMotor::sendAll();
        return;
    }
    if (DeviceInstance.TestTakeover) {
        DeviceInstance.TestTakeover = false;
        DeviceInstance.Chassis.resetController();
    }

    const ControlMode raw_mode = readControlMode(Snapshot, now_ms);
    if (raw_mode != DeviceInstance.RawMode) {
        DeviceInstance.RawMode = raw_mode;
        DeviceInstance.ModeChangeMs = now_ms;
    }
    if ((now_ms - DeviceInstance.ModeChangeMs) >= kModeDebounceMs) {
        DeviceInstance.Mode = raw_mode;
    }
    const ControlMode mode = DeviceInstance.Mode;
    if (mode == ControlMode::Mid || mode == ControlMode::High) {
        // CH9 中挡或高挡：转发遥控内容，本车底盘/升降保持停止。
        (void)DeviceInstance.RcForward.send(Snapshot, now_ms);
    }

    const bool arm_usable = Snapshot.usable(kArmChannel, now_ms);
    const bool armed = arm_usable && Snapshot.normalised(kArmChannel) > kArmThreshold;
    const bool normal_chassis = armed && mode == ControlMode::Low;

    float forward_normalised = 0.0f;
    float vx_mps    = 0.0f;
    float vy_mps    = 0.0f;
    float wz_rad_s  = 0.0f;
    if (normal_chassis) {
        forward_normalised = Snapshot.normalised(kForwardChannel);
        vx_mps      = forward_normalised * kMaxLinearSpeedMps;
        vy_mps      = -Snapshot.normalised(kStrafeChannel) * kMaxLinearSpeedMps;
        wz_rad_s    = -Snapshot.normalised(kYawChannel) * kMaxYawRateRadS;
        // 升降机构非“未升起”时禁用原底盘转向，保留平移。
        if (LiftTestApp::DrivingEnabled()) {
            wz_rad_s = 0.0f;
        }
    }

    // 只有未解锁且里程计确认静止时才做零偏标定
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
    DeviceInstance.Chassis.setPerWheelSpeedControl(LiftTestApp::DrivingEnabled());
    (void)DeviceInstance.Chassis.setTarget(vx_mps, vy_mps, wz_rad_s);
    DeviceInstance.Chassis.tick();
    (void)power_limit::Apply(&DeviceInstance.FrontLeftMotor,
                             &DeviceInstance.BackLeftMotor,
                             &DeviceInstance.BackRightMotor,
                             &DeviceInstance.FrontRightMotor, {});
    LiftTestApp::Tick(Snapshot, now_ms, normal_chassis, vx_mps);
    HeadingApp::Tick(Snapshot, now_ms, armed && mode == ControlMode::High);
    SpinApp::Tick(Snapshot, now_ms, armed && mode == ControlMode::High);
    (void)DjiMotorGroup::sendAll();
    (void)DmMotor::sendAll();
}
