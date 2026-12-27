#include "ChassisApp.h"

#include "MecanumChassis.hpp"
#include "PowerLimit/PowerLimit.hpp"
#include "SbusApp.hpp"
#include "fdcan.h"
#include "main.h"
#include "m3508.hpp"
#include "usart.h"

#include <cstddef>
#include <cstdint>

namespace {
// 遥控通道使用 0 基下标：左摇杆平移，右摇杆水平转向。
// 通道对应：CH1(0) 转向，CH2(1) 前进，CH4(3) 横移，CH10(9) 解锁。
// CH10 归一化值需大于 kArmThreshold 才允许驱动，实测拨杆低位约 240、高位约 1800。
constexpr std::size_t kForwardChannel   = 1;
constexpr std::size_t kStrafeChannel    = 3;
constexpr std::size_t kYawChannel       = 0;
constexpr std::size_t kArmChannel       = 9;

constexpr float kArmThreshold           = 0.25f;
constexpr float kMaxLinearSpeedMps      = 1.0f;
constexpr float kMaxYawRateRadS         = 1.5f;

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
};

Device& devices() noexcept {
    static Device Instance;
    return Instance;
}
} // 匿名命名空间

bool ChassisApp::Init() noexcept {
    Device& device_instance = devices();

    bool ok = device_instance.FrontLeftMotor.init();
    ok = device_instance.FrontRightMotor.init() && ok;
    ok = device_instance.BackLeftMotor.init() && ok;
    ok = device_instance.BackRightMotor.init() && ok;
    if (!ok)
        return false;

    device_instance.Receiver.init();
    device_instance.Chassis.init();
    return true;
}

void ChassisApp::Loop() noexcept {
    devices().Receiver.loop();
}

void ChassisApp::Tick() noexcept {
    Device& device_instance = devices();
    const std::uint32_t now_ms = HAL_GetTick();
    const RcSnapshot Snapshot = device_instance.Receiver.snapshot();

    float vx_mps = 0.0f;
    float vy_mps = 0.0f;
    float wz_rad_s = 0.0f;
    if (Snapshot.usable(kArmChannel, now_ms) &&
        Snapshot.normalised(kArmChannel) > kArmThreshold) {
        vx_mps = Snapshot.normalised(kForwardChannel) * kMaxLinearSpeedMps;
        vy_mps = -Snapshot.normalised(kStrafeChannel) * kMaxLinearSpeedMps;
        wz_rad_s = -Snapshot.normalised(kYawChannel) * kMaxYawRateRadS;
    }

    (void)device_instance.Chassis.setTarget(vx_mps, vy_mps, wz_rad_s);
    device_instance.Chassis.tick();
    (void)power_limit::Apply(&device_instance.FrontLeftMotor,
                             &device_instance.BackLeftMotor,
                             &device_instance.BackRightMotor,
                             &device_instance.FrontRightMotor, {});
    (void)DjiMotorGroup::sendAll();
}
