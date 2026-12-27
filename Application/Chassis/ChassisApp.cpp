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
constexpr std::size_t kForwardChannel = 2;
constexpr std::size_t kStrafeChannel = 3;
constexpr std::size_t kYawChannel = 0;
constexpr std::size_t kArmChannel = 8;

constexpr float kArmThreshold = 0.25f;
constexpr float kMaxLinearSpeedMps = 1.0f;
constexpr float kMaxYawRateRadS = 1.5f;

struct Device {
    M3508 front_left_motor{&hfdcan1,
                           static_cast<std::uint8_t>(MecanumChassis::WheelId::FL)};
    M3508 front_right_motor{&hfdcan1,
                            static_cast<std::uint8_t>(MecanumChassis::WheelId::FR)};
    M3508 back_left_motor{&hfdcan1,
                          static_cast<std::uint8_t>(MecanumChassis::WheelId::BL)};
    M3508 back_right_motor{&hfdcan1,
                           static_cast<std::uint8_t>(MecanumChassis::WheelId::BR)};
    MecanumChassis chassis{front_left_motor, back_left_motor, back_right_motor,
                           front_right_motor, {1, 1, 1, 1}};
    SbusApp receiver{&huart5};
};

Device& devices() noexcept {
    static Device instance;
    return instance;
}
} // 匿名命名空间

bool ChassisApp::Init() noexcept {
    Device& device_instance = devices();

    bool ok = device_instance.front_left_motor.init();
    ok = device_instance.front_right_motor.init() && ok;
    ok = device_instance.back_left_motor.init() && ok;
    ok = device_instance.back_right_motor.init() && ok;
    if (!ok)
        return false;

    device_instance.receiver.init();
    device_instance.chassis.init();
    return true;
}

void ChassisApp::Loop() noexcept {
    devices().receiver.loop();
}

void ChassisApp::Tick() noexcept {
    Device& device_instance = devices();
    const std::uint32_t now_ms = HAL_GetTick();
    const RcSnapshot snapshot = device_instance.receiver.snapshot();

    float vx_mps = 0.0f;
    float vy_mps = 0.0f;
    float wz_rad_s = 0.0f;
    if (snapshot.usable(kArmChannel, now_ms) &&
        snapshot.normalised(kArmChannel) > kArmThreshold) {
        vx_mps = snapshot.normalised(kForwardChannel) * kMaxLinearSpeedMps;
        vy_mps = -snapshot.normalised(kStrafeChannel) * kMaxLinearSpeedMps;
        wz_rad_s = -snapshot.normalised(kYawChannel) * kMaxYawRateRadS;
    }

    (void)device_instance.chassis.setTarget(vx_mps, vy_mps, wz_rad_s);
    device_instance.chassis.tick();
    (void)power_limit::Apply(&device_instance.front_left_motor,
                             &device_instance.back_left_motor,
                             &device_instance.back_right_motor,
                             &device_instance.front_right_motor, {});
    (void)DjiMotorGroup::sendAll();
}
