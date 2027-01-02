#include "SpinApp.hpp"

#include "RcSnapshot.h"
#include "SpinConfig.hpp"
#include "dm_models.hpp"
#include "fdcan.h"
#include "pid.hpp"

#include <cmath>

extern "C" {
SpinApp::Status g_spin_status;
}

namespace {
struct Device {
    Dm4340 SpinMotor{&hfdcan2, spin_config::kCommandId, spin_config::kMasterId};
    bool registered{};
    bool ready{};
    bool raw_unload{};
    bool unload{};
    bool unload_input_ready{};
    std::uint32_t unload_change_ms{};
    std::uint32_t last_poll_ms{};
    PositionalPID SpeedPid{spin_config::kSpeedKp, spin_config::kSpeedKi,
                           spin_config::kSpeedKd,
                           spin_config::kSpeedIntegralLimit,
                           spin_config::kControlDtS,
                           spin_config::kMaxTorqueNm};
};

Device& devices() noexcept {
    static Device Instance;
    return Instance;
}

bool readUnload(const RcSnapshot& snapshot, std::uint32_t now_ms,
                Device& device) noexcept {
    if (!snapshot.usable(spin_config::kUnloadChannel, now_ms)) {
        device.raw_unload = false;
        device.unload = false;
        device.unload_input_ready = false;
        device.unload_change_ms = now_ms;
        return false;
    }

    const bool high =
        snapshot.normalised(spin_config::kUnloadChannel,
                            spin_config::kUnloadDeadband) >
        spin_config::kUnloadThreshold;
    if (high != device.raw_unload) {
        device.raw_unload = high;
        device.unload_change_ms = now_ms;
    } else if ((now_ms - device.unload_change_ms) >=
               spin_config::kUnloadDebounceMs) {
        device.unload = high;
        device.unload_input_ready = true;
    }
    return device.unload_input_ready && device.unload;
}
}  // namespace

bool SpinApp::Init() noexcept {
    Device& DeviceInstance = devices();
    DeviceInstance.registered = DeviceInstance.SpinMotor.init();
    DeviceInstance.ready = false;
    DeviceInstance.raw_unload = false;
    DeviceInstance.unload = false;
    DeviceInstance.unload_input_ready = false;
    DeviceInstance.unload_change_ms = 0U;
    DeviceInstance.last_poll_ms = 0U;
    DeviceInstance.SpeedPid.Reset();
    g_spin_status = {};
    g_spin_status.initialized = DeviceInstance.registered;
    return DeviceInstance.registered;
}

void SpinApp::Tick(const RcSnapshot& snapshot, std::uint32_t now_ms,
                   bool enabled) noexcept {
    Device& DeviceInstance = devices();
    Status result{};
    result.initialized = DeviceInstance.registered;
    result.enabled = enabled;
    const bool unload = readUnload(snapshot, now_ms, DeviceInstance);
    const bool reverse = enabled && unload;
    result.reverse = reverse;
    if (!DeviceInstance.registered) {
        g_spin_status = result;
        return;
    }

    const MotorFeedback feedback = DeviceInstance.SpinMotor.feedback();
    const bool feedback_fresh =
        feedback.valid && (now_ms - feedback.last_rx_ms) <=
                              spin_config::kFeedbackTimeoutMs;
    result.feedback_valid = feedback_fresh;
    result.motor_status = DeviceInstance.SpinMotor.lastStatus();

    if (!DeviceInstance.ready) {
        if (!feedback_fresh) {
            if ((now_ms - DeviceInstance.last_poll_ms) >= spin_config::kInitRetryMs) {
                DeviceInstance.last_poll_ms = now_ms;
                (void)DeviceInstance.SpinMotor.pollFeedback();
            }
            g_spin_status = result;
            return;
        }

        const bool ready =
            DeviceInstance.SpinMotor.clearFault() &&
            DeviceInstance.SpinMotor.setTorqueLimit(spin_config::kMaxTorqueNm) &&
            DeviceInstance.SpinMotor.setTorque(0.0f) &&
            DeviceInstance.SpinMotor.enable();
        if (ready) {
            DeviceInstance.ready = true;
            result.ready = true;
        }
        g_spin_status = result;
        return;
    }

    result.ready = true;
    if (!feedback_fresh) {
        DeviceInstance.SpeedPid.Reset();
        (void)DeviceInstance.SpinMotor.setTorque(0.0f);
        g_spin_status = result;
        return;
    }

    const float target_speed_rad_s =
        enabled ? (reverse ? -spin_config::kTargetSpeedRadS
                           : spin_config::kTargetSpeedRadS)
                : 0.0f;
    const float feedback_speed_rad_s =
        spin_config::kMotorToCounterClockwiseSign * feedback.velocity_rad_s;
    const float torque_ccw_nm =
        DeviceInstance.SpeedPid.Calculate(target_speed_rad_s, feedback_speed_rad_s);
    const float motor_torque_nm =
        spin_config::kMotorToCounterClockwiseSign * torque_ccw_nm;
    (void)DeviceInstance.SpinMotor.setTorque(motor_torque_nm);

    result.target_speed_rad_s = target_speed_rad_s;
    result.feedback_speed_rad_s = feedback_speed_rad_s;
    result.torque_nm = motor_torque_nm;
    g_spin_status = result;
}
