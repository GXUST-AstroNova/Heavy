#include "HeadingApp.hpp"

#include "HeadingConfig.hpp"
#include "RcSnapshot.h"
#include "dm_models.hpp"
#include "fdcan.h"
#include "main.h"

#include <algorithm>
#include <cmath>

extern "C" {
HeadingApp::Status g_heading_status;
}

namespace {
struct Device {
    Dm4340 HeadingMotor{&hfdcan2, heading_config::kCommandId,
                       heading_config::kMasterId};
    bool registered{};
    bool ready{};
    float target_heading_rad{};
    std::uint32_t last_poll_ms{};
};

Device& devices() noexcept {
    static Device Instance;
    return Instance;
}
}  // namespace

bool HeadingApp::Init() noexcept {
    Device& DeviceInstance = devices();
    DeviceInstance.registered = DeviceInstance.HeadingMotor.init();
    DeviceInstance.ready = false;
    DeviceInstance.target_heading_rad = 0.0f;
    DeviceInstance.last_poll_ms = 0U;
    g_heading_status = {};
    g_heading_status.initialized = DeviceInstance.registered;
    return DeviceInstance.registered;
}

void HeadingApp::Tick(const RcSnapshot& snapshot, std::uint32_t now_ms,
                      bool jog_enabled) noexcept {
    Device& DeviceInstance = devices();
    Status result{};
    result.initialized = DeviceInstance.registered;
    result.jog_enabled = jog_enabled;
    if (!DeviceInstance.registered) {
        g_heading_status = result;
        return;
    }

    const MotorFeedback feedback = DeviceInstance.HeadingMotor.feedback();
    const bool feedback_fresh =
        feedback.valid && (now_ms - feedback.last_rx_ms) <=
                              heading_config::kFeedbackTimeoutMs;
    result.feedback_valid = feedback_fresh;
    result.motor_status = DeviceInstance.HeadingMotor.lastStatus();

    if (!DeviceInstance.ready) {
        if (!feedback_fresh) {
            if ((now_ms - DeviceInstance.last_poll_ms) >=
                heading_config::kInitRetryMs) {
                DeviceInstance.last_poll_ms = now_ms;
                (void)DeviceInstance.HeadingMotor.pollFeedback();
            }
            g_heading_status = result;
            return;
        }

        // 第一次拿到反馈就记录相对航向原点，然后清故障并使能。
        const bool enabled =
            DeviceInstance.HeadingMotor.clearFault() &&
            DeviceInstance.HeadingMotor.setTorqueLimit(heading_config::kMaxTorqueNm) &&
            DeviceInstance.HeadingMotor.setTorque(0.0f) &&
            DeviceInstance.HeadingMotor.enable();
        if (enabled) {
            DeviceInstance.target_heading_rad =
                heading_config::kMotorToClockwiseSign * feedback.multi_turn_rad;
            DeviceInstance.ready = true;
            result.ready = true;
            result.target_heading_rad = DeviceInstance.target_heading_rad;
            result.feedback_heading_rad = DeviceInstance.target_heading_rad;
            result.feedback_speed_rad_s =
                heading_config::kMotorToClockwiseSign * feedback.velocity_rad_s;
        }
        g_heading_status = result;
        return;
    }

    result.ready = true;
    result.target_heading_rad = DeviceInstance.target_heading_rad;
    if (!feedback_fresh) {
        // 反馈失效时不继续推力矩，但保留目标，恢复后接着回原相对角度。
        (void)DeviceInstance.HeadingMotor.setTorque(0.0f);
        g_heading_status = result;
        return;
    }

    const bool rc_usable = snapshot.usable(heading_config::kYawChannel, now_ms);
    const float stick =
        (jog_enabled && rc_usable)
            ? snapshot.normalised(heading_config::kYawChannel,
                                  heading_config::kStickDeadband)
            : 0.0f;
    const float target_speed =
        heading_config::kStickToClockwiseSign * stick *
        heading_config::kMaxSpeedRadS;
    const float measured_heading_rad =
        heading_config::kMotorToClockwiseSign * feedback.multi_turn_rad;
    const float measured_speed_rad_s =
        heading_config::kMotorToClockwiseSign * feedback.velocity_rad_s;

    DeviceInstance.target_heading_rad +=
        target_speed * heading_config::kControlDtS;

    const float heading_torque_nm = std::clamp(
        heading_config::kPositionKp *
                (DeviceInstance.target_heading_rad - measured_heading_rad) +
            heading_config::kVelocityKd *
                (target_speed - measured_speed_rad_s),
        -heading_config::kMaxTorqueNm, heading_config::kMaxTorqueNm);
    const float motor_torque_nm =
        heading_config::kMotorToClockwiseSign * heading_torque_nm;
    (void)DeviceInstance.HeadingMotor.setTorque(motor_torque_nm);

    result.stick = stick;
    result.target_heading_rad = DeviceInstance.target_heading_rad;
    result.feedback_heading_rad = measured_heading_rad;
    result.target_speed_rad_s = target_speed;
    result.feedback_speed_rad_s = measured_speed_rad_s;
    result.torque_nm = motor_torque_nm;
    g_heading_status = result;
}
