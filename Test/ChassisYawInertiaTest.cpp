#include "ChassisYawInertiaTest.hpp"

#include "main.h"

#include <type_traits>

extern "C" {
__attribute__((section(".test_log"), used, aligned(32)))
yaw_test::YawTestLog g_yaw_test_log;
}

namespace yaw_test {

static_assert(std::is_trivially_copyable_v<YawTestLog>);

YawInertiaTest& YawInertiaTest::instance() noexcept {
    static YawInertiaTest Instance;
    return Instance;
}

void YawInertiaTest::init() noexcept {
    phase_ = Phase::WaitLow;
    previous_trigger_high_ = false;
    start_tick_ms_ = 0U;
    sample_count_ = 0U;
    last_sample_time_ms_ = 0U;

    auto& header = ::g_yaw_test_log.header;
    header.magic = kLogMagic;
    header.version = kLogVersion;
    header.state = static_cast<std::uint32_t>(State::Idle);
    header.sample_count = 0U;
    header.capacity = kMaxSamples;
    header.sample_rate_hz = kSampleRateHz;
    header.pre_ms = kPreMs;
    header.pulse_ms = kPulseMs;
    header.gap_ms = kGapMs;
    header.pulse_pairs = kPulsePairs;
    header.pulse_torque_nm = kPulseTorqueNm;
    header.start_tick_ms = 0U;
    header.abort_reason = static_cast<std::uint32_t>(AbortReason::None);
    for (auto& value : header.reserved)
        value = 0U;
    __DSB();
}

void YawInertiaTest::startTest(std::uint32_t now_ms) noexcept {
    auto& header = ::g_yaw_test_log.header;
    header.magic = kLogMagic;
    header.version = kLogVersion;
    header.state = static_cast<std::uint32_t>(State::Running);
    header.sample_count = 0U;
    header.capacity = kMaxSamples;
    header.sample_rate_hz = kSampleRateHz;
    header.pre_ms = kPreMs;
    header.pulse_ms = kPulseMs;
    header.gap_ms = kGapMs;
    header.pulse_pairs = kPulsePairs;
    header.pulse_torque_nm = kPulseTorqueNm;
    header.start_tick_ms = now_ms;
    header.abort_reason = static_cast<std::uint32_t>(AbortReason::None);
    for (auto& value : header.reserved)
        value = 0U;

    start_tick_ms_ = now_ms;
    sample_count_ = 0U;
    last_sample_time_ms_ = now_ms;
}

void YawInertiaTest::abort(AbortReason reason) noexcept {
    auto& header = ::g_yaw_test_log.header;
    header.sample_count = sample_count_;
    header.abort_reason = static_cast<std::uint32_t>(reason);
    header.state = static_cast<std::uint32_t>(State::Aborted);
    __DSB();
    phase_ = Phase::Holding;
}

void YawInertiaTest::logSample(const Input& input) noexcept {
    auto& log = ::g_yaw_test_log;
    auto& sample = log.samples[sample_count_];
    // HAL_GetTick is 1 ms; if two timer ticks land in the same HAL tick, keep
    // the recorded time strictly increasing so the offline tool accepts it.
    std::uint32_t sample_time_ms = input.now_ms;
    if (sample_count_ > 0U && sample_time_ms <= last_sample_time_ms_)
        sample_time_ms = last_sample_time_ms_ + 1U;
    sample.time_ms = sample_time_ms;
    last_sample_time_ms_ = sample_time_ms;
    for (std::size_t i = 0U; i < input.motor_torque_nm.size(); ++i)
        sample.motor_torque_nm[i] = input.motor_torque_nm[i];
    sample.gyro_z_rad_s = input.gyro_z_rad_s;
    ++sample_count_;
    log.header.sample_count = sample_count_;
}

float YawInertiaTest::commandFor(std::uint32_t elapsed_ms) const noexcept {
    if (elapsed_ms < kPreMs)
        return 0.0f;

    constexpr std::uint32_t pair_ms = 2U * (kPulseMs + kGapMs);
    constexpr std::uint32_t pattern_ms = kPulsePairs * pair_ms;
    const std::uint32_t phase_ms = elapsed_ms - kPreMs;
    if (phase_ms >= pattern_ms)
        return 0.0f;

    const std::uint32_t in_pair_ms = phase_ms % pair_ms;
    if (in_pair_ms < kPulseMs)
        return kPulseTorqueNm;
    if (in_pair_ms < kPulseMs + kGapMs)
        return 0.0f;
    if (in_pair_ms < 2U * kPulseMs + kGapMs)
        return -kPulseTorqueNm;
    return 0.0f;
}

Output YawInertiaTest::tick(const Input& input) noexcept {
    Output output{};
    const bool trigger = input.rc_ok && input.trigger_high;

    switch (phase_) {
    case Phase::WaitLow:
        // 上电后先等 CH7 回低，避免测试开关一开始就在高位时误启动。
        if (input.rc_ok && !trigger)
            phase_ = Phase::Idle;
        previous_trigger_high_ = trigger;
        return output;

    case Phase::Holding:
        output.take_over = true;
        if (input.rc_ok && !trigger) {
            phase_ = Phase::Idle;
            previous_trigger_high_ = false;
            output.take_over = false;
        }
        return output;

    case Phase::Idle: {
        const bool start = input.rc_ok && trigger && !previous_trigger_high_;
        previous_trigger_high_ = trigger;
        if (!start || !input.imu_ok || !input.motors_ok)
            return output;

        startTest(input.now_ms);
        phase_ = Phase::Running;
        break;
    }

    case Phase::Running:
        break;
    }

    if (!input.rc_ok) {
        abort(AbortReason::RcInvalid);
        output.take_over = true;
        return output;
    }
    if (!input.imu_ok) {
        abort(AbortReason::ImuInvalid);
        output.take_over = true;
        return output;
    }
    if (!input.motors_ok) {
        abort(AbortReason::MotorInvalid);
        output.take_over = true;
        return output;
    }
    if (sample_count_ >= kMaxSamples) {
        abort(AbortReason::BufferFull);
        output.take_over = true;
        return output;
    }

    logSample(input);
    const std::uint32_t elapsed_ms = input.now_ms - start_tick_ms_;
    if (elapsed_ms >= kTotalMs) {
        auto& header = ::g_yaw_test_log.header;
        header.sample_count = sample_count_;
        header.state = static_cast<std::uint32_t>(State::Done);
        __DSB();
        phase_ = Phase::Holding;
        output.take_over = true;
        return output;
    }

    output.take_over = true;
    output.yaw_torque_nm = commandFor(elapsed_ms);
    return output;
}

} // namespace yaw_test
