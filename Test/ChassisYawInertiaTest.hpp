#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

// 测试任务的公开接口与 RAM 日志布局。日志放在 .test_log 段（RAM_D1），
// 测试结束后由调试器读取；日志结构必须保持 POD 布局，不能加构造函数。
namespace yaw_test {

// 原触发通道 CH7（0 基下标）；CH7 现用于升降前腿状态，ChassisApp 中该触发已停用。
inline constexpr std::size_t kTriggerChannel = 6U;
inline constexpr float kTriggerThreshold = 0.25f;

inline constexpr std::uint32_t kLogMagic = 0x59415754U;
inline constexpr std::uint32_t kLogVersion = 1U;
inline constexpr std::uint32_t kSampleRateHz = 1000U;
inline constexpr std::uint32_t kPreMs = 500U;
inline constexpr std::uint32_t kPulseMs = 60U;
inline constexpr std::uint32_t kGapMs = 300U;
inline constexpr std::uint32_t kPulsePairs = 3U;
inline constexpr float kPulseTorqueNm = 6.0f;
inline constexpr std::uint32_t kPostMs = 500U;
inline constexpr std::uint32_t kMaxSamples = 10000U;
inline constexpr std::uint32_t kTotalMs =
    kPreMs + kPulsePairs * 2U * (kPulseMs + kGapMs) + kPostMs;

enum class State : std::uint32_t {
    Idle = 0U,
    Running = 1U,
    Done = 2U,
    Aborted = 3U,
};

enum class AbortReason : std::uint32_t {
    None = 0U,
    RcInvalid = 1U,
    ImuInvalid = 2U,
    MotorInvalid = 3U,
    BufferFull = 4U,
};

struct YawTestHeader {
    std::uint32_t magic;
    std::uint32_t version;
    std::uint32_t state;
    std::uint32_t sample_count;
    std::uint32_t capacity;
    std::uint32_t sample_rate_hz;
    std::uint32_t pre_ms;
    std::uint32_t pulse_ms;
    std::uint32_t gap_ms;
    std::uint32_t pulse_pairs;
    float pulse_torque_nm;
    std::uint32_t start_tick_ms;
    std::uint32_t abort_reason;
    std::uint32_t reserved[3];
};

struct YawTestSample {
    std::uint32_t time_ms;
    float motor_torque_nm[4]; // FL, BL, BR, FR（电机轴实际力矩）
    float gyro_z_rad_s;       // 原始 gyro z，按车体 +z 取号，未减零偏
};

struct YawTestLog {
    YawTestHeader header;
    YawTestSample samples[kMaxSamples];
};

static_assert(sizeof(YawTestHeader) == 64U);
static_assert(sizeof(YawTestSample) == 24U);
static_assert(sizeof(YawTestLog) == 64U + 24U * kMaxSamples);
static_assert(offsetof(YawTestLog, samples) == 64U);

struct Input {
    std::uint32_t now_ms{};
    bool rc_ok{};
    bool trigger_high{};
    bool imu_ok{};
    bool motors_ok{};
    float gyro_z_rad_s{};
    std::array<float, 4> motor_torque_nm{}; // FL, BL, BR, FR
};

struct Output {
    bool take_over{};
    float yaw_torque_nm{};
};

class YawInertiaTest final {
public:
    static YawInertiaTest& instance() noexcept;

    void init() noexcept;
    [[nodiscard]] Output tick(const Input& input) noexcept;

private:
    enum class Phase : std::uint8_t { WaitLow, Idle, Running, Holding };

    YawInertiaTest() noexcept = default;
    void startTest(std::uint32_t now_ms) noexcept;
    void abort(AbortReason reason) noexcept;
    void logSample(const Input& input) noexcept;
    [[nodiscard]] float commandFor(std::uint32_t elapsed_ms) const noexcept;

    Phase phase_{Phase::WaitLow};
    bool previous_trigger_high_{};
    std::uint32_t start_tick_ms_{};
    std::uint32_t sample_count_{};
    std::uint32_t last_sample_time_ms_{};
};

} // namespace yaw_test

// C 链接，方便 GDB/OpenOCD 直接按符号读取。
extern "C" yaw_test::YawTestLog g_yaw_test_log;
