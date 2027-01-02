#pragma once

#include "RcSnapshot.h"
#include "fdcan.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

// 遥控数据经 FDCAN3 发往另一块控制板。
// 16 个 SBUS 原始通道（11 位）分 4 帧发送，每帧 4 个通道；帧 ID 为 0x310..0x313。
namespace rc_link {

inline constexpr std::size_t kChannelCount = 16U;
inline constexpr std::size_t kChannelsPerFrame = 4U;
inline constexpr std::size_t kFrameCount = kChannelCount / kChannelsPerFrame;
inline constexpr std::uint32_t kFrameBaseId = 0x310U;

inline constexpr std::uint8_t kFlagReady = 0x01U;
inline constexpr std::uint8_t kFlagFailsafe = 0x02U;
inline constexpr std::uint8_t kFlagFrameLost = 0x04U;

struct Frame {
    std::uint8_t group{};
    std::array<std::uint16_t, kChannelsPerFrame> channels{};
    std::uint8_t sequence{};
    std::uint8_t flags{};
};

// channels 指向该帧 4 个原始通道；每帧 8 字节：
// [0..5] 4 个 11 位通道按小端紧密打包，[6] 序列号，[7] 标志位。
std::array<std::uint8_t, 8> encodeFrame(const std::uint16_t* channels,
                                        std::uint8_t sequence,
                                        std::uint8_t flags) noexcept;

// 供另一块控制板解析：ID 决定通道组，data 长度必须为 8。
bool decodeFrame(std::uint32_t id, std::span<const std::uint8_t> data,
                 Frame& frame) noexcept;

}  // namespace rc_link

// 在 CH9 中/高挡调用 send()：每次收到新的有效 SBUS 帧发送 4 帧。
class RcLink {
public:
    explicit RcLink(FDCAN_HandleTypeDef& bus) noexcept;

    bool send(const RcSnapshot& snapshot, std::uint32_t now_ms) noexcept;

    struct Probe {
        const FDCAN_HandleTypeDef& bus;
        bool has_sent{};
        std::uint32_t last_update_count{};
        std::uint8_t sequence{};
        std::uint32_t tx_frames{};
        std::uint32_t tx_errors{};
        std::uint32_t last_tx_ms{};
    };
    [[nodiscard]] Probe probe() const noexcept;

private:
    FDCAN_HandleTypeDef& bus_;
    bool has_sent_{};
    std::uint32_t last_update_count_{};
    std::uint8_t sequence_{};
    std::uint32_t tx_frames_{};
    std::uint32_t tx_errors_{};
    std::uint32_t last_tx_ms_{};
};
