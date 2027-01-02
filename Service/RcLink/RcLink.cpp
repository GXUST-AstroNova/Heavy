#include "RcLink.hpp"

#include "hfdcan_bsp.h"
#include "irq_guard.hpp"

namespace rc_link {

std::array<std::uint8_t, 8> encodeFrame(const std::uint16_t* channels,
                                        std::uint8_t sequence,
                                        std::uint8_t flags) noexcept {
    std::uint64_t packed = 0U;
    for (std::size_t i = 0U; i < kChannelsPerFrame; ++i) {
        packed |= static_cast<std::uint64_t>(channels[i] & 0x7ffU) << (11U * i);
    }

    std::array<std::uint8_t, 8> frame{};
    for (std::size_t i = 0U; i < 6U; ++i) {
        frame[i] = static_cast<std::uint8_t>((packed >> (8U * i)) & 0xffU);
    }
    frame[6] = sequence;
    frame[7] = flags;
    return frame;
}

bool decodeFrame(std::uint32_t id, std::span<const std::uint8_t> data,
                 Frame& frame) noexcept {
    if (id < kFrameBaseId || id >= kFrameBaseId + kFrameCount || data.size() != 8U) {
        return false;
    }

    std::uint64_t packed = 0U;
    for (std::size_t i = 0U; i < 6U; ++i) {
        packed |= static_cast<std::uint64_t>(data[i]) << (8U * i);
    }
    frame.group = static_cast<std::uint8_t>(id - kFrameBaseId);
    for (std::size_t i = 0U; i < kChannelsPerFrame; ++i) {
        frame.channels[i] = static_cast<std::uint16_t>((packed >> (11U * i)) & 0x7ffU);
    }
    frame.sequence = data[6];
    frame.flags = data[7];
    return true;
}

}  // namespace rc_link

RcLink::RcLink(FDCAN_HandleTypeDef& bus) noexcept : bus_(bus) {}

bool RcLink::send(const RcSnapshot& snapshot, std::uint32_t now_ms) noexcept {
    if (!snapshot.usable(rc_link::kChannelCount - 1U, now_ms)) return false;
    if (has_sent_ && snapshot.update_count == last_update_count_) return false;
    if (can_bus::txSlots(bus_) < rc_link::kFrameCount) return false;

    std::uint8_t flags = rc_link::kFlagReady;
    if (snapshot.failsafe) flags |= rc_link::kFlagFailsafe;
    if (snapshot.frame_lost) flags |= rc_link::kFlagFrameLost;

    const std::uint8_t sequence = sequence_;
    bool ok = true;
    for (std::size_t group = 0U; group < rc_link::kFrameCount; ++group) {
        const auto frame = rc_link::encodeFrame(
            &snapshot.channels[group * rc_link::kChannelsPerFrame], sequence, flags);
        if (!can_bus::enqueueClassic(bus_, static_cast<std::uint32_t>(
                                                 rc_link::kFrameBaseId + group),
                                     frame)) {
            ++tx_errors_;
            ok = false;
            break;
        }
        ++tx_frames_;
    }
    if (!ok) return false;

    has_sent_ = true;
    last_update_count_ = snapshot.update_count;
    sequence_ = static_cast<std::uint8_t>(sequence_ + 1U);
    last_tx_ms_ = now_ms;
    return true;
}

RcLink::Probe RcLink::probe() const noexcept {
    IrqGuard Guard;
    return {bus_, has_sent_, last_update_count_, sequence_, tx_frames_, tx_errors_,
            last_tx_ms_};
}
