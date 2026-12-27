#include "SbusApp.hpp"
#include "irq_guard.hpp"
#include "uart_bsp.h"

namespace {
constexpr std::uint32_t kRetryIntervalMs = 500U;
}

SbusApp::SbusApp(UART_HandleTypeDef* uart) noexcept : Receiver_{uart} {}

void SbusApp::init() noexcept {
    for (std::uint8_t id = 0; id < uart_bsp::kMaxPorts; ++id) {
        const auto* port = uart_bsp::Get(id);
        if (port && port->ctx == &Receiver_) {
            port_id_ = id;
            break;
        }
    }
    started_ = Receiver_.init();
    last_attempt_ms_ = HAL_GetTick();
    if (started_) last_attempt_ms_ -= kRetryIntervalMs;
}

void SbusApp::loop() noexcept {
    const auto* port = uart_bsp::Get(port_id_);
    if (!port || HAL_GetTick() - last_attempt_ms_ < kRetryIntervalMs) return;

    if (!started_) {
        if (uart_bsp::Restore_Raw(port->handle)) started_ = Receiver_.init();
        last_attempt_ms_ = HAL_GetTick();
        return;
    }

    {
        IrqGuard Guard;
        if (Receiver_.snapshot().ready) try_hard_recovery_ = false;
        if (!uart_bsp::Port_Error_Pending(port->id) &&
            !port->is_stale(port->ctx, HAL_GetTick())) return;
        uart_bsp::Port_Clear_Pending(port->id);
    }

    // Give the rearmed DMA time to deliver a frame before escalating.
    (void)port->recover(port->ctx, try_hard_recovery_);
    try_hard_recovery_ = true;
    last_attempt_ms_ = HAL_GetTick();
}

RcSnapshot SbusApp::snapshot() const noexcept {
    return Receiver_.snapshot();
}
