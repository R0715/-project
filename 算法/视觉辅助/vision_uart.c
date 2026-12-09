#include "vision_uart.h"

#include <string.h>

void VisionUart_Init(VisionUartState *state)
{
    if (state == NULL) {
        return;
    }
    memset(state, 0, sizeof(*state));
    state->latest.speed_hint = 100u;
    state->latest.obs_side = VISION_OBS_NONE;
    state->latest.line_offset = VISION_UART_OFFSET_INVALID;
    state->latest.flags = 0u;
    state->latest.seq = 0u;
}

bool VisionUart_FeedByte(VisionUartState *state, uint8_t byte, uint32_t now_ms)
{
    if (state == NULL) {
        return false;
    }

    if (state->rx_idx == 0u) {
        if (byte == VISION_UART_HEADER_0) {
            state->rx_buf[0] = byte;
            state->rx_idx = 1u;
        }
        return false;
    }

    if (state->rx_idx == 1u) {
        if (byte == VISION_UART_HEADER_1) {
            state->rx_buf[1] = byte;
            state->rx_idx = 2u;
        } else if (byte == VISION_UART_HEADER_0) {
            state->rx_buf[0] = byte;
            state->rx_idx = 1u;
        } else {
            state->rx_idx = 0u;
        }
        return false;
    }

    state->rx_buf[state->rx_idx++] = byte;
    if (state->rx_idx < VISION_UART_FRAME_LEN) {
        return false;
    }

    state->rx_idx = 0u;

    uint8_t xor_sum = 0u;
    for (uint8_t i = 2u; i < 7u; ++i) {
        xor_sum ^= state->rx_buf[i];
    }
    if (xor_sum != state->rx_buf[7]) {
        state->bad_checksums++;
        return false;
    }

    uint8_t spd = state->rx_buf[2];
    if (spd > 100u) {
        spd = 100u;
    }

    state->latest.speed_hint = spd;
    state->latest.obs_side = state->rx_buf[3];
    state->latest.line_offset = (int8_t)state->rx_buf[4];
    state->latest.flags = state->rx_buf[5];
    state->latest.seq = state->rx_buf[6];
    state->last_rx_ms = now_ms;
    state->rx_frames++;
    state->has_received = true;
    return true;
}

bool VisionUart_IsFresh(const VisionUartState *state, uint32_t now_ms, uint32_t timeout_ms)
{
    if (state == NULL || !state->has_received) {
        return false;
    }
    return (uint32_t)(now_ms - state->last_rx_ms) <= timeout_ms;
}

uint8_t VisionUart_EffectiveSpeed(const VisionUartState *state,
                                  uint8_t base_percent,
                                  uint32_t now_ms,
                                  uint32_t timeout_ms)
{
    if (!VisionUart_IsFresh(state, now_ms, timeout_ms)) {
        return base_percent;
    }
    if (state->latest.speed_hint < base_percent) {
        return state->latest.speed_hint;
    }
    return base_percent;
}
