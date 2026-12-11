#pragma once

#include <algorithm>
#include <cstdint>

#include "fdcan.h"

struct CanTiming {
    static constexpr uint32_t MIN_BAUDRATE = 10'000;
    static constexpr uint32_t MAX_BAUDRATE = 1'000'000;
    static constexpr float MAX_BAUDRATE_ERROR = 0.01f;
    static constexpr uint32_t MAX_PRESCALER = 512;
    static constexpr uint32_t MAX_SEG1 = 256;
    static constexpr uint32_t MAX_SEG2 = 128;
    static constexpr uint32_t MAX_QUANTA = 81;

    uint32_t prescaler{};
    uint32_t seg1{};
    uint32_t seg2{};

    [[nodiscard]] static constexpr CanTiming calculate(const uint32_t clock, const uint32_t divider,
                                                       const uint32_t baudrate) {
        if (baudrate < MIN_BAUDRATE || baudrate > MAX_BAUDRATE) return {};
        const uint32_t divided_baudrate = divider * baudrate;
        const float sample_point = baudrate > 800'000 ? 0.75f : baudrate > 500'000 ? 0.80f : 0.875f;
        CanTiming best;
        float best_rate_error = MAX_BAUDRATE_ERROR;
        float best_sample_error = 1.0f;
        for (uint32_t quanta = std::min(MAX_QUANTA, 1 + MAX_SEG1 + MAX_SEG2); quanta >= 4; --quanta) {
            const uint32_t prescaler_floor = clock / (divided_baudrate * quanta);
            const uint32_t first = std::clamp<uint32_t>(prescaler_floor, 1, MAX_PRESCALER);
            const uint32_t last = std::clamp<uint32_t>(prescaler_floor + 1, 1, MAX_PRESCALER);
            const uint32_t min_sample = quanta > MAX_SEG2 + 2 ? quanta - MAX_SEG2 : 2;
            const uint32_t max_sample = std::min(quanta - 1, 1 + MAX_SEG1);
            const auto sample = std::clamp(static_cast<uint32_t>(sample_point * quanta + 0.5f), min_sample, max_sample);
            const float sample_diff = static_cast<float>(sample) / quanta - sample_point;
            const float sample_error = sample_diff < 0 ? -sample_diff : sample_diff;
            for (uint32_t prescaler = first; prescaler <= last; ++prescaler) {
                const uint64_t expected_clock = uint64_t{divided_baudrate} * prescaler * quanta;
                const uint64_t clock_error = clock > expected_clock ? clock - expected_clock : expected_clock - clock;
                const float rate_error = static_cast<float>(clock_error) / static_cast<float>(expected_clock);
                if (rate_error > best_rate_error ||
                    (rate_error == best_rate_error && sample_error >= best_sample_error)) continue;

                best = {prescaler, sample - 1, quanta - sample};
                if (rate_error == 0 && sample_error == 0) return best;
                best_rate_error = rate_error;
                best_sample_error = sample_error;
            }
        }
        return best;
    }

    [[nodiscard]] static CanTiming calculate(const uint32_t baudrate) {
        const uint32_t clock_divider = hfdcan1.Init.ClockDivider;
        const uint32_t divider = clock_divider == FDCAN_CLOCK_DIV1 ? 1 : 2 * clock_divider;
        return calculate(HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN), divider, baudrate);
    }
};
