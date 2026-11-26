#pragma once

/// Deterministic multi-rate clock for the pipeline (Role 6).
///
/// Coordinates the sim step and slower loops (inner 400 Hz, outer 50 Hz,
/// estimation 100 Hz, guidance 50 Hz) using integer sim-step periods so rates
/// never drift and never collapse.

#include <expected>
#include <iterator>
#include <ranges>

#include "interceptor/common/guards.hpp"

namespace interceptor::pipeline {

struct Tick {
    int step_index;
    double sim_time_s;
    bool run_inner_loop;
    bool run_outer_loop;
    bool run_estimation;
    bool run_guidance;
};

/// Lazy, zero-allocation input range yielding `Tick` values for `[0, num_steps)`.
class TickRange : public std::ranges::view_interface<TickRange> {
public:
    struct Sentinel {};

    class Iterator {
    public:
        using iterator_concept = std::input_iterator_tag;
        using iterator_category = std::input_iterator_tag;
        using value_type = Tick;
        using difference_type = std::ptrdiff_t;

        Iterator() noexcept = default;
        Iterator(
            int step,
            int num_steps,
            int sim_hz,
            int inner_period,
            int outer_period,
            int estimation_period,
            int guidance_period
        ) noexcept
            : step_(step),
              num_steps_(num_steps),
              sim_hz_(sim_hz),
              inner_period_(inner_period),
              outer_period_(outer_period),
              estimation_period_(estimation_period),
              guidance_period_(guidance_period) {}

        [[nodiscard]] Tick operator*() const noexcept {
            return Tick{
                .step_index = step_,
                .sim_time_s = static_cast<double>(step_) / static_cast<double>(sim_hz_),
                .run_inner_loop = (step_ % inner_period_) == 0,
                .run_outer_loop = (step_ % outer_period_) == 0,
                .run_estimation = (step_ % estimation_period_) == 0,
                .run_guidance = (step_ % guidance_period_) == 0,
            };
        }

        Iterator& operator++() noexcept {
            ++step_;
            return *this;
        }

        void operator++(int) noexcept { ++(*this); }

        [[nodiscard]] bool operator==(Sentinel) const noexcept { return step_ >= num_steps_; }

    private:
        int step_ = 0;
        int num_steps_ = 0;
        int sim_hz_ = 1;
        int inner_period_ = 1;
        int outer_period_ = 1;
        int estimation_period_ = 1;
        int guidance_period_ = 1;
    };

    TickRange() noexcept = default;
    TickRange(
        int num_steps,
        int sim_hz,
        int inner_period,
        int outer_period,
        int estimation_period,
        int guidance_period
    ) noexcept
        : num_steps_(num_steps),
          sim_hz_(sim_hz),
          inner_period_(inner_period),
          outer_period_(outer_period),
          estimation_period_(estimation_period),
          guidance_period_(guidance_period) {}

    [[nodiscard]] Iterator begin() const noexcept {
        return Iterator(
            0,
            num_steps_,
            sim_hz_,
            inner_period_,
            outer_period_,
            estimation_period_,
            guidance_period_
        );
    }

    [[nodiscard]] Sentinel end() const noexcept { return {}; }

private:
    int num_steps_ = 0;
    int sim_hz_ = 1;
    int inner_period_ = 1;
    int outer_period_ = 1;
    int estimation_period_ = 1;
    int guidance_period_ = 1;
};

class MultiRateScheduler {
public:
    [[nodiscard]] static std::expected<MultiRateScheduler, common::PipelineError> create(
        int sim_hz,
        int inner_loop_hz,
        int outer_loop_hz,
        int estimation_hz,
        int guidance_hz
    );

    [[nodiscard]] int sim_hz() const noexcept { return sim_hz_; }

    [[nodiscard]] std::expected<TickRange, common::PipelineError> ticks(int num_steps) const;

    [[nodiscard]] std::expected<int, common::PipelineError> expected_tick_count(
        int num_steps, int rate_hz
    ) const;

private:
    MultiRateScheduler(
        int sim_hz,
        int inner_period,
        int outer_period,
        int estimation_period,
        int guidance_period
    ) noexcept
        : sim_hz_(sim_hz),
          inner_period_(inner_period),
          outer_period_(outer_period),
          estimation_period_(estimation_period),
          guidance_period_(guidance_period) {}

    int sim_hz_;
    int inner_period_;
    int outer_period_;
    int estimation_period_;
    int guidance_period_;
};

}  // namespace interceptor::pipeline
