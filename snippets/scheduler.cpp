#include "interceptor/pipeline/scheduler.hpp"

#include <format>
#include <string_view>

namespace interceptor::pipeline {

namespace {

std::expected<int, common::PipelineError> compute_period(
    int sim_hz, std::string_view name, int rate_hz
) {
    if (rate_hz <= 0) {
        return std::unexpected(common::PipelineError::config(
            std::format("{} must be positive, got {}.", name, rate_hz)
        ));
    }
    if (rate_hz > sim_hz) {
        return std::unexpected(common::PipelineError::config(std::format(
            "{}={} Hz exceeds sim_hz={} Hz; a loop cannot run faster than the physics step.",
            name,
            rate_hz,
            sim_hz
        )));
    }
    if (sim_hz % rate_hz != 0) {
        return std::unexpected(common::PipelineError::config(std::format(
            "sim_hz={} is not an integer multiple of {}={}; this would cause timing drift.",
            sim_hz,
            name,
            rate_hz
        )));
    }
    return sim_hz / rate_hz;
}

}  // namespace

std::expected<MultiRateScheduler, common::PipelineError> MultiRateScheduler::create(
    int sim_hz,
    int inner_loop_hz,
    int outer_loop_hz,
    int estimation_hz,
    int guidance_hz
) {
    if (sim_hz <= 0) {
        return std::unexpected(
            common::PipelineError::config(std::format("sim_hz must be positive, got {}.", sim_hz))
        );
    }
    const auto inner_p = compute_period(sim_hz, "inner_loop_hz", inner_loop_hz);
    if (!inner_p) return std::unexpected(inner_p.error());
    const auto outer_p = compute_period(sim_hz, "outer_loop_hz", outer_loop_hz);
    if (!outer_p) return std::unexpected(outer_p.error());
    const auto est_p = compute_period(sim_hz, "estimation_hz", estimation_hz);
    if (!est_p) return std::unexpected(est_p.error());
    const auto guid_p = compute_period(sim_hz, "guidance_hz", guidance_hz);
    if (!guid_p) return std::unexpected(guid_p.error());

    return MultiRateScheduler(sim_hz, *inner_p, *outer_p, *est_p, *guid_p);
}

std::expected<TickRange, common::PipelineError> MultiRateScheduler::ticks(int num_steps) const {
    if (num_steps < 0) {
        return std::unexpected(common::PipelineError::contract(
            std::format("num_steps must be non-negative, got {}.", num_steps)
        ));
    }
    return TickRange(
        num_steps, sim_hz_, inner_period_, outer_period_, estimation_period_, guidance_period_
    );
}

std::expected<int, common::PipelineError> MultiRateScheduler::expected_tick_count(
    int num_steps, int rate_hz
) const {
    if (num_steps < 0) {
        return std::unexpected(common::PipelineError::contract(
            std::format("num_steps must be non-negative, got {}.", num_steps)
        ));
    }
    const auto period = compute_period(sim_hz_, "rate_hz", rate_hz);
    if (!period) {
        return std::unexpected(period.error());
    }
    if (num_steps == 0) {
        return 0;
    }
    return (num_steps - 1) / (*period) + 1;
}

}  // namespace interceptor::pipeline
