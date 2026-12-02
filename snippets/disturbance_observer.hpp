#pragma once

/// Outer-loop acceleration disturbance observer (DOB, Role 4).
///
/// Estimates unmodeled external world acceleration disturbances (crosswind, gusts, mass/thrust
/// mismatch) by low-pass filtering (a_observed_world - a_modeled_world) with conditional
/// saturation anti-windup and zero heap allocations.

#include <expected>

#include <Eigen/Dense>

#include "interceptor/common/guards.hpp"

namespace interceptor::control {

struct DisturbanceObserverConfig {
    bool enabled = true;
    double time_constant_s = 0.35;
    double gain = 1.0;
    double max_disturbance_m_s2 = 8.0;
};

class DisturbanceObserver {
public:
    DisturbanceObserver() noexcept = default;

    [[nodiscard]] static std::expected<DisturbanceObserver, common::PipelineError> create(
        const DisturbanceObserverConfig& cfg = {}
    );

    void reset() noexcept {
        disturbance_m_s2_.setZero();
        initialized_ = false;
    }

    [[nodiscard]] std::expected<Eigen::Vector3d, common::PipelineError> update(
        const Eigen::Vector3d& observed_accel_world_m_s2,
        const Eigen::Vector3d& modeled_accel_world_m_s2,
        double dt_s,
        bool actuator_saturated
    );

    [[nodiscard]] bool is_enabled() const noexcept { return cfg_.enabled; }
    [[nodiscard]] const Eigen::Vector3d& disturbance_world_m_s2() const noexcept {
        return disturbance_m_s2_;
    }
    [[nodiscard]] const DisturbanceObserverConfig& config() const noexcept { return cfg_; }

private:
    explicit DisturbanceObserver(const DisturbanceObserverConfig& cfg) noexcept : cfg_(cfg) {}

    DisturbanceObserverConfig cfg_{};
    Eigen::Vector3d disturbance_m_s2_{Eigen::Vector3d::Zero()};
    bool initialized_{false};
};

}  // namespace interceptor::control
