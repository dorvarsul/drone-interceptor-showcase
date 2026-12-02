#pragma once

/// Concrete target-trajectory generators via `std::variant` + `std::visit` and
/// closed-loop reactive evader dynamics (Role 1).
///
/// Analytic / waypoint trajectories preserve zero-allocation evaluation inside the
/// 400 Hz hot loop:
/// - `StaticTrajectory`
/// - `LinearTrajectory`
/// - `SinusoidalTrajectory`
/// - `VaryingSpeedTrajectory`
/// - `ConstantTurnTrajectory` (coordinated turn / orbit / corkscrew)
/// - `StepJinkTrajectory` (fixed-capacity piecewise constant acceleration breaks)
/// - `FigureEightTrajectory` (Lissajous perimeter patrol)
/// - `DiveAttackTrajectory` (C1 approach + accelerating dive + terrain-skim flare)
/// - `WaypointTrajectory` (precomputed cubic Hermite or linear waypoint spline)
///
/// Closed-loop reactive evader:
/// - `ReactiveEvader` (stateful terminal-dodge target reacting to interceptor proximity)

#include <array>
#include <cmath>
#include <cstddef>
#include <expected>
#include <variant>
#include <vector>

#include <Eigen/Dense>

#include "interceptor/common/guards.hpp"

namespace interceptor::simulation {

class StaticTrajectory {
public:
    [[nodiscard]] static std::expected<StaticTrajectory, common::PipelineError> create(
        const Eigen::Vector3d& position_m
    );

    [[nodiscard]] Eigen::Vector3d position_at(double sim_time_s) const noexcept;
    [[nodiscard]] Eigen::Vector3d velocity_at(double sim_time_s) const noexcept;

private:
    explicit StaticTrajectory(const Eigen::Vector3d& position_m) noexcept : position_(position_m) {}
    Eigen::Vector3d position_;
};

class LinearTrajectory {
public:
    [[nodiscard]] static std::expected<LinearTrajectory, common::PipelineError> create(
        const Eigen::Vector3d& start_position_m,
        const Eigen::Vector3d& velocity_m_s
    );

    [[nodiscard]] Eigen::Vector3d position_at(double sim_time_s) const noexcept;
    [[nodiscard]] Eigen::Vector3d velocity_at(double sim_time_s) const noexcept;

private:
    LinearTrajectory(const Eigen::Vector3d& start_position_m, const Eigen::Vector3d& velocity_m_s) noexcept
        : p0_(start_position_m), v_(velocity_m_s) {}

    Eigen::Vector3d p0_;
    Eigen::Vector3d v_;
};

class SinusoidalTrajectory {
public:
    struct Fields {
        Eigen::Vector3d start_position_m;
        Eigen::Vector3d drift_velocity_m_s;
        Eigen::Vector3d amplitude_m;
        double frequency_hz;
        Eigen::Vector3d phase_rad = Eigen::Vector3d::Zero();
    };

    [[nodiscard]] static std::expected<SinusoidalTrajectory, common::PipelineError> create(
        const Fields& fields
    );

    [[nodiscard]] Eigen::Vector3d position_at(double sim_time_s) const noexcept;
    [[nodiscard]] Eigen::Vector3d velocity_at(double sim_time_s) const noexcept;

private:
    SinusoidalTrajectory(
        const Eigen::Vector3d& p0,
        const Eigen::Vector3d& v,
        const Eigen::Vector3d& amp,
        double omega,
        const Eigen::Vector3d& phase
    ) noexcept
        : p0_(p0), v_(v), amp_(amp), omega_(omega), phase_(phase) {}

    Eigen::Vector3d p0_;
    Eigen::Vector3d v_;
    Eigen::Vector3d amp_;
    double omega_;
    Eigen::Vector3d phase_;
};

class VaryingSpeedTrajectory {
public:
    struct Fields {
        Eigen::Vector3d start_position_m;
        Eigen::Vector3d heading;
        double initial_speed_m_s;
        double peak_speed_m_s;
        double ramp_duration_s;
    };

    [[nodiscard]] static std::expected<VaryingSpeedTrajectory, common::PipelineError> create(
        const Fields& fields
    );

    [[nodiscard]] Eigen::Vector3d position_at(double sim_time_s) const noexcept;
    [[nodiscard]] Eigen::Vector3d velocity_at(double sim_time_s) const noexcept;

private:
    VaryingSpeedTrajectory(
        const Eigen::Vector3d& p0,
        const Eigen::Vector3d& dir,
        double s0,
        double s_peak,
        double t_ramp
    ) noexcept
        : p0_(p0), dir_(dir), s0_(s0), s_peak_(s_peak), t_ramp_(t_ramp) {}

    [[nodiscard]] double distance_along(double t) const noexcept;
    [[nodiscard]] double speed_at(double t) const noexcept;

    Eigen::Vector3d p0_;
    Eigen::Vector3d dir_;
    double s0_;
    double s_peak_;
    double t_ramp_;
};

class ConstantTurnTrajectory {
public:
    struct Fields {
        Eigen::Vector3d start_position_m;
        Eigen::Vector3d initial_velocity_m_s;
        double turn_rate_rad_s;
        double vertical_accel_m_s2 = 0.0;
    };

    [[nodiscard]] static std::expected<ConstantTurnTrajectory, common::PipelineError> create(
        const Fields& fields
    );

    [[nodiscard]] Eigen::Vector3d position_at(double sim_time_s) const noexcept;
    [[nodiscard]] Eigen::Vector3d velocity_at(double sim_time_s) const noexcept;

private:
    ConstantTurnTrajectory(
        const Eigen::Vector3d& p0,
        const Eigen::Vector3d& v0,
        double omega,
        double az
    ) noexcept
        : p0_(p0), v0_(v0), omega_(omega), az_(az) {}

    Eigen::Vector3d p0_;
    Eigen::Vector3d v0_;
    double omega_;
    double az_;
};

class StepJinkTrajectory {
public:
    static constexpr std::size_t kMaxSegments = 16U;

    struct Segment {
        double duration_s = 1.0;
        Eigen::Vector3d accel_m_s2 = Eigen::Vector3d::Zero();
    };

    struct Fields {
        Eigen::Vector3d start_position_m;
        Eigen::Vector3d initial_velocity_m_s;
        std::vector<Segment> segments;
    };

    [[nodiscard]] static std::expected<StepJinkTrajectory, common::PipelineError> create(
        const Fields& fields
    );

    [[nodiscard]] Eigen::Vector3d position_at(double sim_time_s) const noexcept;
    [[nodiscard]] Eigen::Vector3d velocity_at(double sim_time_s) const noexcept;

private:
    StepJinkTrajectory() noexcept = default;

    Eigen::Vector3d p0_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d v0_{Eigen::Vector3d::Zero()};
    std::array<Segment, kMaxSegments> segments_{};
    std::array<double, kMaxSegments> seg_start_times_{};
    std::array<Eigen::Vector3d, kMaxSegments> seg_start_pos_{};
    std::array<Eigen::Vector3d, kMaxSegments> seg_start_vel_{};
    std::size_t num_segments_{0U};
    double end_time_s_{0.0};
    Eigen::Vector3d end_pos_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d end_vel_{Eigen::Vector3d::Zero()};
};

class FigureEightTrajectory {
public:
    struct Fields {
        Eigen::Vector3d start_position_m;
        Eigen::Vector3d drift_velocity_m_s = Eigen::Vector3d::Zero();
        Eigen::Vector3d amplitude_m;
        double frequency_hz;
        double yaw_rad = 0.0;
        double phase_rad = 0.0;
    };

    [[nodiscard]] static std::expected<FigureEightTrajectory, common::PipelineError> create(
        const Fields& fields
    );

    [[nodiscard]] Eigen::Vector3d position_at(double sim_time_s) const noexcept;
    [[nodiscard]] Eigen::Vector3d velocity_at(double sim_time_s) const noexcept;

private:
    FigureEightTrajectory(
        const Eigen::Vector3d& p0,
        const Eigen::Vector3d& drift,
        const Eigen::Vector3d& amp,
        double omega,
        double yaw_rad,
        double phase_rad,
        const Eigen::Vector3d& origin_offset_world
    ) noexcept
        : p0_(p0),
          drift_(drift),
          amp_(amp),
          omega_(omega),
          cos_yaw_(std::cos(yaw_rad)),
          sin_yaw_(std::sin(yaw_rad)),
          phase_rad_(phase_rad),
          origin_offset_world_(origin_offset_world) {}

    [[nodiscard]] Eigen::Vector3d rotate_yaw(const Eigen::Vector3d& local) const noexcept;

    Eigen::Vector3d p0_;
    Eigen::Vector3d drift_;
    Eigen::Vector3d amp_;
    double omega_;
    double cos_yaw_;
    double sin_yaw_;
    double phase_rad_;
    Eigen::Vector3d origin_offset_world_;
};

class DiveAttackTrajectory {
public:
    struct Fields {
        Eigen::Vector3d start_position_m;
        Eigen::Vector3d approach_velocity_m_s;
        double pull_over_time_s = 0.5;
        double dive_duration_s = 2.0;
        double floor_altitude_m = 0.6;
        double terminal_speed_m_s = -1.0;  // < 0 keeps initial horizontal speed
    };

    [[nodiscard]] static std::expected<DiveAttackTrajectory, common::PipelineError> create(
        const Fields& fields
    );

    [[nodiscard]] Eigen::Vector3d position_at(double sim_time_s) const noexcept;
    [[nodiscard]] Eigen::Vector3d velocity_at(double sim_time_s) const noexcept;

private:
    DiveAttackTrajectory(
        const Eigen::Vector3d& p0,
        const Eigen::Vector3d& v0,
        double t1,
        double dive_duration_s,
        double z1,
        double floor_z,
        const Eigen::Vector2d& vh0,
        const Eigen::Vector2d& vh_term
    ) noexcept
        : p0_(p0),
          v0_(v0),
          t1_(t1),
          dive_duration_s_(dive_duration_s),
          z1_(z1),
          floor_z_(floor_z),
          vh0_(vh0),
          vh_term_(vh_term) {}

    Eigen::Vector3d p0_;
    Eigen::Vector3d v0_;
    double t1_;
    double dive_duration_s_;
    double z1_;
    double floor_z_;
    Eigen::Vector2d vh0_;
    Eigen::Vector2d vh_term_;
};

class WaypointTrajectory {
public:
    struct Waypoint {
        double time_s = 0.0;
        Eigen::Vector3d position_m = Eigen::Vector3d::Zero();
    };

    struct Fields {
        std::vector<Waypoint> waypoints;
        bool smooth = true;
        bool hold_at_end = true;
    };

    [[nodiscard]] static std::expected<WaypointTrajectory, common::PipelineError> create(
        const Fields& fields
    );

    [[nodiscard]] Eigen::Vector3d position_at(double sim_time_s) const noexcept;
    [[nodiscard]] Eigen::Vector3d velocity_at(double sim_time_s) const noexcept;

    [[nodiscard]] std::size_t size() const noexcept { return times_s_.size(); }

private:
    WaypointTrajectory() = default;

    std::vector<double> times_s_{};
    std::vector<Eigen::Vector3d> positions_m_{};
    std::vector<Eigen::Vector3d> tangents_m_s_{};
    bool smooth_{true};
    bool hold_at_end_{true};
};

class ReactiveEvader {
public:
    struct Config {
        Eigen::Vector3d start_position_m = Eigen::Vector3d::Zero();
        Eigen::Vector3d initial_velocity_m_s = Eigen::Vector3d::Zero();
        double trigger_range_m = 6.5;
        double max_evasive_accel_m_s2 = 7.5;
        double max_speed_m_s = 14.0;
        double min_altitude_m = 0.8;
        double break_direction_sign = 1.0;  // +1 left or -1 right horizontal break
        double climb_bias = 0.25;
    };

    [[nodiscard]] static std::expected<ReactiveEvader, common::PipelineError> create(
        const Config& cfg
    );

    void reset() noexcept;

    [[nodiscard]] std::expected<void, common::PipelineError> step(
        const Eigen::Vector3d& interceptor_position_m, double dt_s
    );

    [[nodiscard]] const Eigen::Vector3d& position_m() const noexcept { return position_m_; }
    [[nodiscard]] const Eigen::Vector3d& velocity_m_s() const noexcept { return velocity_m_s_; }
    [[nodiscard]] bool evading() const noexcept { return evading_; }
    [[nodiscard]] const Config& config() const noexcept { return cfg_; }

private:
    explicit ReactiveEvader(const Config& cfg) noexcept
        : cfg_(cfg), position_m_(cfg.start_position_m), velocity_m_s_(cfg.initial_velocity_m_s) {}

    Config cfg_{};
    Eigen::Vector3d position_m_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d velocity_m_s_{Eigen::Vector3d::Zero()};
    bool evading_{false};
};

using TargetTrajectory = std::variant<
    StaticTrajectory,
    LinearTrajectory,
    SinusoidalTrajectory,
    VaryingSpeedTrajectory,
    ConstantTurnTrajectory,
    StepJinkTrajectory,
    FigureEightTrajectory,
    DiveAttackTrajectory,
    WaypointTrajectory
>;

/// World-frame target position [m] at `sim_time_s` via `std::visit`.
[[nodiscard]] Eigen::Vector3d position_at(
    const TargetTrajectory& trajectory, double sim_time_s
) noexcept;

/// World-frame target velocity [m/s] at `sim_time_s` via `std::visit`.
[[nodiscard]] Eigen::Vector3d velocity_at(
    const TargetTrajectory& trajectory, double sim_time_s
) noexcept;

}  // namespace interceptor::simulation
