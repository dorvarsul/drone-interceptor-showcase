#pragma once

/// Velocity-aided closed-loop SO(3) attitude & gyro-bias complementary observer (Role 2).
///
/// Propagates body attitude using strapdown IMU specific force and gyroscope rates while
/// fusing low-rate world-velocity measurements (and optional magnetometer yaw) via an exact
/// analytical PI complementary filter:
///   err_world = (f_world_hat x (v_meas - v_hat)) / max(||f_world_hat||^2, g^2)
/// eliminating unbounded open-loop gyro drift without leaking ground-truth orientation.

#include <expected>

#include <Eigen/Dense>

#include "interceptor/common/guards.hpp"
#include "interceptor/config/constants.hpp"

namespace interceptor::estimation {

struct AttitudeObserverConfig {
    double kp_velocity = 6.0;
    double kp_attitude = 12.0;
    double ki_gyro_bias = 8.0;
    double kp_mag_yaw = 1.0;
    double max_gyro_bias_rad_s = 0.25;
};

class AttitudeObserver {
public:
    AttitudeObserver() noexcept = default;

    [[nodiscard]] static std::expected<AttitudeObserver, common::PipelineError> create(
        const AttitudeObserverConfig& cfg = {}
    );

    void reset(
        const Eigen::Quaterniond& initial_q_world_from_body = Eigen::Quaterniond::Identity(),
        const Eigen::Vector3d& initial_velocity_m_s = Eigen::Vector3d::Zero()
    ) noexcept;

    [[nodiscard]] std::expected<void, common::PipelineError> propagate_imu(
        const Eigen::Vector3d& specific_force_body_m_s2,
        const Eigen::Vector3d& gyro_body_rad_s,
        double dt_s
    );

    [[nodiscard]] std::expected<void, common::PipelineError> update_velocity(
        const Eigen::Vector3d& measured_velocity_world_m_s,
        const Eigen::Vector3d& last_specific_force_body_m_s2
    );

    [[nodiscard]] std::expected<void, common::PipelineError> update_yaw(
        double measured_yaw_rad
    );

    [[nodiscard]] bool initialized() const noexcept { return initialized_; }
    [[nodiscard]] const Eigen::Quaterniond& attitude_q() const noexcept { return q_; }
    [[nodiscard]] const Eigen::Vector3d& velocity_m_s() const noexcept { return v_; }
    [[nodiscard]] const Eigen::Vector3d& gyro_bias_rad_s() const noexcept { return gyro_bias_; }
    [[nodiscard]] const AttitudeObserverConfig& config() const noexcept { return cfg_; }

private:
    explicit AttitudeObserver(const AttitudeObserverConfig& cfg) noexcept : cfg_(cfg) {}

    AttitudeObserverConfig cfg_{};
    Eigen::Quaterniond q_{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d v_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d gyro_bias_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d last_tilt_err_body_{Eigen::Vector3d::Zero()};
    double last_yaw_err_rad_{0.0};
    double time_since_vel_update_s_{0.0};
    bool initialized_{false};
};

}  // namespace interceptor::estimation
