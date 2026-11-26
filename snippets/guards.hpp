#pragma once

/// Fail-loud guards shared by every layer.
///
/// NaN/Inf, out-of-range states, and configuration errors fail explicitly via
/// `std::expected<T, PipelineError>` rather than propagating silently.

#include <cmath>
#include <expected>
#include <format>
#include <string>
#include <string_view>

#include <Eigen/Dense>

namespace interceptor::common {

enum class ErrorKind {
    NumericalInstability,
    ContractViolation,
    ConfigError,
};

struct PipelineError {
    ErrorKind kind;
    std::string message;

    [[nodiscard]] static PipelineError numerical(std::string msg) {
        return PipelineError{ErrorKind::NumericalInstability, std::move(msg)};
    }

    [[nodiscard]] static PipelineError contract(std::string msg) {
        return PipelineError{ErrorKind::ContractViolation, std::move(msg)};
    }

    [[nodiscard]] static PipelineError config(std::string msg) {
        return PipelineError{ErrorKind::ConfigError, std::move(msg)};
    }
};

/// Verify scalar finiteness (rejects NaN and +/-Inf).
[[nodiscard]] inline std::expected<double, PipelineError> ensure_finite(
    std::string_view name, double value
) {
    if (!std::isfinite(value)) {
        return std::unexpected(PipelineError::numerical(
            std::format("'{}' contains non-finite value (NaN/Inf): {}", name, value)
        ));
    }
    return value;
}

/// Verify every coefficient in an Eigen matrix/vector is finite.
template <typename Derived>
[[nodiscard]] inline std::expected<void, PipelineError> ensure_finite(
    std::string_view name, const Eigen::MatrixBase<Derived>& mat
) {
    if (!mat.allFinite()) {
        return std::unexpected(PipelineError::numerical(
            std::format("'{}' contains non-finite values (NaN/Inf)", name)
        ));
    }
    return {};
}

/// Verify scalar finiteness and inclusive range [low, high].
[[nodiscard]] inline std::expected<double, PipelineError> ensure_in_range(
    std::string_view name, double value, double low, double high
) {
    if (!std::isfinite(value)) {
        return std::unexpected(PipelineError::numerical(
            std::format("'{}' contains non-finite value (NaN/Inf): {}", name, value)
        ));
    }
    if (value < low || value > high) {
        return std::unexpected(PipelineError::contract(
            std::format("'{}' = {} is outside the valid range [{}, {}].", name, value, low, high)
        ));
    }
    return value;
}

}  // namespace interceptor::common
