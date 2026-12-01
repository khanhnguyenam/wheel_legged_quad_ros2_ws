#pragma once

#include "legged_common/Types.hpp"

#include <Eigen/Eigenvalues>

#include <cmath>
#include <optional>

namespace wql {

    template <typename Derived>
    [[nodiscard]] bool isFinite(const Eigen::MatrixBase<Derived>& value) noexcept {
        return value.allFinite();
    }

    [[nodiscard]] inline bool isFinite(const double value) noexcept {
        return std::isfinite(value);
    }

    [[nodiscard]] inline Matrix3 skew(const Vector3& vector) {
        Matrix3 result;

        result << 0.0, -vector.z(), vector.y(),
                  vector.z(), 0.0, -vector.x(),
                  -vector.y(), vector.x(), 0.0;

        return result;
    }

    [[nodiscard]] inline std::optional<Vector3> safeNormalize(const Vector3& vector, const double minimum_norm) {
        if (!vector.allFinite() || !std::isfinite(minimum_norm) || minimum_norm <= 0.0) {
            return std::nullopt;
        }

        const double norm = vector.norm();
        if (!std::isfinite(norm) || norm < minimum_norm) {
            return std::nullopt;
        }

        return vector / norm;
    }

    [[nodiscard]] inline bool isApproxSymmetric(const MatrixX& matrix, const double tolerance) {
        if (matrix.rows() == 0 || matrix.rows() != matrix.cols()
            || !matrix.allFinite() || !std::isfinite(tolerance)
            || tolerance < 0.0) {
            return false;
        }

        return (matrix - matrix.transpose()).norm() <= tolerance;
    }

    [[nodiscard]] inline bool isPositiveSemidefinite(const MatrixX& matrix, const double symmetry_tolerance, const double eigenvalue_tolerance) {
        if (!isApproxSymmetric(matrix, symmetry_tolerance) || !std::isfinite(eigenvalue_tolerance) || eigenvalue_tolerance < 0.0) {
            return false;
        }

        const MatrixX symmetric_matrix = 0.5 * (matrix + matrix.transpose());
        Eigen::SelfAdjointEigenSolver<MatrixX> solver(symmetric_matrix, Eigen::EigenvaluesOnly);
        if (solver.info() != Eigen::Success) {
            return false;
        }

        return solver.eigenvalues().minCoeff() >= -eigenvalue_tolerance;
    }

} // namespace wql