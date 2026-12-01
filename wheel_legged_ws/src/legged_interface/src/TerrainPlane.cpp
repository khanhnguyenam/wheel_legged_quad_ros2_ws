#include "legged_interface/TerrainPlane.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>

namespace wql {

    bool TerrainPlaneFitParameters::isValid() const noexcept {
        return std::isfinite(minimum_spread_m2)
            && minimum_spread_m2 > 0.0
            && std::isfinite(maximum_flatness_ratio)
            && maximum_flatness_ratio >= 0.0
            && maximum_flatness_ratio < 1.0
            && std::isfinite(minimum_up_alignment)
            && minimum_up_alignment > 0.0
            && minimum_up_alignment < 1.0
            && world_up_W.allFinite()
            && std::isfinite(world_up_W.norm())
            && world_up_W.norm() > 0.0;
    }

    TerrainPlaneFitResult fitTerrainPlane(
        std::span<const Vector3> points_W,
        const TerrainPlaneFitParameters& parameters) {

        TerrainPlaneFitResult result{};

        if (!parameters.isValid()) {
            result.status = ValidationResult::failure(
                "Invalid terrain-plane fitting parameters.");
            return result;
        }

        if (points_W.size() < 3) {
            result.status = ValidationResult::failure(
                "At least three contact points are required.");
            return result;
        }

        // centroid = mean(points)
        Vector3 centroid_W = Vector3::Zero();
        for (const Vector3& point : points_W) {
            if (!point.allFinite()) {
                result.status = ValidationResult::failure(
                    "Contact point contains non-finite values.");
                return result;
            }
            centroid_W += point;
        }
        centroid_W /= static_cast<double>(points_W.size());

        if (!centroid_W.allFinite()) {
            result.status = ValidationResult::failure(
                "Contact-point centroid is non-finite.");
            return result;
        }

        // C = Σ (p-centroid)(p-centroid)^T
        Matrix3 covariance = Matrix3::Zero();
        for (const Vector3& point : points_W) {
            const Vector3 delta = point - centroid_W;
            covariance.noalias() += delta * delta.transpose();
        }
        covariance /= static_cast<double>(points_W.size());

        if (!covariance.allFinite()) {
            result.status = ValidationResult::failure(
                "Contact-point covariance is non-finite.");
            return result;
        }

        const Eigen::SelfAdjointEigenSolver<Matrix3> solver(covariance);
        if (solver.info() != Eigen::Success) {
            result.status = ValidationResult::failure(
                "Terrain-plane eigendecomposition failed.");
            return result;
        }

        result.eigenvalues = solver.eigenvalues();

        // Eigenvalues are sorted increasingly. A plane requires two
        // independent directions: lambda_1 and lambda_2 must be nonzero.
        if (result.eigenvalues.y() < parameters.minimum_spread_m2) {
            result.status = ValidationResult::failure(
                "Contact points are collinear or coincident.");
            return result;
        }

        const double flatness_ratio = std::max(0.0, result.eigenvalues.x()) / result.eigenvalues.y();
        if (flatness_ratio > parameters.maximum_flatness_ratio) {
            result.status = ValidationResult::failure(
                "Contact points do not describe a sufficiently flat plane.");
            return result;
        }

        Vector3 normal_W = solver.eigenvectors().col(0);
        const Vector3 up_W = parameters.world_up_W.normalized();
        const double up_alignment = normal_W.dot(up_W);

        if (std::abs(up_alignment) < parameters.minimum_up_alignment) {
            result.status = ValidationResult::failure(
                "Terrain normal is nearly perpendicular to world-up.");
            return result;
        }

        if (up_alignment < 0.0) {
            normal_W = -normal_W;
        }

        result.plane.point_W = centroid_W;
        result.plane.normal_W = normal_W;
        result.plane.valid = true;
        result.status = ValidationResult::success();
        return result;
    }

} // namespace wql
