#pragma once

#include "legged_common/Types.hpp"
#include "legged_common/Validation.hpp"

#include <span>

namespace wql {

    struct TerrainPlaneFitParameters {
        double minimum_spread_m2{1.0e-8};
        double maximum_flatness_ratio{0.1};
        double minimum_up_alignment{1.0e-6};
        Vector3 world_up_W{Vector3::UnitZ()};

        [[nodiscard]] bool isValid() const noexcept;
    };

    struct TerrainPlaneFitResult {
        ValidationResult status{};
        Plane plane{};
        Vector3 eigenvalues{Vector3::Zero()};

        [[nodiscard]] explicit operator bool() const noexcept {
            return static_cast<bool>(status);
        }
    };

    [[nodiscard]] TerrainPlaneFitResult fitTerrainPlane(
        std::span<const Vector3> points_W,
        const TerrainPlaneFitParameters& parameters = {});

} // namespace wql