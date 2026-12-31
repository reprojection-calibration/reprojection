#pragma once

#include <map>
#include <optional>

#include "optimization/bundle_adjustment.hpp"
#include "types/database_types.hpp"
#include "types/io.hpp"
#include "types/transform_types.hpp"

namespace reprojection::steps {

// Writes everything a step knows about the rig: the poses, the camera intrinsics and extrinsics, and the reprojection
// errors. Every step that calculates rig poses writes its result with this function, even the parts it keeps constant,
// so that the result of a single step is always complete.
//
// The imu is not part of the bundle adjustment problem, therefore its extrinsic is passed separately.
void WriteRigResult(SqlitePtr db, StepId step_id, std::map<AssetId, StepId> const& target_ids,
                    optimization::BundleAdjustment::Problem const& solution,
                    std::optional<Extrinsic> const& extrinsic_imu_rig = std::nullopt);

}  // namespace reprojection::steps
