#pragma once

#include <vector>

#include <toml++/toml.hpp>

#include "steps/initialize_workflow.hpp"
#include "types/database_types.hpp"
#include "types/io.hpp"

namespace reprojection::application {

struct ExtrinsicResult {
    StepId step_id;
    AssetId frame_a;
    AssetId frame_b;
};

// NOTE(Jack): Which results are exported depends on the workflow type:
//
//      1) Mono - the intrinsics from the bundle adjustment
//      2) Stereo - also the camera extrinsics from the stereo rig optimization
//      3) Visual-inertial - also the imu extrinsic from the visual-inertial optimization (camera extrinsics only if
//         there is more than one camera)
toml::table CalibrationToml(steps::CalibrationContext const& context, std::vector<CamStageIds> const& cam_stages,
                            std::vector<ExtrinsicResult> const& extrinsics, SqlitePtr db);

}  // namespace reprojection::application
