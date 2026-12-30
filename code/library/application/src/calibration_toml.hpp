#pragma once

#include <vector>

#include <toml++/toml.hpp>

#include "steps/initialize_workflow.hpp"
#include "types/database_types.hpp"
#include "types/io.hpp"

namespace reprojection::application {

// The step is stored along with the sensor pair so that we know which result in the database it was loaded from.
struct ExtrinsicResult {
    StepId step_id;
    AssetId frame_a;
    AssetId frame_b;
};

// Collects the final intrinsics and extrinsics of a calibration into the toml table that we give to the user.
toml::table CalibrationToml(steps::CalibrationContext const& context, std::vector<CamStageIds> const& cam_stages,
                            std::vector<ExtrinsicResult> const& extrinsics, SqlitePtr db);

}  // namespace reprojection::application
