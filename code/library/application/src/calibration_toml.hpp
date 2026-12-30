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

// TODO(Jack): Finalize which intrinsics/extrinsics get exported depending on the workflow type.
toml::table CalibrationToml(steps::CalibrationContext const& context, std::vector<CamStageIds> const& cam_stages,
                            std::vector<ExtrinsicResult> const& extrinsics, SqlitePtr db);

}  // namespace reprojection::application
