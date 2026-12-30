#pragma once

#include <toml++/toml.hpp>

#include "steps/initialize_workflow.hpp"
#include "types/database_types.hpp"
#include "types/io.hpp"

namespace reprojection::application {

toml::table RunCalibration(steps::CalibrationContext const& context, ImageInputs const& image_inputs,
                           std::optional<ImuInput> const& imu_input, SqlitePtr const db);

std::vector<CamStageIds> CamStages(steps::CalibrationContext const& context, StepId const& target_info_id,
                                   ImageInputs const& image_inputs, SqlitePtr const db);

}  // namespace reprojection::application