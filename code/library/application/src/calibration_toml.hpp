#pragma once

#include <toml++/toml.hpp>

#include "steps/initialize_workflow.hpp"
#include "types/io.hpp"

namespace reprojection::application {

// Exports the result of the last step of the workflow. The step is looked up in the workflow itself, so this never uses
// a step that belongs to another workflow.
toml::table CalibrationToml(steps::CalibrationContext const& context, SqlitePtr db);

}  // namespace reprojection::application
