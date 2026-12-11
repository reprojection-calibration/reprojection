#pragma once

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>

#include <toml++/toml.hpp>

#include "types/io.hpp"

namespace reprojection::application {

namespace fs = std::filesystem;

struct AppArgs {
    fs::path data_path;
    toml::table config;
    SqlitePtr db;
};

struct Sensors {
    std::vector<std::string> camera_names;
    std::optional<std::string> imu_name;
};

std::optional<AppArgs> ParseArgs(int const argc, char const* const argv[]);

Sensors ParseSensors(toml::table const& cfg_table);

void Calibrate(toml::table const& cfg_table, ImageInputs const& image_inputs, std::optional<ImuInput> const& imu_input,
               SqlitePtr db);

// TODO(Jack): Better naming!
struct PreparedCameraInput {
    int64_t asset_id;
    int64_t camera_info_id;
    int64_t feature_extraction_id;
};

// TODO(Jack): Better naming!
struct PreparedCalibrationInputs {
    int64_t target_info_id;
    std::map<std::string, PreparedCameraInput> cameras;
};

// TODO(Jack): Better naming!
// TODO(Jack): Add imu calibration!
void CalibrateFromFeatures(toml::table const& cfg_table, PreparedCalibrationInputs const& inputs, SqlitePtr db);

}  // namespace reprojection::application
