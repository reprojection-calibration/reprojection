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
    fs::path toml_path;
};

struct Sensors {
    std::vector<std::string> camera_names;
    std::optional<std::string> imu_name;
};

std::optional<AppArgs> ParseArgs(int const argc, char const* const argv[]);

Sensors ParseSensors(toml::table const& cfg_table);

// Returns the calibrated intrinsics and extrinsics, use SaveToml() to write them to a file.
toml::table Calibrate(toml::table const& cfg_table, ImageInputs const& image_inputs,
                      std::optional<ImuInput> const& imu_input, SqlitePtr db);

void SaveToml(toml::table const& table, fs::path const& path);

struct SelectedTarget {
    std::int64_t asset_id;
    std::int64_t target_info_step_id;
};

// NOTE(Jack): When calibrating from pre-extracted features, the calling application explicitly selects the camera asset
// and existing database steps to use. This avoids us having to implement some logic to "discover" this. Particularly
// relevant while I believe there can be multiple feature extractions for a single camera.
// TODO(Jack): For now we use a generic `int64` type for both an asset id and a step id, which internally are
// represented by their own types actually. This limits the number of types we expose to the downstream user, but means
// that we need to handle the conversion logic internally. Maybe we can streamline this? Not 100% sure either way.
struct SelectedCamera {
    std::int64_t asset_id;
    std::int64_t camera_info_step_id;
    std::int64_t feature_extraction_step_id;
};

struct SelectedImu {
    std::int64_t asset_id;
    std::int64_t imu_data_step_id;
};

struct SelectedCalibration {
    SelectedTarget target;
    // NOTE(Jack): We use the sensor name as the map key, just like we do/did in the ROS applications.
    std::map<std::string, SelectedCamera> cameras;
    std::optional<SelectedImu> imu;
};

// TODO(Jack): Add imu calibration.
toml::table CalibrateFromFeatures(toml::table const& cfg_table, SelectedCalibration const& selection, SqlitePtr db);

}  // namespace reprojection::application
