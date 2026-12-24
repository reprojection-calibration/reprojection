#pragma once

#include <ceres/solver.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <vector>

#include "config/config_parse.hpp"
#include "logging/logging.hpp"
#include "optimization/bundle_adjustment.hpp"
#include "transforms/rig_state.hpp"
#include "types/database_types.hpp"
#include "types/transform_types.hpp"

// NOTE(Jack): The JSON library finds these to_json() functions by itself when one of our types is put into a log
// message, but only if they are in the same namespace as the type. For a type from another library (ex. ceres) we have
// to specialize nlohmann::adl_serializer instead. See https://json.nlohmann.me/features/arbitrary_types/

namespace reprojection::logging {

// Rounding keeps the log readable. The full precision values are in the database.
inline double Round(double const value, int const decimals = 3) {
    double const scale{std::pow(10.0, decimals)};

    return std::round(value * scale) / scale;
}

template <typename Derived>
std::vector<double> Round(Eigen::DenseBase<Derived> const& values, int const decimals = 3) {
    std::vector<double> rounded(values.size());
    std::ranges::transform(values.derived(), std::begin(rounded),
                           [decimals](double const value) { return Round(value, decimals); });

    return rounded;
}  // LCOV_EXCL_LINE

// NOTE(Jack): The optimization often changes the extrinsics by less than three decimals.
constexpr int extrinsic_decimals{6};

}  // namespace reprojection::logging

namespace reprojection {

// WARN(Jack): The JSON library calls to_json(json, value), so here the mutable argument has to come first.
// WARN(Jack): nlohmann/json calls the to_json() functions, which cppcheck cannot see. It only reports the first one, so
// this has to stay on the first to_json() in the file.
// cppcheck-suppress unusedFunction
inline void to_json(logging::Json& json, Extrinsic const& extrinsic) {
    json = {{"frame_a", extrinsic.frame_a.value},
            {"frame_b", extrinsic.frame_b.value},
            {"se3_a_b", logging::Round(extrinsic.se3_a_b, logging::extrinsic_decimals)}};
}

inline void to_json(logging::Json& json, CameraState const& state) {
    json = {{"intrinsic", logging::Round(state.intrinsic.value)},  // LCOV_EXCL_LINE
            {"extrinsic", logging::Round(state.extrinsic, logging::extrinsic_decimals)}};
}

inline void to_json(logging::Json& json, Asset<config::Config::Camera> const& camera) {
    json = {{"sensor_name", camera.config.sensor_name}, {"asset_id", camera.id.value}};
}

inline void to_json(logging::Json& json, Asset<config::Config::Imu> const& imu) {
    json = {{"sensor_name", imu.config.sensor_name}, {"asset_id", imu.id.value}};
}

}  // namespace reprojection

namespace reprojection::transforms {

inline void to_json(logging::Json& json, RigState const& state) {
    json = {{"rig_frame_asset_id", state.rig_frame_asset_id.value},
            {"num_poses", std::size(state.poses)},
            {"extrinsics", state.extrinsics.Values()}};
}

}  // namespace reprojection::transforms

namespace reprojection::optimization {

inline void to_json(logging::Json& json, BundleAdjustment::Problem const& problem) {
    logging::Json cameras(logging::Json::array());
    for (auto const& [camera_id, camera] : problem.cameras) {
        cameras.push_back({{"asset_id", camera_id.value},
                           {"camera_model", ToString(camera.camera_info.camera_model)},  // LCOV_EXCL_LINE
                           {"state", camera.state},
                           {"optimize_intrinsic", camera.options.optimize_intrinsic},
                           {"optimize_extrinsic", camera.options.optimize_extrinsic}});
    }

    json = {{"rig_frame_asset_id", problem.rig.asset_id.value},
            {"num_rig_poses", std::size(problem.rig.frames)},
            {"num_observations", std::size(problem.observations)},
            {"cameras", cameras}};
}

inline void to_json(logging::Json& json, BundleAdjustment::Result const& result) {
    logging::Json camera_states(logging::Json::array());
    for (auto const& [camera_id, camera_state] : result.camera_states) {
        camera_states.push_back({{"asset_id", camera_id.value}, {"state", camera_state}});
    }

    json = {{"rig_frame_asset_id", result.rig.asset_id.value},
            {"num_poses", std::size(result.rig.frames)},
            {"camera_states", camera_states}};
}

}  // namespace reprojection::optimization

template <>
struct nlohmann::adl_serializer<ceres::Solver::Summary> {
    static void to_json(reprojection::logging::Json& json, ceres::Solver::Summary const& summary) {
        json = {{"initial_cost", reprojection::logging::Round(summary.initial_cost)},
                {"final_cost", reprojection::logging::Round(summary.final_cost)},
                {"num_successful_steps", summary.num_successful_steps},
                {"num_unsuccessful_steps", summary.num_unsuccessful_steps},
                {"num_threads_given", summary.num_threads_given},
                {"num_threads_used", summary.num_threads_used},
                {"msg", summary.message}};
    }
};
