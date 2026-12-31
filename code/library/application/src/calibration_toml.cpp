#include "calibration_toml.hpp"

#include <format>
#include <map>
#include <string>

#include "database/calib_db.hpp"
#include "geometry/lie.hpp"

namespace reprojection::application {

namespace {

toml::table IntrinsicToml(Asset<config::Config::Camera> const& camera, CamStageIds const& cam_stage,
                          SqlitePtr const db) {
    CameraInfo const camera_info{
        database::CameraInfoSelect(db.get(), cam_stage.camera_info_id, cam_stage.asset_id).value()};
    // WARN(Jack): here we are hardcoding the use of the bundle adjustment step, this might not be the correct long term
    // solution. Ideally we should take the value from the last full optimization point, either the stereo calibration,
    // or the visual inertial calibration.
    Intrinsic const intrinsic{
        database::IntrinsicSelect(db.get(), cam_stage.bundle_adjustment_id, cam_stage.asset_id).value()};

    toml::array intrinsics;
    for (double const value : intrinsic.value) {
        // cppcheck-suppress useStlAlgorithm
        intrinsics.push_back(value);
    }

    return toml::table{{"sensor_id", camera.config.sensor_name},
                       {"camera_model", ToString(camera_info.camera_model)},
                       {"intrinsics", intrinsics},
                       {"resolution", toml::array{static_cast<int64_t>(camera_info.bounds.v_max),
                                                  static_cast<int64_t>(camera_info.bounds.u_max)}}};
}

toml::table ExtrinsicToml(ExtrinsicResult const& result, std::map<AssetId, std::string> const& sensor_names,
                          SqlitePtr const db) {
    Extrinsic const extrinsic{
        database::ExtrinsicSelect(db.get(), result.step_id, result.frame_a, result.frame_b).value()};
    Eigen::Matrix4d const tf_a_b{geometry::Exp(Vector6d{extrinsic.se3_a_b.matrix()}).matrix()};

    toml::array rows;
    for (auto const& row : tf_a_b.rowwise()) {
        // cppcheck-suppress useStlAlgorithm
        rows.push_back(toml::array{row(0), row(1), row(2), row(3)});
    }

    return toml::table{{"step_id", result.step_id.value},
                       {"frame_a", sensor_names.at(result.frame_a)},
                       {"frame_b", sensor_names.at(result.frame_b)},
                       {"tf_a_b", rows}};
}

}  // namespace

toml::table CalibrationToml(steps::CalibrationContext const& context, std::vector<CamStageIds> const& cam_stages,
                            std::vector<ExtrinsicResult> const& extrinsics, SqlitePtr const db) {
    std::map<AssetId, std::string> sensor_names;
    if (context.assets.imu) {
        sensor_names.emplace(context.assets.imu->id, context.assets.imu->config.sensor_name);
    }

    // ERROR(Jack): All calibrations currently use the same workflow type, see steps::CreateCalibrationContext().
    toml::table workflow{{"type", ToString(WorkflowType::Mono)}};

    for (size_t i{0}; i < std::size(cam_stages); ++i) {
        auto const& camera{context.assets.cameras[i]};
        sensor_names.emplace(camera.id, camera.config.sensor_name);
        workflow.insert(std::format("cam{}", i), IntrinsicToml(camera, cam_stages[i], db));
    }

    for (size_t i{0}; i < std::size(extrinsics); ++i) {
        workflow.insert(std::format("extrinsic{}", i), ExtrinsicToml(extrinsics[i], sensor_names, db));
    }

    return toml::table{{std::format("workflow{}", context.workflow_id.value), workflow}};
}

}  // namespace reprojection::application
