#include "calibration_toml.hpp"

#include <format>
#include <vector>

#include "database/calib_db.hpp"
#include "geometry/lie.hpp"
#include "types/value_or_throw.hpp"

namespace reprojection::application {

namespace {

// NOTE(Jack): Every step has the full intrinsic and extrinsic that needs to be exported, even if for example that value
// was held constant in that step, or for any other reason.
// TODO(Jack): We need to decide what/if we keep constant anything. Keeping things constant might violate some
// assumptions about how things need to be optimized jointly.
StepId LastStep(steps::CalibrationContext const& context, SqlitePtr const db) {
    std::vector<AssetId> asset_ids{context.assets.AllCameras()};

    // WARN(Jack): It is important that the step type here remains the "final" step for each workflow type. If that
    // changes then this needs to change.
    StepType type{StepType::BundleAdjustment};
    if (context.workflow_type == WorkflowType::Stereo) {
        type = StepType::StereoRigOpt;
    } else if (context.workflow_type == WorkflowType::VisualInertial) {
        type = StepType::VisualInertialOpt;
        asset_ids.push_back(context.assets.imu->id);
    }

    return ValueOrThrow(database::WorkflowStepSelect(db.get(), context.workflow_id, type, asset_ids));
}

toml::table IntrinsicToml(Asset<config::Config::Camera> const& camera, StepId const camera_info_id,
                          StepId const step_id, SqlitePtr const db) {
    CameraInfo const camera_info{ValueOrThrow(database::CameraInfoSelect(db.get(), camera_info_id, camera.id))};
    Intrinsic const intrinsic{ValueOrThrow(database::IntrinsicSelect(db.get(), step_id, camera.id))};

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

template <typename T>
toml::table ExtrinsicToml(StepId const step_id, Asset<T> const& sensor_a, Asset<config::Config::Camera> const& sensor_b,
                          SqlitePtr const db) {
    Extrinsic const extrinsic{ValueOrThrow(database::ExtrinsicSelect(db.get(), step_id, sensor_a.id, sensor_b.id))};
    Eigen::Matrix4d const tf_a_b{geometry::Exp(Vector6d{extrinsic.se3_a_b.matrix()}).matrix()};

    toml::array rows;
    for (auto const& row : tf_a_b.rowwise()) {
        // cppcheck-suppress useStlAlgorithm
        rows.push_back(toml::array{row(0), row(1), row(2), row(3)});
    }

    return toml::table{{"step_id", step_id.value},
                       {"frame_a", sensor_a.config.sensor_name},
                       {"frame_b", sensor_b.config.sensor_name},
                       {"tf_a_b", rows}};
}

}  // namespace

toml::table CalibrationToml(steps::CalibrationContext const& context, SqlitePtr const db) {
    auto const& [cameras, _, imu]{context.assets};
    StepId const step_id{LastStep(context, db)};

    toml::table workflow{{"type", ToString(context.workflow_type)}};

    // WARN(Jack): Hardcoded importance of the first camera! All extrinsics are relative to it.
    auto const& cam0{cameras.front()};
    for (size_t i{0}; i < std::size(cameras); ++i) {
        StepId const camera_info_id{ValueOrThrow(
            database::WorkflowStepSelect(db.get(), context.workflow_id, StepType::CameraInfo, {cameras[i].id}))};
        workflow.insert(std::format("cam{}", i), IntrinsicToml(cameras[i], camera_info_id, step_id, db));

        if (i > 0) {
            workflow.insert(std::format("extrinsic{}", i - 1), ExtrinsicToml(step_id, cameras[i], cam0, db));
        }
    }

    if (imu) {
        workflow.insert(std::format("extrinsic{}", std::size(cameras) - 1), ExtrinsicToml(step_id, *imu, cam0, db));
    }

    return toml::table{{std::format("workflow{}", context.workflow_id.value), workflow}};
}

}  // namespace reprojection::application
