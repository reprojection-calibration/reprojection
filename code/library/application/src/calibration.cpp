#include "calibration.hpp"

#include "config/config_parse.hpp"
#include "logging/json.hpp"
#include "logging/logging.hpp"
#include "steps/bundle_adjustment.hpp"
#include "steps/camera_info.hpp"
#include "steps/feature_extraction.hpp"
#include "steps/imu_data_loading.hpp"
#include "steps/initialize_workflow.hpp"
#include "steps/intrinsic_init.hpp"
#include "steps/pose_init.hpp"
#include "steps/spline_init.hpp"
#include "steps/step_runner.hpp"
#include "steps/stereo_rig_init.hpp"
#include "steps/stereo_rig_opt.hpp"
#include "steps/target_info.hpp"
#include "steps/visual_inertial_init.hpp"
#include "steps/visual_inertial_opt.hpp"

#include "calibration_toml.hpp"

namespace reprojection::application {

namespace {

auto const log{logging::Get("application")};

}  // namespace

toml::table RunCalibration(steps::CalibrationContext const& context, ImageInputs const& image_inputs,
                           std::optional<ImuInput> const& imu_input, SqlitePtr const db) {
    // Only one target is allowed.
    steps::TargetInfoStep const target_info{context.assets.target.id, context.assets.target.config};
    StepId const target_info_id{RunStep<steps::TargetInfoStep>(context.workflow_id, target_info, db)};

    std::vector const cam_stages{CamStages(context, target_info_id, image_inputs, db)};

    // TODO(Jack): What is better, 'cam0' or 'reference_cam'?
    // NOTE(Jack): We arbitrarily choose the first camera as the reference camera. This is an open point!
    auto const& cam0{cam_stages.front()};

    // NOTE(Jack): The configured sensors decide which stages we run, not the workflow type, because a visual-inertial
    // workflow with multiple cameras also needs the stereo stage.
    bool const is_stereo{std::size(context.assets.cameras) > 1};
    bool const has_imu{context.assets.imu.has_value()};

    // NOTE(Jack): The step which has the final extrinsics of all cameras. For one camera that is its bundle adjustment,
    // which writes the identity, and for multiple cameras it is the stereo optimization.
    StepId cam_extrinsics_id{cam0.bundle_adjustment_id};
    if (is_stereo) {
        log->info(logging::ToOneLineJson({{"stage", "stereo"}, {"assets", context.assets.cameras}}));

        steps::StereoRigInit const stereo_rig_init{cam0.asset_id, context.application.approx_sync_delta_ns, cam_stages,
                                                   db};
        StepId const stereo_rig_init_id{RunStep<steps::StereoRigInit>(context.workflow_id, stereo_rig_init, db)};

        steps::StereoRigOpt const stereo_rig_opt{cam0.asset_id,
                                                 cam_stages,
                                                 stereo_rig_init_id,
                                                 context.application.threads,
                                                 context.application.approx_sync_delta_ns,
                                                 db};
        cam_extrinsics_id = RunStep<steps::StereoRigOpt>(context.workflow_id, stereo_rig_opt, db);

        // TODO(Jack): Should we be using the rig poses here for the visual-inertial extrinsic calibration? I think so.
    }

    // TODO(Jack): Find a way to get this to run in a unit test! I think we could do this with the data generation
    // functions we have!
    // LCOV_EXCL_START
    if (has_imu) {
        auto const imu_id{context.assets.imu->id};
        // WARN(Jack): Again hardcoding here that the first camera is the reference camera!
        log->info(logging::ToOneLineJson(
            {{"stage", "visual_inertial"},
             {"assets", logging::Json::array({context.assets.cameras.front(), *context.assets.imu})}}));

        steps::ImuDataLoading const imu_data_loading_step{imu_id, imu_input->signature, imu_input->source};
        StepId const imu_data_id{steps::RunStep<steps::ImuDataLoading>(context.workflow_id, imu_data_loading_step, db)};

        steps::SplineInit const spline_init{cam0, db};
        StepId const spline_init_id{steps::RunStep<steps::SplineInit>(context.workflow_id, spline_init, db)};

        steps::VisualInertialInit const vi_init{
            imu_id, imu_data_id, cam0.asset_id, spline_init_id, context.application.threads, db};
        StepId const vi_init_id{steps::RunStep<steps::VisualInertialInit>(context.workflow_id, vi_init, db)};

        steps::VisualInertialOpt const vi_opt{imu_id,
                                              imu_data_id,
                                              cam0.asset_id,
                                              cam_stages,
                                              spline_init_id,
                                              vi_init_id,
                                              cam_extrinsics_id,
                                              context.application.threads,
                                              db};
        steps::RunStep<steps::VisualInertialOpt>(context.workflow_id, vi_opt, db);
    }
    // LCOV_EXCL_STOP

    return CalibrationToml(context, db);
}

std::vector<CamStageIds> CamStages(steps::CalibrationContext const& context, StepId const& target_info_id,
                                   ImageInputs const& image_inputs, SqlitePtr const db) {
    std::vector<CamStageIds> camera_calibrations;
    for (auto const& camera : context.assets.cameras) {
        log->info(logging::ToOneLineJson({{"stage", "mono"}, {"asset", camera}}));

        // NOTE(Jack): The first image in the sampler will get used by the camera info step, and be written to the
        // database as a reference image. I believe that this image is then gone from the image sampler and will not
        // have features extracted from it. That means if we have n images, that we only will run feature extraction on
        // n-1 images.
        // WARN(Jack): The first image will have a different step_id than the images that go through feature extraction!
        // Does that matter? The first frame is kind of a throwaway frame anyway.
        ImageInput const& image_input{image_inputs.at(camera.config.sensor_name)};

        steps::CameraInfoStep const camera_info{camera.id, image_input.signature, image_input.source,
                                                camera.config.camera_model};
        StepId const camera_info_id{RunStep<steps::CameraInfoStep>(context.workflow_id, camera_info, db)};

        steps::FeatureExtraction const feature_extraction{camera.id,
                                                          image_input.signature,
                                                          image_input.source,
                                                          context.application.show_extraction,
                                                          target_info_id,
                                                          context.assets.target.id,
                                                          db};
        StepId const targets_id{RunStep<steps::FeatureExtraction>(context.workflow_id, feature_extraction, db)};

        steps::IntrinsicInit const intrinsic_init{
            camera.id, camera.config.focal_length, context.application.threads, camera_info_id, targets_id, db};
        StepId const intrinsic_init_id{RunStep<steps::IntrinsicInit>(context.workflow_id, intrinsic_init, db)};

        steps::PoseInit const pose_init{camera.id, targets_id, camera_info_id, intrinsic_init_id, db};
        StepId const pose_init_id{RunStep<steps::PoseInit>(context.workflow_id, pose_init, db)};

        steps::BundleAdjustment const bundle_adjustment{
            camera.id, targets_id, context.application.threads, camera_info_id, intrinsic_init_id, pose_init_id, db};
        StepId const bundle_adjustment_id{RunStep<steps::BundleAdjustment>(context.workflow_id, bundle_adjustment, db)};

        camera_calibrations.push_back({camera.id, camera_info_id, targets_id, pose_init_id, bundle_adjustment_id});
    }

    return camera_calibrations;
}  // LCOV_EXCL_LINE

}  // namespace reprojection::application