#include "application/reprojection_calibration.hpp"

#include <ranges>

#include "config/config_parse.hpp"
#include "database/calib_db.hpp"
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

#include "io.hpp"

namespace reprojection::application {

// NOTE(Jack): The logging colors! Having the terminal log all be one single color made it a little hard to interpret
// sometimes. My preferred solution would have been specifying the color when we initiate the logger in each file but
// that wasn't super obvious to me and didnt work at the first try. This would be the dream solution:
//
//      auto const log{logging::Get("application", LogColor::Magenta)};
//
// And then all the log statements in this file that use that logger would be magenta. Our temporary solution because we
// could not get that to work is really quite hacky and involves putting in some formatting color codes directly into
// the log message. This is hacky because if for example you write these logs to file the color codes will actually be
// in the log... that is not so nice. In our application the implementation looks something like:
//
//      log->info("\033[35m blah \033[0m", camera);
//
// Will log 'blah' in magenta. The first code turns on the color and the end code resets the color. The following colors
// that we used so far (11.09.2026) are:
//
//      \033[32m - green
//      \033[34m - blue
//      \033[35m - magenta
//      \033[0m - reset
//
// The only reason we are tolerating such a hard coded hacky (and potentially not portable/clean) solution is because
// its high impact to the user and we only had to apply it in three or four log statements. If it grows beyond that then
// we need an official solution as I described at the start of this note.

namespace {

// We get a name conflict here with some math functions if we just use 'log' like we normally do, so prepend a
// underscore.
auto const log{logging::Get("application")};

}  // namespace

std::optional<AppArgs> ParseArgs(int const argc, char const* const argv[]) {
    auto const paths{ParseCommandLineInput(argc, argv)};
    if (not paths) {
        return std::nullopt;
    }

    auto const config{LoadConfig(paths->config_path)};
    if (not config) {
        return std::nullopt;  // LCOV_EXCL_LINE
    }

    auto const db{Open(paths->workspace_dir, paths->data_path)};
    if (not db) {
        return std::nullopt;  // LCOV_EXCL_LINE
    }

    return AppArgs{paths->data_path, *config, *db};
}

// TODO(Jack): To be honest I do not like having this function because now we parse the entire config twice. Once on the
// application side and once on the library side. It is not the end of the world but we should keep our eyes out for any
// hints that we are missing the point.
// TODO(Jack): Should we actually make this a constructor/factory of Sensors? Might just be a better way to organize
// things?
Sensors ParseSensors(toml::table const& cfg_table) {
    config::Config const cfg{config::Config::Parse(cfg_table)};

    std::vector<std::string> camera_names;
    std::ranges::transform(cfg.cameras, std::back_inserter(camera_names),
                           [](auto const& camera) { return camera.sensor_name; });

    std::optional<std::string> imu_name{std::nullopt};
    if (cfg.imu) {
        imu_name = cfg.imu->sensor_name;
    }

    return Sensors{camera_names, imu_name};
}

std::vector<CamStageIds> CamStages(steps::CalibrationContext const& context, StepId const& target_info_id,
                                   ImageInputs const& image_inputs, SqlitePtr const db) {
    std::vector<CamStageIds> camera_calibrations;
    for (auto const& camera : context.assets.cameras) {
        log->info("\033[35m{{'stage': 'single_cam', 'asset': {}}}\033[0m", camera);

        // NOTE(Jack): The first image in the sampler will get used by the camera info step, and be written to the
        // database as a reference image. I believe that this image is then gone from the image sampler and will not
        // have features extracted from it. That means if we have n images, that we only will run feature extraction on
        // n-1 images.
        // WARN(Jack): The first image will have a different step_id than the images that go through feature extraction!
        // Does that matter? The first frame is kind of a throw away frame anyway.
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

// TODO(Jack): Refactor the `steps::CalibrationContext` into another function so we can call the generic step process
// from one place.
void Calibrate(toml::table const& cfg_table, ImageInputs const& image_inputs, std::optional<ImuInput> const& imu_input,
               SqlitePtr const db) {
    steps::CalibrationContext const context{steps::InitializeCalibration(cfg_table, db)};

    // Only one target is allowed.
    steps::TargetInfoStep const target_info{context.assets.target.id, context.assets.target.config};
    StepId const target_info_id{RunStep<steps::TargetInfoStep>(context.workflow_id, target_info, db)};

    std::vector const cam_stages{CamStages(context, target_info_id, image_inputs, db)};

    // TODO(Jack): What is better, 'cam0' or 'reference_cam'?
    // NOTE(Jack): We arbitrarily choose the first camera as the reference camera. This is an open point!
    auto const& cam0{cam_stages.front()};

    bool const is_multicam{std::size(context.assets.cameras) > 1};

    // ERROR(Jack): What happens if it's a mono-camera setup and the stereo_rig_opt_id is never set??? We need to handle
    // the identity case better! We currently handle this manually in VisualInertialOpt() but that solution does not
    // scale!
    StepId stereo_rig_opt_id{-1};
    if (is_multicam) {
        log->info("\033[35m{{'stage': 'multi_cam', 'assets': {}}}\033[0m", context.assets.cameras);

        steps::StereoRigInit const stereo_rig_init{cam0.asset_id, context.application.approx_sync_delta_ns, cam_stages,
                                                   db};
        StepId const stereo_rig_init_id{RunStep<steps::StereoRigInit>(context.workflow_id, stereo_rig_init, db)};

        steps::StereoRigOpt const stereo_rig_opt{cam0.asset_id,
                                                 cam_stages,
                                                 stereo_rig_init_id,
                                                 context.application.threads,
                                                 context.application.approx_sync_delta_ns,
                                                 db};
        stereo_rig_opt_id = RunStep<steps::StereoRigOpt>(context.workflow_id, stereo_rig_opt, db);

        // TODO(Jack): Should we be using the rig poses here for the cam-imu extrinsic calibration? I think so.
    }

    // TODO(Jack): Find a way to get this to run in a unit test! I think we could do this with the data generation
    // functions we have!
    // LCOV_EXCL_START

    bool const has_imu{context.assets.imu.has_value() && imu_input.has_value()};
    if (has_imu) {
        auto const imu_id{context.assets.imu->id};
        // WARN(Jack): Again hardcoding here that the first camera is the reference camera!
        log->info("\033[35m{{'stage': 'cam_imu', 'assets': [{}, {{'sensor_name': '{}', 'asset_id': {}}}]}}\033[0m",
                  *context.assets.cameras.begin(), context.assets.imu->config.sensor_name, imu_id.value);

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
                                              stereo_rig_opt_id,
                                              context.application.threads,
                                              db};
        StepId const vi_opt_id{steps::RunStep<steps::VisualInertialOpt>(context.workflow_id, vi_opt, db)};

        static_cast<void>(vi_opt_id);
    }

    // LCOV_EXCL_STOP

    std::cout << "The future is calibrated!\n";
}

// TODO(Jack): This is extremely similar to our ValueOrExit function. We might want to refactor and only use on of them!
template <typename T>
T ValueOrThrow(std::expected<T, std::string> const& result) {
    if (not result) {
        throw std::runtime_error(result.error());
    }

    return *result;
}

// TODO(Jack): Location!
// TODO(Jack): Add an equality operator to the target info type in the feature extraction package and just use that.
bool SameTargetInfo(TargetInfo const& lhs, TargetInfo const& rhs) {
    return lhs.target_type == rhs.target_type and lhs.height == rhs.height and lhs.width == rhs.width and
           lhs.unit_dimension == rhs.unit_dimension and lhs.asymmetric == rhs.asymmetric;
}

void CalibrateFromFeatures(toml::table const& cfg_table, SelectedCalibration const& selection, SqlitePtr db) {
    // TODO(Jack): We want to load everything from the database before we edit it by calling the CalibrationContext()
    // function.
    TargetInfo const target_info{ValueOrThrow(database::TargetInfoSelect(
        db.get(), StepId(selection.target.target_info_step_id), AssetId(selection.target.asset_id)))};

    std::map<AssetId, CameraInfo> camera_infos;
    std::map<AssetId, TargetSamples> targets;
    for (auto const& [_, cam] : selection.cameras) {
        AssetId const cam_id{cam.asset_id};

        camera_infos.emplace(
            cam_id, ValueOrThrow(database::CameraInfoSelect(db.get(), StepId{cam.camera_info_step_id}, cam_id)));
        targets.emplace(cam_id, database::TargetsSelect(db.get(), StepId{cam.feature_extraction_step_id}, cam_id));
    }

    std::optional<ImuSamples> imu_data;
    if (selection.imu) {
        imu_data.emplace(database::ImuDataSelect(db.get(), StepId{selection.imu->imu_data_step_id},
                                                 AssetId{selection.imu->asset_id}));

        if (std::empty(*imu_data)) {
            throw std::runtime_error("No IMU data available.");
        }
    }

    // TODO(Jack): Reuse common entry point that calls this for both calibration functions?
    // WARN(Jack): This currently edits the db, we might want to only do this after we load the data we know we need to
    // load.
    steps::CalibrationContext const context{steps::InitializeCalibration(cfg_table, db)};

    // Check target info is there.
    // TODO(Jack): Add a target info equality operator!
    TargetInfo const target_info_config{context.assets.target.config.target_type, context.assets.target.config.size[0],
                                        context.assets.target.config.size[1],
                                        context.assets.target.config.unit_dimension,
                                        context.assets.target.config.asymmetric};
    if (not SameTargetInfo(target_info, target_info_config)) {
        throw std::runtime_error("Target configuration does not match configuration.");
    } else if (AssetId{selection.target.asset_id} != context.assets.target.id) {
        throw std::runtime_error("Selected target asset does not match the configured target asset.");
    }

    for (auto const& [cam_id, config] : context.assets.cameras) {
        // Check that the selected camera names match those requested from the config.
        auto const selected_it{selection.cameras.find(config.sensor_name)};
        if (selected_it == std::cend(selection.cameras) or AssetId{selected_it->second.asset_id} != cam_id) {
            throw std::runtime_error(std::format("Invalid camera selection for sensor '{}'.", config.sensor_name));
        }

        // Check that for every camera asset requested/present from/in the config we have a camera info provided.
        auto const info_it{camera_infos.find(cam_id)};
        if (info_it == std::cend(camera_infos)) {
            throw std::runtime_error(
                std::format("No camera information available for sensor '{}'.", config.sensor_name));
        } else if (info_it->second.camera_model != config.camera_model) {
            throw std::runtime_error(std::format("Camera model mismatch for sensor '{}'.", config.sensor_name));
        }

        // TODO(Jack): I am not 100% sure that the target count being zero is really is a reason to throw. I am actually
        // leaning towards just letting the calibration execute normally. I think for the normal ROS application that is
        // what would happen if there were no extracted targets. It might be that we should actually check the images
        // instead here. If there were no images than that would be an error. Let us keep this in mind!
        auto const targets_it{targets.find(cam_id)};
        if (targets_it == std::cend(targets) or std::empty(targets_it->second)) {
            throw std::runtime_error(
                std::format("No extracted targets available for sensor '{}'.", config.sensor_name));
        }
    }

    if (context.assets.imu.has_value()) {
        if (not selection.imu.has_value()) {
            throw std::runtime_error("No IMU selected for calibration.");
        } else if (AssetId{selection.imu->asset_id} != context.assets.imu->id) {
            throw std::runtime_error("Selected IMU asset does not match the configured IMU asset.");
        }
    }

    steps::TargetInfoStep const target_info_step{context.assets.target.id, context.assets.target.config};
    database::StepCacheKeyUpdate(db.get(), StepId{selection.target.target_info_step_id}, target_info_step.CacheKey());

    ImageSampler const image_sampler{[]() -> std::invoke_result_t<ImageSampler> {
        throw std::runtime_error("Unexpected image request during calibration from extracted features.");
    }};

    // TODO ADD A CACHE KEY UPDATE BATCH FUNCTION SO WE CAN USE A TRANSACTION IN THE DB PACKAGE!
    ImageInputs image_inputs;
    for (auto const& [asset_id, config] : context.assets.cameras) {
        auto const& cam{selection.cameras.at(config.sensor_name)};

        // NOTE(Jack): We construct a synthetic image source signature to trigger cache hits for the selected camera
        // information and feature extraction steps without requiring access to the original images.
        auto const& camera_info{camera_infos.at(asset_id)};
        std::string const image_source_signature{std::format("precomputed:{}:{}:{}", cam.feature_extraction_step_id,
                                                             camera_info.bounds.u_max, camera_info.bounds.v_max)};
        auto const [it, _]{image_inputs.emplace(config.sensor_name, ImageInput{image_sampler, image_source_signature})};
        ImageInput const& image_input{it->second};

        steps::CameraInfoStep const camera_info_step{asset_id, image_input.signature, image_input.source,
                                                     config.camera_model};
        database::StepCacheKeyUpdate(db.get(), StepId{cam.camera_info_step_id}, camera_info_step.CacheKey());

        steps::FeatureExtraction const feature_extraction_step{asset_id,
                                                               image_input.signature,
                                                               image_input.source,
                                                               false,
                                                               StepId{selection.target.target_info_step_id},
                                                               AssetId{selection.target.asset_id},
                                                               db};
        database::StepCacheKeyUpdate(db.get(), StepId{cam.feature_extraction_step_id},
                                     feature_extraction_step.CacheKey());
    }

    std::optional<ImuInput> imu_input;
    if (context.assets.imu.has_value()) {
        auto const& imu{selection.imu.value()};

        // TODO(Jack): Double check that this can survive the end of this scope and safely be passed to Calibrate().
        // Does it get copied when emplaced into `imu_input`?
        ImuSampler const imu_sampler{[]() -> std::invoke_result_t<ImuSampler> {
            throw std::runtime_error("Unexpected IMU data request during calibration from extracted features.");
        }};

        // NOTE(Jack): We construct a synthetic IMU source signature to trigger a cache hit
        // for the selected IMU data loading step without accessing the original data source.
        std::string const imu_source_signature{std::format("precomputed:{}:{}", imu.asset_id, imu.imu_data_step_id)};
        imu_input.emplace(ImuInput{imu_sampler, imu_source_signature});
        steps::ImuDataLoading const imu_data_loading_step{context.assets.imu->id, imu_input->signature,
                                                          imu_input->source};

        database::StepCacheKeyUpdate(db.get(), StepId{imu.imu_data_step_id}, imu_data_loading_step.CacheKey());
    }

    Calibrate(cfg_table, image_inputs, imu_input, db);
}

}  // namespace reprojection::application