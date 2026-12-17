#include "application/reprojection_calibration.hpp"

#include <ranges>

#include "config/config_parse.hpp"
#include "database/calib_db.hpp"
#include "logging/logging.hpp"
#include "steps/camera_info.hpp"
#include "steps/feature_extraction.hpp"
#include "steps/imu_data_loading.hpp"
#include "steps/target_info.hpp"

#include "calibration.hpp"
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

void Calibrate(toml::table const& cfg_table, ImageInputs const& image_inputs, std::optional<ImuInput> const& imu_input,
               SqlitePtr const db) {
    steps::CalibrationContext const context{steps::InitializeCalibration(cfg_table, db)};

    RunCalibration(context, image_inputs, imu_input, db);
}

// TODO(Jack): This is copy and pasted directly from `steps/src/utilities.hpp`. We should either put the method in a
// common public header or rethink our use of the low level database level functions in the high level calibration
// function below.
template <typename T>
T ValueOrThrow(std::expected<T, std::string> const& result) {
    if (not result) {
        throw std::runtime_error(result.error());  // LCOV_EXCL_LINE
    }

    return *result;
}

// TODO(Jack): Location! Does this belong here? Do we manually do a comparison like this anywhere else?
// TODO(Jack): Add an equality operator to the target info type in the feature extraction package and just use that.
bool SameTargetInfo(TargetInfo const& lhs, TargetInfo const& rhs) {
    return lhs.target_type == rhs.target_type and lhs.height == rhs.height and lhs.width == rhs.width and
           lhs.unit_dimension == rhs.unit_dimension and lhs.asymmetric == rhs.asymmetric;
}

void CalibrateFromFeatures(toml::table const& cfg_table, SelectedCalibration const& selection, SqlitePtr db) {
    config::Config const config{config::Config::Parse(cfg_table)};
    // NOTE(Jack): The CalibrateFromFeatures can get a database that is partially written (ex. just the feature
    // extraction) so we call this here to make sure the entire schema/tables are set and present.
    database::InitializeCalibDb(db.get());
    // TODO(Jack): This can write to the database before validation. If the config names a sensor that does not exist in
    // the database, CreateCalibrationAssets() inserts a new asset for it. The selected asset id check below then
    // throws, but the new asset row is left behind. It would be nice if we could eliminate this corrupting path.
    steps::CalibrationAssets const assets{steps::CreateCalibrationAssets(config, db)};

    // Target
    auto const& target{assets.target};
    if (AssetId{selection.target.asset_id} != target.id) {
        throw std::runtime_error(                                                  // LCOV_EXCL_LINE
            "Selected target asset does not match the configured target asset.");  // LCOV_EXCL_LINE
    }

    // TODO(Jack): If one day we use the native target info type in the config we can remove `target_info_config` below.
    StepId const target_info_step_id{selection.target.target_info_step_id};
    TargetInfo const target_info{ValueOrThrow(database::TargetInfoSelect(db.get(), target_info_step_id, target.id))};
    TargetInfo const target_info_config{target.config.target_type, target.config.size[0], target.config.size[1],
                                        target.config.unit_dimension, target.config.asymmetric};
    if (not SameTargetInfo(target_info, target_info_config)) {
        throw std::runtime_error("Target configuration does not match configuration.");  // LCOV_EXCL_LINE
    }

    std::map<StepId, Hash> cache_keys;

    steps::TargetInfoStep const target_info_step{target.id, target.config};
    cache_keys.emplace(target_info_step_id, target_info_step.CacheKey());

    // Cameras
    ImageInputs image_inputs;
    for (auto const& [cam_id, cam_config] : assets.cameras) {
        auto const selected_it{selection.cameras.find(cam_config.sensor_name)};
        if (selected_it == std::cend(selection.cameras) or AssetId{selected_it->second.asset_id} != cam_id) {
            throw std::runtime_error(                                                               // LCOV_EXCL_LINE
                std::format("Invalid camera selection for sensor '{}'.", cam_config.sensor_name));  // LCOV_EXCL_LINE
        }
        StepId const camera_info_step_id{selected_it->second.camera_info_step_id};
        CameraInfo const camera_info{ValueOrThrow(database::CameraInfoSelect(db.get(), camera_info_step_id, cam_id))};
        if (camera_info.camera_model != cam_config.camera_model) {
            throw std::runtime_error(                                                            // LCOV_EXCL_LINE
                std::format("Camera model mismatch for sensor '{}'.", cam_config.sensor_name));  // LCOV_EXCL_LINE
        }

        // TODO(Jack): Is zero extracted targets really a reason to throw? Maybe we should check for the absence of
        // images instead.
        StepId const feature_extraction_step_id{selected_it->second.feature_extraction_step_id};
        if (std::empty(database::TargetsSelect(db.get(), feature_extraction_step_id, cam_id))) {
            throw std::runtime_error(std::format("No extracted targets available for sensor '{}'.",  // LCOV_EXCL_LINE
                                                 cam_config.sensor_name));                           // LCOV_EXCL_LINE
        }

        // NOTE(Jack): Synthetic image source signature to trigger cache hits for the selected camera info and feature
        // extraction steps without requiring access to the original images.
        ImageSampler const image_sampler{[]() -> std::invoke_result_t<ImageSampler> {
            throw std::runtime_error(                                                     // LCOV_EXCL_LINE
                "Unexpected image request during calibration from extracted features.");  // LCOV_EXCL_LINE
        }};
        std::string const signature{std::format("precomputed:{}:{}:{}", feature_extraction_step_id.value,
                                                camera_info.bounds.u_max, camera_info.bounds.v_max)};
        auto const [it, _]{image_inputs.emplace(cam_config.sensor_name, ImageInput{image_sampler, signature})};
        ImageInput const& image_input{it->second};

        steps::CameraInfoStep const camera_info_step{cam_id, image_input.signature, image_input.source,
                                                     cam_config.camera_model};
        cache_keys.emplace(camera_info_step_id, camera_info_step.CacheKey());

        steps::FeatureExtraction const feature_extraction_step{
            cam_id, image_input.signature, image_input.source, false, target_info_step_id, target.id, db};
        cache_keys.emplace(feature_extraction_step_id, feature_extraction_step.CacheKey());
    }

    // TODO(Jack): Find a way to get this to run in a unit test! I think we could do this with the data generation
    // functions we have!
    // LCOV_EXCL_START
    std::optional<ImuInput> imu_input;
    if (assets.imu.has_value()) {
        if (not selection.imu.has_value()) {
            throw std::runtime_error(std::format("No IMU input provided for configured sensor '{}'.",
                                                 assets.imu->config.sensor_name));  // LCOV_EXCL_LINE
        }

        AssetId const imu_id{assets.imu->id};
        if (AssetId{selection.imu->asset_id} != imu_id) {
            throw std::runtime_error(
                std::format("Provided IMU asset id {} does not match the configured IMU '{}' (asset id {}).",
                            selection.imu->asset_id, assets.imu->config.sensor_name, imu_id.value));  // LCOV_EXCL_LINE
        }

        StepId const imu_data_step_id{selection.imu->imu_data_step_id};
        if (std::empty(database::ImuDataSelect(db.get(), imu_data_step_id, imu_id))) {
            throw std::runtime_error("No IMU data available.");  // LCOV_EXCL_LINE
        }

        // NOTE(Jack): The lambda captures nothing and is copied into ImuInput, so it safely outlives this scope.
        ImuSampler const imu_sampler{[]() -> std::invoke_result_t<ImuSampler> {
            throw std::runtime_error(
                "Unexpected IMU data request during calibration from extracted features.");  // LCOV_EXCL_LINE
        }};
        std::string const signature{std::format("precomputed:{}:{}", imu_id.value, imu_data_step_id.value)};
        imu_input.emplace(ImuInput{imu_sampler, signature});

        steps::ImuDataLoading const imu_data_loading_step{imu_id, imu_input->signature, imu_input->source};
        cache_keys.emplace(imu_data_step_id, imu_data_loading_step.CacheKey());
    }
    // LCOV_EXCL_STOP

    // NOTE(Jack): All inputs are validated. Only now do we register the workflow and rewrite the cache keys.
    steps::CalibrationContext const context{steps::CreateCalibrationContext(config.application, assets, db)};
    database::StepCacheKeysUpdate(db.get(), cache_keys);

    RunCalibration(context, image_inputs, imu_input, db);
}

}  // namespace reprojection::application