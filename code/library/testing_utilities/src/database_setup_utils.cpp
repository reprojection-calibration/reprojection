#include "testing_utilities/database_setup_utils.hpp"

#include <ranges>

#include "database/calib_db.hpp"
#include "hashing/hashing.hpp"
#include "testing_utilities/constants.hpp"

namespace reprojection::testing_utilities {

void TestDatabaseSetup(std::vector<Asset<config::Config::Camera>> const& cameras,
                       std::vector<CameraTestData> const& camera_test_data, SqlitePtr const db) {
    if (std::size(cameras) != std::size(camera_test_data)) {
        // LCOV_EXCL_START
        throw std::runtime_error(
            std::format("The number of cameras ({}) and the number of camera test data configurations ({}) does not "
                        "match! Cannot setup test database.",
                        std::size(cameras), std::size(camera_test_data)));
        // LCOV_EXCL_STOP
    }

    for (std::size_t i{0}; i < std::size(cameras); ++i) {
        auto const& camera{cameras.at(i)};
        auto const& test_data{camera_test_data.at(i)};

        // Write the feature extraction cache key
        database::StepCacheKeyUpdate(db.get(), test_data.feature_extraction_id, test_data.feature_extraction_key);

        // Write the camera info if not already present (allows us to rerun this script without reverting the db).
        auto const [step_id,
                    cache_status]{database::GetOrCreateStep(db.get(), StepType::CameraInfo, test_data.camera_info_key)};
        if (cache_status == CacheStatus::CacheMiss) {
            database::CameraInfoInsert(db.get(), step_id, camera.id, test_data.camera_info);
            database::StepCacheKeyUpdate(db.get(), step_id, test_data.camera_info_key);
        }
    }
}

ImageInputs TestDatabaseImageInputs(std::vector<Asset<config::Config::Camera>> const& cameras) {
    ImageInputs image_inputs;
    for (auto const& camera : cameras) {
        auto const& sensor_name{camera.config.sensor_name};

        // NOTE(Jack): We just use the sensor names as the image source signature but for real application use cases
        // this should be a unique serialized signature dependent on the image data itself. Here we have no images so we
        // can't do that.
        image_inputs.emplace(sensor_name, ImageInput{{}, sensor_name});
    }

    return image_inputs;
}  // LCOV_EXCL_LINE

Intrinsic GetTestIntrinsic(CameraModel const camera_model) {
    if (camera_model == CameraModel::DoubleSphere) {
        return {double_sphere_intrinsics};
    } else if (camera_model == CameraModel::Pinhole) {
        return {pinhole_intrinsics};
    } else {
        throw std::runtime_error{std::format("Camera model {} not found!", ToString(camera_model))};  // LCOV_EXCL_LINE
    }
}

StepId InsertCameraInfo(AssetId const camera_id, CameraInfo const& camera_info, SqlitePtr const db) {
    StepId const step_id{database::GetOrCreateStep(db.get(), StepType::CameraInfo, "").first};
    database::CameraInfoInsert(db.get(), step_id, camera_id, camera_info);

    return step_id;
}

StepId InsertTargetInfo(AssetId const target_id, config::Config::Target const& config, SqlitePtr const db) {
    TargetInfo const target_info{config.target_type, config.size[0], config.size[1], config.unit_dimension,
                                 config.asymmetric};

    StepId const step_id{database::GetOrCreateStep(db.get(), StepType::TargetInfo, "").first};
    database::TargetInfoInsert(db.get(), step_id, target_id, target_info);

    return step_id;
}

StepId InsertImages(AssetId const camera_id, ImageSamples const& images, SqlitePtr const db) {
    StepId const step_id{database::GetOrCreateStep(db.get(), StepType::FeatureExtraction, "").first};
    database::ImagesInsert(db.get(), step_id, camera_id, images);

    return step_id;
}

StepId InsertExtractedTargets(AssetId const camera_id, TargetSamples const& targets, SqlitePtr const db) {
    // Insert empty image records using the target timestamps to satisfy the foreign key constraints.
    ImageSamples images;
    for (auto const timestamp_ns : targets | std::views::keys) {
        images.emplace(timestamp_ns, ImageBuffer{});
    }

    StepId const step_id{InsertImages(camera_id, images, db)};
    database::TargetsInsert(db.get(), step_id, step_id, camera_id, targets);

    return step_id;
}

}  // namespace reprojection::testing_utilities