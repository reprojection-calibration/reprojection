#pragma once

#include "config/config_parse.hpp"
#include "types/calibration_types.hpp"
#include "types/database_types.hpp"
#include "types/io.hpp"

namespace reprojection::testing_utilities {

// This is approximately the information that you will need to fill out the checked in test database with in order to
// trigger a cache hit so you can run the calibration without the images.
struct CameraTestData {
    CameraInfo camera_info;
    Hash feature_extraction_key;
    StepId feature_extraction_id;
    Hash camera_info_key;
};

void TestDatabaseSetup(std::vector<Asset<config::Config::Camera>> const& cameras,
                       std::vector<CameraTestData> const& camera_test_data, SqlitePtr const db);

ImageInputs TestDatabaseImageInputs(std::vector<Asset<config::Config::Camera>> const& cameras);

Intrinsic GetTestIntrinsic(CameraModel camera_model);

StepId InsertCameraInfo(AssetId camera_id, CameraInfo const& camera_info, SqlitePtr db);

StepId InsertTargetInfo(AssetId target_id, config::Config::Target const& config, SqlitePtr db);

StepId InsertImages(AssetId camera_id, ImageSamples const& images, SqlitePtr db);

StepId InsertExtractedTargets(
    AssetId camera_id,
    TargetSamples const& targets,
    SqlitePtr db);

}  // namespace reprojection::testing_utilities