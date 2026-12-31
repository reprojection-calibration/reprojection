#include "application/reprojection_calibration.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <ranges>

#include "config/config_parse.hpp"
#include "database/calib_db.hpp"
#include "hashing/hashing.hpp"
#include "steps/initialize_workflow.hpp"
#include "testing_mocks/data_generators.hpp"
#include "testing_utilities/constants.hpp"
#include "testing_utilities/database_setup_utils.hpp"
#include "testing_utilities/generated/calibration_config.hpp"  // cppcheck-suppress missingInclude
#include "testing_utilities/temporary_file.hpp"

using namespace reprojection;
using TemporaryFile = testing_utilities::TemporaryFile;

TEST(ApplicationReprojectionCalibration, TestParseArgs) {
    auto result{application::ParseArgs(1, nullptr)};
    EXPECT_FALSE(result.has_value());

    TemporaryFile const config_file{".toml", testing_utilities::calibration_config};

    char const arg0[]{"program"};
    char const arg1[]{"--config"};
    std::string const arg2{config_file.Path().string()};
    char const arg3[]{"--data"};
    // TODO(Jack): We are implicitly relying on the fact that this directory exists because it is the folder where the
    // TemporaryFile gets created by the fs::temp_directory_path() call. This is ts=a little hacky and it might cause us
    // problems if the assumption turns out not to be true.
    char const arg4[]{"/tmp"};
    char const arg5[]{"--workspace"};
    char const arg6[]{"/tmp"};
    char const* const argv[]{arg0, arg1, arg2.c_str(), arg3, arg4, arg5, arg6};

    int const argc{7};
    result = application::ParseArgs(argc, argv);

    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->data_path, "/tmp");  // Heuristic check of one of the values
    EXPECT_EQ(result->toml_path.parent_path(), "/tmp");
    EXPECT_TRUE(result->toml_path.string().ends_with(".calib.toml"));
}

TEST(ApplicationReprojectionCalibration, TestParseSensors) {
    toml::table const config{toml::parse(testing_utilities::calibration_config)};

    application::Sensors const sensors{application::ParseSensors(config)};

    EXPECT_EQ(std::size(sensors.camera_names), 2);
    for (size_t i{0}; i < std::size(sensors.camera_names); ++i) {
        auto const& cam_i{sensors.camera_names[i]};
        EXPECT_EQ(cam_i, std::format("/cam{}/image_raw", i));
    }

    ASSERT_TRUE(sensors.imu_name.has_value());
    EXPECT_EQ(*sensors.imu_name, "/imu0");
}

TEST(ApplicationReprojectionCalibration, TestCalibrateMissingSensorData) {
    auto db{database::OpenCalibDb(":memory:", true)};
    application::AppArgs const args{"", toml::parse(testing_utilities::calibration_config), db, ""};

    // The test configuration has two cameras and an imu, but we only provide data for the first camera.
    try {
        application::Calibrate(args, {{"/cam0/image_raw", {}}}, std::nullopt);
        FAIL();  // LCOV_EXCL_LINE
    } catch (std::runtime_error const& e) {
        EXPECT_STREQ(e.what(),
                     R"({"msg":"No data provided for configured sensors","sensors":["/cam1/image_raw","/imu0"]})");
    }
}

TEST(ApplicationReprojectionCalibration, TestCalibrate) {
    toml::table cfg_table{toml::parse(testing_utilities::calibration_config)};
    cfg_table["cam1"].as_table()->insert_or_assign("camera_model", "pinhole");
    cfg_table.erase("imu");

    auto db{database::OpenCalibDb(":memory:", true)};
    steps::CalibrationContext const context{steps::InitializeCalibration(cfg_table, db)};

    std::vector<testing_utilities::CameraTestData> camera_test_data;
    for (auto const& camera : context.assets.cameras) {
        CameraInfo const camera_info{camera.config.camera_model, testing_utilities::image_bounds};
        Intrinsic const intrinsic{testing_utilities::GetTestIntrinsic(camera_info.camera_model)};

        auto const [targets, _]{testing_mocks::GenerateMvgData(camera_info, intrinsic, 11, 2)};
        StepId const targets_id{testing_utilities::InsertExtractedTargets(camera.id, targets, db)};

        // WARN(Jack): These cache key calculations must match the implementations of the corresponding steps. This is
        // hard to maintain.
        camera_test_data.push_back({
            camera_info,
            hashing::HashArgs(camera.id.value, hashing::HashArgs(camera.config.sensor_name),
                              context.assets.target.config),
            targets_id,
            hashing::HashArgs(camera.id.value, hashing::HashArgs(camera.config.sensor_name),
                              camera.config.camera_model),
        });
    }

    // TODO(Jack): Add visual-inertial calibration!
    testing_utilities::TestDatabaseSetup(context.assets.cameras, camera_test_data, db);
    ImageInputs const image_inputs{testing_utilities::TestDatabaseImageInputs(context.assets.cameras)};
    TemporaryFile const toml_file{".toml"};
    application::AppArgs const args{"", cfg_table, db, toml_file.Path()};
    application::Calibrate(args, image_inputs, std::nullopt);
    toml::table const result{toml::parse_file(toml_file.Path().string())};
    // Two cameras and the extrinsic between them, as there is no IMU configured.
    auto const workflow{result["workflow1"]};
    EXPECT_EQ(workflow["type"], "stereo");
    EXPECT_TRUE(workflow["cam0"].is_table());
    EXPECT_TRUE(workflow["cam1"].is_table());
    EXPECT_EQ(workflow["extrinsic0"]["frame_a"], "/cam1/image_raw");
    EXPECT_EQ(workflow["extrinsic0"]["frame_b"], "/cam0/image_raw");
    EXPECT_FALSE(workflow["extrinsic1"]);

    // The second time everything is loaded from the cache.
    application::Calibrate(args, image_inputs, std::nullopt);
    EXPECT_EQ(toml::parse_file(toml_file.Path().string()), result);
}

TEST(ApplicationReprojectionCalibration, TestCalibrateFromFeatures) {
    toml::table cfg_table{toml::parse(testing_utilities::calibration_config)};
    cfg_table["cam1"].as_table()->insert_or_assign("camera_model", "pinhole");

    // TODO(Jack): Add IMU data to both calibration tests so we can run that part too!
    cfg_table.erase("imu");

    auto db{database::OpenCalibDb(":memory:", true)};
    steps::CalibrationContext const context{steps::InitializeCalibration(cfg_table, db)};

    auto const& target_asset{context.assets.target};
    StepId const target_info_id{testing_utilities::InsertTargetInfo(target_asset.id, target_asset.config, db)};
    application::SelectedTarget const target{target_asset.id.value, target_info_id.value};

    std::map<std::string, application::SelectedCamera> cameras;
    for (auto const& camera : context.assets.cameras) {
        CameraInfo const camera_info{camera.config.camera_model, testing_utilities::image_bounds};
        Intrinsic const intrinsic{testing_utilities::GetTestIntrinsic(camera_info.camera_model)};

        auto const [targets, _]{testing_mocks::GenerateMvgData(camera_info, intrinsic, 11, 2)};
        StepId const targets_id{testing_utilities::InsertExtractedTargets(camera.id, targets, db)};
        StepId const camera_info_id{testing_utilities::InsertCameraInfo(camera.id, camera_info, db)};

        cameras.emplace(camera.config.sensor_name, application::SelectedCamera{
                                                       .asset_id = camera.id.value,
                                                       .camera_info_step_id = camera_info_id.value,
                                                       .feature_extraction_step_id = targets_id.value,
                                                   });
    }

    // TODO(Jack): Add visual-inertial calibration!
    application::SelectedCalibration const selection{target, cameras, std::nullopt};
    ASSERT_NO_THROW(application::CalibrateFromFeatures(cfg_table, selection, db));
    EXPECT_NO_THROW(application::CalibrateFromFeatures(cfg_table, selection, db));
}