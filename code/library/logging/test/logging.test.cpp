#include "logging/logging.hpp"

#include <gtest/gtest.h>

// cppcheck-suppress missingInclude
#include "testing_utilities/generated/calibration_config.hpp"

using namespace reprojection;

TEST(LoggingLogging, TestToOneLineJson) {
    std::string const result{logging::ToOneLineJson({{"stage", "single_cam"}, {"msg", "it's \"quoted\""}})};

    EXPECT_EQ(result, R"({"stage":"single_cam","msg":"it's \"quoted\""})");
}

TEST(LoggingLogging, TestToOneLineJsonInvalidUtf8) {
    std::string const result{logging::ToOneLineJson({{"data_path", "bad\xff"}})};

    EXPECT_EQ(result, "{\"data_path\":\"bad\uFFFD\"}");
}

TEST(LoggingLogging, TestToOneLineJsonStep) {
    StepLogInfo const step{StepType::PoseInit, StepId{3}};
    EXPECT_EQ(logging::ToOneLineJson(step, {{"cache_status", "miss"}}),
              R"({"step_type":"pose_init","step_id":3,"cache_status":"miss"})");

    StepLogInfo const step_with_asset{StepType::PoseInit, StepId{3}, AssetId{1}};
    EXPECT_EQ(logging::ToOneLineJson(step_with_asset, {{"cache_status", "miss"}}),
              R"({"step_type":"pose_init","step_id":3,"asset_id":1,"cache_status":"miss"})");
}

TEST(LoggingLogging, TestToJsonToml) {
    toml::table const toml{toml::parse(testing_utilities::calibration_config)};

    std::string const result{logging::ToJson(toml).dump()};

    EXPECT_EQ(result, R"({"application":{"show_extraction":false},)"
                      R"("cam0":{"camera_model":"double_sphere","sensor_name":"/cam0/image_raw"},)"
                      R"("cam1":{"camera_model":"double_sphere","sensor_name":"/cam1/image_raw"},)"
                      R"("imu":{"sensor_name":"/imu0"},"target":{"pattern_size":[5,4],"type":"aprilgrid3"}})");
}
