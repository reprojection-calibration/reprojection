#include "io.hpp"

#include <gtest/gtest.h>

#include <ranges>

// cppcheck-suppress missingInclude
#include "testing_utilities/generated/calibration_config.hpp"
#include "testing_utilities/temporary_file.hpp"

using namespace reprojection;
namespace fs = std::filesystem;
using TemporaryFile = testing_utilities::TemporaryFile;

TEST(ApplicationIO, TestParseCommandLineInput) {
    auto result{application::ParseCommandLineInput(0, nullptr)};
    EXPECT_FALSE(result.has_value());

    // TODO(Jack): This is now used here and in the reprojection_calibration test, should we make it a helper?
    char const arg0[]{"program"};
    char const arg1[]{"--config"};
    char const arg2[]{"tmp/config.toml"};
    char const arg3[]{"--data"};
    char const arg4[]{"tmp/data.bag"};
    char const arg5[]{"--workspace"};
    char const arg6[]{"tmp/workspace/"};
    char const* const argv[]{arg0, arg1, arg2, arg3, arg4, arg5, arg6};

    int argc{3};
    result = application::ParseCommandLineInput(argc, argv);
    EXPECT_FALSE(result.has_value());

    argc = 5;
    result = application::ParseCommandLineInput(argc, argv);
    EXPECT_FALSE(result.has_value());

    argc = 7;
    result = application::ParseCommandLineInput(argc, argv);
    ASSERT_TRUE(result.has_value());

    EXPECT_EQ(result->config_path, "tmp/config.toml");
    EXPECT_EQ(result->data_path, "tmp/data.bag");
    EXPECT_EQ(result->workspace_dir, "tmp/workspace/");
}

TEST(ApplicationIO, TestHappyPath) {
    TemporaryFile const config_file{".toml", testing_utilities::calibration_config};

    auto const result{application::LoadConfig(config_file.Path())};
    ASSERT_TRUE(result.has_value());
    toml::table const gt_result{toml::parse(testing_utilities::calibration_config)};
    EXPECT_EQ(*result, gt_result);
}

TEST(ApplicationIO, TestBadLoad) {
    auto const result{application::LoadConfig("nonexistent.toml")};
    EXPECT_FALSE(result.has_value());
}

TEST(ApplicationIO, TestOutputPath) {
    // A file (ex. ROS1 bag)
    TemporaryFile const bag_file{".bag", "imaginary_content_so_the_file_gets_created"};
    EXPECT_EQ(application::OutputPath("/workspace", bag_file.Path(), ".calib.toml"),
              fs::path{"/workspace"} / (bag_file.Path().stem().string() + ".calib.toml"));

    // A folder (ex. ROS2 bag), with and without a trailing slash
    EXPECT_EQ(application::OutputPath("/workspace", "/data/recording/", ".calib.db3"),
              "/workspace/recording.calib.db3");
    EXPECT_EQ(application::OutputPath("/workspace", "/data/recording", ".calib.db3"), "/workspace/recording.calib.db3");
}

TEST(ApplicationIO, TestOpen) {
    auto db{application::Open("", "")};
    EXPECT_FALSE(db.has_value());

    TemporaryFile const bag_file{".bag", "imaginary_content_so_the_file_gets_created"};
    db = application::Open(bag_file.Path().parent_path(), "");
    EXPECT_FALSE(db.has_value());

    // Here the database will get created because it does not already exist.
    {
        // NOTE(Jack): Put this in a local namespace so that the destructor gets called and we do not have to
        // simultaneous connections open to the DB at the same time when we try to initialize db_exists below.
        auto const db_new{application::Open(bag_file.Path().parent_path(), bag_file.Path())};
        EXPECT_TRUE(db_new.has_value());
    }

    // Here an already existing database will be opened.
    auto const db_exists{application::Open(bag_file.Path().parent_path(), bag_file.Path())};
    EXPECT_TRUE(db_exists.has_value());
}

TEST(ApplicationIO, TestSaveToml) {
    toml::table const table{{"workflow1", toml::table{{"type", "mono"}}}};

    TemporaryFile const file{".toml"};
    application::SaveToml(table, file.Path());
    EXPECT_EQ(toml::parse_file(file.Path().string()), table);

    EXPECT_THROW(application::SaveToml(table, "/nonexistent/calibration.toml"), std::runtime_error);
}
