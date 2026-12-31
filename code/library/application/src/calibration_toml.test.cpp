#include "calibration_toml.hpp"

#include <gtest/gtest.h>

#include <cmath>

#include "database/calib_db.hpp"
#include "testing_utilities/constants.hpp"
// cppcheck-suppress missingInclude
#include "testing_utilities/generated/calibration_config.hpp"

using namespace reprojection;

static constexpr std::string_view gt_result{R"(
        [workflow1]
        type = "visual_inertial"

        [workflow1.cam0]
        sensor_id = "/cam0/image_raw"
        camera_model = "double_sphere"
        intrinsics = [600.0, 360.0, 240.0, 0.1, 0.2]
        resolution = [480, 720]

        [workflow1.cam1]
        sensor_id = "/cam1/image_raw"
        camera_model = "double_sphere"
        intrinsics = [600.0, 360.0, 240.0, 0.1, 0.2]
        resolution = [480, 720]

        [workflow1.extrinsic0]
        step_id = 1
        frame_a = "/cam1/image_raw"
        frame_b = "/cam0/image_raw"
        tf_a_b = [[1.0, 0.0, 0.0, 4.0], [0.0, 1.0, 0.0, 5.0], [0.0, 0.0, 1.0, 6.0], [0.0, 0.0, 0.0, 1.0]]
    )"};

TEST(ApplicationCalibrationToml, TestCalibrationToml) {
    auto const db{database::OpenCalibDb(":memory:", true)};
    steps::CalibrationContext const context{
        steps::InitializeCalibration(toml::parse(testing_utilities::calibration_config), db)};

    // For this test it does not matter that all results come from the same step.
    StepId const step_id{database::GetOrCreateStep(db.get(), StepType::VisualInertialOpt, "").first};

    std::vector<CamStageIds> cam_stages;
    for (auto const& camera : context.assets.cameras) {
        database::CameraInfoInsert(db.get(), step_id, camera.id,
                                   {CameraModel::DoubleSphere, testing_utilities::image_bounds});
        database::IntrinsicInsert(db.get(), step_id, camera.id, CameraModel::DoubleSphere,
                                  {testing_utilities::double_sphere_intrinsics});
        cam_stages.push_back({camera.id, step_id, step_id, step_id, step_id});
    }

    AssetId const cam0_id{context.assets.cameras[0].id};
    AssetId const cam1_id{context.assets.cameras[1].id};
    database::ExtrinsicInsert(db.get(), step_id, {cam1_id, cam0_id, Array6d{0, 0, 0, 4, 5, 6}});

    toml::table const result{application::CalibrationToml(context, cam_stages, {{step_id, cam1_id, cam0_id}}, db)};
    EXPECT_EQ(result, toml::parse(gt_result));
}