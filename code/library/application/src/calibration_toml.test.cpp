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

        [workflow1.extrinsic1]
        step_id = 1
        frame_a = "/imu0"
        frame_b = "/cam0/image_raw"
        tf_a_b = [[1.0, 0.0, 0.0, 1.0], [0.0, 1.0, 0.0, 2.0], [0.0, 0.0, 1.0, 3.0], [0.0, 0.0, 0.0, 1.0]]
    )"};

TEST(ApplicationCalibrationToml, TestCalibrationToml) {
    auto const db{database::OpenCalibDb(":memory:", true)};
    steps::CalibrationContext const context{
        steps::InitializeCalibration(toml::parse(testing_utilities::calibration_config), db)};

    WorkflowId const workflow_id{context.workflow_id};
    auto const& cameras{context.assets.cameras};
    AssetId const imu_id{context.assets.imu->id};

    // The last step of the workflow has all results.
    StepId const step_id{database::GetOrCreateStep(db.get(), StepType::VisualInertialOpt, "").first};
    database::WorkflowStepUpsert(db.get(), workflow_id, step_id, StepType::VisualInertialOpt,
                                 {cameras[0].id, cameras[1].id, imu_id});
    database::ExtrinsicInsert(db.get(), step_id, {cameras[1].id, cameras[0].id, Array6d{0, 0, 0, 4, 5, 6}});
    database::ExtrinsicInsert(db.get(), step_id, {imu_id, cameras[0].id, Array6d{0, 0, 0, 1, 2, 3}});

    // A newer step that does not belong to the workflow (ex. from a run with other sensors) must be ignored.
    StepId const other_id{database::GetOrCreateStep(db.get(), StepType::VisualInertialOpt, "other").first};

    for (auto const& camera : cameras) {
        StepId const camera_info_id{database::GetOrCreateStep(db.get(), StepType::CameraInfo, "").first};
        database::WorkflowStepUpsert(db.get(), workflow_id, camera_info_id, StepType::CameraInfo, {camera.id});
        database::CameraInfoInsert(db.get(), camera_info_id, camera.id,
                                   {CameraModel::DoubleSphere, testing_utilities::image_bounds});

        database::IntrinsicInsert(db.get(), step_id, camera.id, CameraModel::DoubleSphere,
                                  {testing_utilities::double_sphere_intrinsics});
        database::IntrinsicInsert(db.get(), other_id, camera.id, CameraModel::DoubleSphere,
                                  {2 * testing_utilities::double_sphere_intrinsics});
    }

    EXPECT_EQ(application::CalibrationToml(context, db), toml::parse(gt_result));
}
