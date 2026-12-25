#include "logging/json.hpp"

#include <gtest/gtest.h>

#include "types/transform_types.hpp"

using namespace reprojection;
using logging::Json;

TEST(LoggingJson, TestExtrinsic) {
    Array6d const se3_a_b{0.1234567, -1, 0, 1, 2, 3};
    Extrinsic const data{AssetId{1}, AssetId{2}, se3_a_b};

    std::string const result{Json(data).dump()};

    EXPECT_EQ(result, R"({"frame_a":1,"frame_b":2,"se3_a_b":[0.123457,-1.0,0.0,1.0,2.0,3.0]})");
}

TEST(LoggingJson, TestRigState) {
    Frames const rig_poses{Frame{1, Array6d::Ones()}, Frame{2, Array6d::Ones()}};
    Extrinsic const extrinsic_1{AssetId{1}, AssetId{2}, Array6d::Ones()};
    Extrinsic const extrinsic_2{AssetId{2}, AssetId{3}, Array6d::Ones()};
    transforms::RigState const data{AssetId{1}, rig_poses, transforms::Extrinsics{{extrinsic_1, extrinsic_2}}};

    std::string const result{Json(data).dump()};

    EXPECT_EQ(result, R"({"rig_frame_asset_id":1,"num_poses":2,"extrinsics":[)"
                      R"({"frame_a":1,"frame_b":2,"se3_a_b":[1.0,1.0,1.0,1.0,1.0,1.0]},)"
                      R"({"frame_a":2,"frame_b":3,"se3_a_b":[1.0,1.0,1.0,1.0,1.0,1.0]}]})");
}

TEST(LoggingJson, TestBaCameraState) {
    Array6d const extrinsic{0.1234567, -1, 0, 1, 2, 3};
    CameraState const data{Intrinsic{Array3d{1.23456, -2, 0}}, extrinsic};

    std::string const result{Json(data).dump()};

    EXPECT_EQ(result, R"({"intrinsic":[1.235,-2.0,0.0],"extrinsic":[0.123457,-1.0,0.0,1.0,2.0,3.0]})");
}

TEST(LoggingJson, TestBaResult) {
    Frames const rig_poses{Frame{1, Array6d::Ones()}, Frame{2, Array6d::Ones()}};
    std::map<AssetId, CameraState> const camera_states{{AssetId{1}, {Intrinsic{Array3d::Ones()}, Array6d::Ones()}},
                                                       {AssetId{2}, {Intrinsic{Array3d::Ones()}, Array6d::Ones()}}};

    optimization::BundleAdjustment::Result const data{AssetId{1}, rig_poses, camera_states};

    std::string const result{Json(data).dump()};

    EXPECT_EQ(result, R"({"rig_frame_asset_id":1,"num_poses":2,"camera_states":[)"
                      R"({"asset_id":1,"state":{"intrinsic":[1.0,1.0,1.0],"extrinsic":[1.0,1.0,1.0,1.0,1.0,1.0]}},)"
                      R"({"asset_id":2,"state":{"intrinsic":[1.0,1.0,1.0],"extrinsic":[1.0,1.0,1.0,1.0,1.0,1.0]}}]})");
}

TEST(LoggingJson, TestAssets) {
    config::Config::Camera const config{CameraModel::DoubleSphere, std::nullopt, 0, "/cam0"};
    Asset<config::Config::Camera> const camera{AssetId{1}, config};
    Asset<config::Config::Imu> const imu{AssetId{2}, {"/imu0"}};

    EXPECT_EQ(Json(camera).dump(), R"({"sensor_name":"/cam0","asset_id":1})");
    EXPECT_EQ(Json(imu).dump(), R"({"sensor_name":"/imu0","asset_id":2})");
}

TEST(LoggingJson, TestCeresSolverSummary) {
    ceres::Solver::Summary const data;

    std::string const result{Json(data).dump()};

    EXPECT_EQ(result, R"({"initial_cost":-1.0,"final_cost":-1.0,"num_successful_steps":-1,"num_unsuccessful_steps":-1,)"
                      R"("num_threads_given":-1,"num_threads_used":-1,"msg":"ceres::Solve was not called."})");
}
