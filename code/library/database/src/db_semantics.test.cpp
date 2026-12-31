#include "db_semantics.hpp"

#include <gtest/gtest.h>

#include "database/calib_db.hpp"

#include "serialization.hpp"
#include "sqlite_helpers.hpp"

using namespace reprojection;
using namespace reprojection::database;

TEST(DatabaseDbSemantics, TestAssetInsertThenRead) {
    auto const db{OpenCalibDb(":memory:", true)};

    EXPECT_FALSE(ReadAssetId(db.get(), AssetType::Camera, Name{"/cam0"}).has_value());

    AssetId const id{InsertAsset(db.get(), AssetType::Camera, Name{"/cam0"})};
    EXPECT_EQ(ReadAssetId(db.get(), AssetType::Camera, Name{"/cam0"}), id);
    // Both the asset type and name need to match.
    EXPECT_FALSE(ReadAssetId(db.get(), AssetType::Imu, Name{"/cam0"}).has_value());
    EXPECT_FALSE(ReadAssetId(db.get(), AssetType::Camera, Name{"/cam1"}).has_value());
}

TEST(DatabaseDbSemantics, TestWorkflowInsertThenRead) {
    auto const db{OpenCalibDb(":memory:", true)};

    // TODO(Jack): A workflow's signature is a foreign key into asset_groups, so the asset group must already exist
    // before a workflow can be inserted. Callers use AssetGroupSignature(asset_ids) to compute it. This dependency is
    // implicit. Should InsertWorkflowId() take the asset ids directly and insert or validate the group itself?
    std::vector<AssetId> const assets{InsertAsset(db.get(), AssetType::Camera, Name{"/cam0"})};
    AssetGroupInsert(db.get(), assets);
    std::string const signature{AssetGroupSignature(assets)};

    EXPECT_FALSE(ReadWorkflowId(db.get(), WorkflowType::Mono, signature).has_value());

    WorkflowId const id{InsertWorkflowId(db.get(), WorkflowType::Mono, signature)};
    EXPECT_EQ(ReadWorkflowId(db.get(), WorkflowType::Mono, signature), id);
    EXPECT_FALSE(ReadWorkflowId(db.get(), WorkflowType::Mono, "unknown_signature").has_value());
}

TEST(DatabaseDbSemantics, TestStepInsertThenReadByCacheKey) {
    auto const db{OpenCalibDb(":memory:", true)};

    StepId const id{InsertStep(db.get(), StepType::CameraInfo)};
    // Inserts at a new row everytime. Until we give it a cache key its identity is not set.
    EXPECT_NE(id, InsertStep(db.get(), StepType::CameraInfo));

    // InsertStep leaves the cache key null, so the step is only found after a key is set.
    EXPECT_FALSE(ReadStepId(db.get(), StepType::CameraInfo, Hash{"key"}).has_value());
    StepCacheKeysUpdate(db.get(), {{id, Hash{"key"}}});
    EXPECT_EQ(ReadStepId(db.get(), StepType::CameraInfo, Hash{"key"}), id);
}