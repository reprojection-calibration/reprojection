#include "steps/initialize_workflow.hpp"

#include <optional>
#include <ranges>

#include "database/calib_db.hpp"
#include "logging/logging.hpp"

namespace reprojection::steps {

namespace {

auto const log{logging::Get("steps")};

// NOTE(Jack): The configured sensors decide which workflow we run. A visual-inertial calibration can have one or more
// cameras.
WorkflowType ToWorkflowType(CalibrationAssets const& assets) {
    if (assets.imu.has_value()) {
        return WorkflowType::VisualInertial;
    } else if (std::size(assets.cameras) > 1) {
        return WorkflowType::Stereo;
    } else {
        return WorkflowType::Mono;
    }
}

}  // namespace

CalibrationContext InitializeCalibration(toml::table const& cfg_table, SqlitePtr const db) {
    config::Config const config{config::Config::Parse(cfg_table)};
    CalibrationAssets const assets{CreateCalibrationAssets(config, db)};

    return CreateCalibrationContext(config.application, assets, db);
}

CalibrationContext CreateCalibrationContext(config::Config::Application const& application,
                                            CalibrationAssets const& assets, SqlitePtr const db) {
    InsertAssetGroups(assets, db);
    WorkflowType const workflow_type{ToWorkflowType(assets)};
    WorkflowId const workflow_id{database::GetOrCreateWorkflow(db.get(), workflow_type, assets.All())};
    log->info(logging::ToOneLineJson({{"workflow", ToString(workflow_type)}, {"workflow_id", workflow_id.value}}));

    return {application, assets, workflow_type, workflow_id};
}

CalibrationAssets CreateCalibrationAssets(config::Config const& cfg, SqlitePtr const db) {
    CalibrationAssets assets;

    // Add all the cameras.
    for (auto const& camera : cfg.cameras) {
        AssetId const camera_id{database::GetOrCreateAsset(db.get(), AssetType::Camera, camera.sensor_name)};
        assets.cameras.push_back({camera_id, camera});
    }

    // Add the target.
    // TODO(Jack): Add ability to pass/add a name from the user config.
    AssetId const target_id{database::GetOrCreateAsset(db.get(), AssetType::Target, "target")};
    assets.target = {target_id, cfg.target};

    // Add the imu if it exists.
    if (cfg.imu) {
        AssetId const imu_id{database::GetOrCreateAsset(db.get(), AssetType::Imu, Name{cfg.imu->sensor_name})};
        assets.imu = {imu_id, *cfg.imu};
    }

    return assets;
}

void InsertAssetGroups(CalibrationAssets const& assets, SqlitePtr const db) {
    auto const asset_ids{assets.All()};

    // The complete calibration asset group.
    database::AssetGroupInsert(db.get(), asset_ids);

    // Each individual asset.
    // TODO(Jack): Here we see the problem of the naming - "asset groups" would lead the normal person to believe there
    // is probably at least two or more assets in any group, but that is not true! We need a name that reflects better
    // it is simple a unique asset based identifier for worklow components.
    for (auto const& asset_id : asset_ids) {
        database::AssetGroupInsert(db.get(), {asset_id});
    }

    // Add the entire camera group and all camera pairs - used in stereo extrinsic initialization (at minimum).
    database::AssetGroupInsert(db.get(), assets.AllCameras());
    for (auto const& camera_id_b : assets.cameras | std::views::drop(1)) {
        // WARN(Jack): Hardcoded importance of the first camera!
        auto const& camera_id_a{assets.cameras.front()};

        database::AssetGroupInsert(db.get(), {camera_id_a.id, camera_id_b.id});
    }

    if (assets.imu.has_value()) {
        // The spline init asset group.
        database::AssetGroupInsert(db.get(), {assets.cameras.front().id, assets.imu->id});

        // TODO(Jack): Can we assemble these ids in a more eloquent way?
        std::vector<AssetId> data;
        for (auto const& cam : assets.cameras) {
            // cppcheck-suppress useStlAlgorithm
            data.push_back(cam.id);
        }
        data.push_back(assets.imu->id);

        // The visual inertial optimization asset group.
        database::AssetGroupInsert(db.get(), data);
    }
}

}  // namespace reprojection::steps
