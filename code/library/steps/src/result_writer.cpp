#include "result_writer.hpp"

#include "database/calib_db.hpp"

namespace reprojection::steps {

void WriteRigResult(SqlitePtr const db, StepId const step_id, std::map<AssetId, StepId> const& target_ids,
                    optimization::BundleAdjustment::Problem const& solution,
                    std::optional<Extrinsic> const& extrinsic_imu_rig) {
    auto rig_state{ToRigState(optimization::BundleAdjustment::Result{solution})};
    if (extrinsic_imu_rig) {
        auto extrinsics{rig_state.extrinsics.Values()};
        extrinsics.push_back(*extrinsic_imu_rig);
        rig_state.extrinsics = transforms::Extrinsics{extrinsics};
    }
    database::RigStateInsert(db.get(), step_id, target_ids.at(solution.rig.asset_id), rig_state);

    for (auto const& [camera_id, camera] : solution.cameras) {
        database::IntrinsicInsert(db.get(), step_id, camera_id, camera.camera_info.camera_model,
                                  camera.state.intrinsic);
    }

    database::ReprojectionErrorsInsert(db.get(), step_id, target_ids, EvaluateResiduals(solution));
}

}  // namespace reprojection::steps
