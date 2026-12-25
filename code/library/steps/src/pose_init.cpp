
#include "steps/pose_init.hpp"

#include "calibration/init_methods.hpp"
#include "database/calib_db.hpp"
#include "hashing/hashing.hpp"
#include "logging/json.hpp"
#include "logging/logging.hpp"
#include "optimization/bundle_adjustment.hpp"

#include "utilities.hpp"

namespace reprojection::steps {

namespace {

auto const log{logging::Get("steps")};

}

PoseInit::PoseInit(AssetId camera_id, StepId targets_id, StepId camera_info_id, StepId intrinsic_id, SqlitePtr const db)
    : camera_id_{camera_id},
      targets_id_{targets_id},
      targets_{database::TargetsSelect(db.get(), targets_id, camera_id)},
      camera_info_{ValueOrThrow(database::CameraInfoSelect(db.get(), camera_info_id, camera_id))},
      intrinsic_{ValueOrThrow(database::IntrinsicSelect(db.get(), intrinsic_id, camera_id))} {}

Hash PoseInit::CacheKey() const {
    return hashing::HashArgs(camera_id_.value, targets_id_.value, targets_, camera_info_, intrinsic_);
}

void PoseInit::Execute(StepId step_id, SqlitePtr const db) const {
    using BundleAdjustment = optimization::BundleAdjustment;

    Frames const camera_poses{calibration::PoseInitialization(camera_info_, targets_, intrinsic_)};

    // TODO(Jack): It is a little crazy how we go from Ba::Problem to Ba::Result to RigState for the output and logging
    // here. But we are currently searching for the stable abstractions and this is where we landed, it will probably
    // change.
    BundleAdjustment::Problem const problem{
        BundleAdjustment::SingleCamProblem(camera_info_, intrinsic_, targets_, camera_poses, {}, camera_id_)};
    auto const rig_state{ToRigState(BundleAdjustment::Result(problem))};

    database::RigStateInsert(db.get(), step_id, targets_id_, rig_state);
    auto const errors{EvaluateResiduals(problem)};
    database::ReprojectionErrorsInsert(db.get(), step_id, {{camera_id_, targets_id_}}, errors);

    // TODO(Jack): That we log the problem here is a little confusing as it is not really a problem but a result, but I
    // think it gives all the information the user could possibly want. But I think there exists a better naming or
    // abstraction somewhere out there.
    log->info(logging::ToOneLineJson(StepLogInfo{Type(), step_id}, {{"problem", problem}}));
}

}  // namespace reprojection::steps
