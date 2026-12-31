#include "optimization/bundle_adjustment.hpp"

#include "calibration/calibration_utils.hpp"
#include "database/calib_db.hpp"
#include "hashing/hashing.hpp"
#include "logging/json.hpp"
#include "logging/logging.hpp"
#include "steps/bundle_adjustment.hpp"

#include "result_writer.hpp"
#include "utilities.hpp"

namespace reprojection::steps {

namespace {

auto const log{logging::Get("steps")};

}

BundleAdjustment::BundleAdjustment(AssetId const camera_id, StepId const targets_id, int const num_threads,
                                   StepId const camera_info_id, StepId const intrinsic_id, StepId const camera_poses_id,
                                   SqlitePtr const db)
    : camera_id_{camera_id},
      targets_id_{targets_id},
      num_threads_{num_threads},
      targets_{database::TargetsSelect(db.get(), targets_id, camera_id)},
      camera_info_{ValueOrThrow(database::CameraInfoSelect(db.get(), camera_info_id, camera_id))},
      intrinsic_{ValueOrThrow(database::IntrinsicSelect(db.get(), intrinsic_id, camera_id))},
      camera_poses_{database::CameraPosesSelect(db.get(), camera_poses_id, camera_id)} {}

Hash BundleAdjustment::CacheKey() const {
    return hashing::HashArgs(camera_id_.value, targets_id_.value, camera_info_, targets_, intrinsic_, camera_poses_);
}

void BundleAdjustment::Execute(StepId step_id, SqlitePtr const db) const {
    using BundleAdjustment = optimization::BundleAdjustment;

    BundleAdjustment::Problem const problem{
        BundleAdjustment::MonoProblem(camera_info_, {intrinsic_}, targets_, camera_poses_, true, camera_id_)};
    auto const [result, ceres_state]{BundleAdjustment::Solve(problem, num_threads_)};

    // NOTE(Jack): Here we update the problem with the optimized rig poses and camera states before we write it.
    BundleAdjustment::Problem const optimized_problem{problem, result.rig.frames, result.camera_states};
    WriteRigResult(db, step_id, {{camera_id_, targets_id_}}, optimized_problem);

    log->info(logging::ToOneLineJson(StepLogInfo{Type(), step_id}, {{"problem", problem}}));
    log->info(logging::ToOneLineJson(StepLogInfo{Type(), step_id},
                                     {{"result", result}, {"solver_summary", ceres_state.solver_summary}}));
}

}  // namespace reprojection::steps
