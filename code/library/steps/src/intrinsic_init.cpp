#include "steps/intrinsic_init.hpp"

#include <stdexcept>

#include "calibration/init_methods.hpp"
#include "database/calib_db.hpp"
#include "hashing/hashing.hpp"
#include "logging/json.hpp"
#include "logging/logging.hpp"
#include "types/value_or_throw.hpp"

namespace reprojection::steps {

namespace {

auto const log{logging::Get("steps")};

}

IntrinsicInit::IntrinsicInit(AssetId const camera_id, std::optional<double> const& focal_length, int const num_threads,
                             StepId const camera_info_id, StepId const targets_id, SqlitePtr const db)
    : camera_id_{camera_id},
      focal_length_{focal_length},
      num_threads_{num_threads},
      camera_info_{ValueOrThrow(database::CameraInfoSelect(db.get(), camera_info_id, camera_id))},
      targets_{database::TargetsSelect(db.get(), targets_id, camera_id)} {}

Hash IntrinsicInit::CacheKey() const {
    // NOTE(Jack): See FeatureExtraction::CacheKey() comment as to why we need the camera asset id.
    return hashing::HashArgs(camera_id_.value, focal_length_ ? *focal_length_ : false, camera_info_, targets_);
}

void IntrinsicInit::Execute(StepId const step_id, SqlitePtr const db) const {
    auto const intrinsic{calibration::InitializeIntrinsics(camera_info_.camera_model, focal_length_,
                                                           camera_info_.bounds.v_max, camera_info_.bounds.u_max,
                                                           targets_, num_threads_)};
    if (not intrinsic.has_value()) {
        // LCOV_EXCL_START
        log->error(logging::ToOneLineJson(StepLogInfo{Type(), step_id, camera_id_},
                                          {{"msg", "Failed to initialize intrinsics."}}));
        throw std::runtime_error("IntrinsicInit: failed to initialize intrinsics.");
        // LCOV_EXCL_STOP
    }

    log->info(logging::ToOneLineJson(
        StepLogInfo{Type(), step_id, camera_id_},
        {{"camera_model", ToString(camera_info_.camera_model)}, {"intrinsic", logging::Round(*intrinsic)}}));

    database::IntrinsicInsert(db.get(), step_id, camera_id_, camera_info_.camera_model, Intrinsic{*intrinsic});
}

}  // namespace reprojection::steps
