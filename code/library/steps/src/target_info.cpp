#include "steps/target_info.hpp"

#include "database/calib_db.hpp"
#include "hashing/hashing.hpp"
#include "logging/logging.hpp"

namespace reprojection::steps {

namespace {

auto const log{logging::Get("steps")};

}

TargetInfoStep::TargetInfoStep(AssetId target_id, config::Config::Target const& target)
    : target_id_{target_id}, target_{target} {}

Hash TargetInfoStep::CacheKey() const { return hashing::HashArgs(target_id_.value, target_); }

void TargetInfoStep::Execute(StepId step_id, SqlitePtr const db) const {
    TargetInfo const target_info{target_.target_type, target_.size[0], target_.size[1], target_.unit_dimension,
                                 target_.asymmetric};

    log->info(logging::ToOneLineJson(StepLogInfo{Type(), step_id, target_id_},
                                     {{"target_info",
                                       {{"target_type", ToString(target_info.target_type)},  // LCOV_EXCL_LINE
                                        {"rows", target_info.height},
                                        {"cols", target_info.width},
                                        {"unit_dimension", target_info.unit_dimension},
                                        {"asymmetric", target_info.asymmetric}}}}));

    database::TargetInfoInsert(db.get(), step_id, target_id_, target_info);
}

}  // namespace reprojection::steps
