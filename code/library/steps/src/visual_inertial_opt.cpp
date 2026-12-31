#include "steps/visual_inertial_opt.hpp"

#include "database/calib_db.hpp"
#include "hashing/hashing.hpp"
#include "logging/json.hpp"
#include "logging/logging.hpp"
#include "optimization/visual_inertial.hpp"

#include "utilities.hpp"

namespace reprojection::steps {

namespace {

auto const log{logging::Get("steps")};

}

using VisualInertial = optimization::VisualInertial;

VisualInertialOpt::VisualInertialOpt(AssetId const imu_id, StepId const imu_data_id, AssetId const cam0_id,
                                     std::vector<CamStageIds> const& cams, StepId const spline_id,
                                     StepId const vi_extrinsic_init_id, StepId const stereo_rig_opt_id,
                                     int const num_threads, SqlitePtr const db)
    : imu_id_{imu_id},
      imu_data_id_{imu_data_id},
      imu_data_{database::ImuDataSelect(db.get(), imu_data_id, imu_id)},
      cam0_id_{cam0_id},
      spline_{
          std::make_unique<spline::Se3Spline>(database::ControlPointsSelect(db.get(), spline_id, cam0_id),
                                              ValueOrThrow(database::SplineInfoSelect(db.get(), spline_id, cam0_id)))},
      extrinsic_imu_rig_{ValueOrThrow(database::ExtrinsicSelect(db.get(), vi_extrinsic_init_id, imu_id, cam0_id))},
      gravity_{ValueOrThrow(database::GravitySelect(db.get(), vi_extrinsic_init_id))},
      num_threads_{num_threads} {
    // TODO(Jack): This loading loop is copied almost verbatim (except the optimization boolean flags and frame
    // loading). Can we avoid the copy and paste?
    ba_input_.reserve(std::size(cams));
    for (auto const& cam_i : cams) {
        cam_target_ids_.emplace(cam_i.asset_id, cam_i.targets_id);

        auto const camera_info{
            ValueOrThrow(database::CameraInfoSelect(db.get(), cam_i.camera_info_id, cam_i.asset_id))};
        auto const intrinsic{
            ValueOrThrow(database::IntrinsicSelect(db.get(), cam_i.bundle_adjustment_id, cam_i.asset_id))};
        auto const targets{database::TargetsSelect(db.get(), cam_i.targets_id, cam_i.asset_id)};

        // WARN(Jack): This is a super hack! What this does is protect us against the mono case where the
        // 'stereo_rig_opt_id' is not actually initialized. We need a better programmatic way to deal with this. This
        // hack here does not scale or cover the case one day when we actually support rig/cam0 non-identity extrinsics.
        Extrinsic extrinsic;
        if (cam_i.asset_id == cam0_id_) {
            extrinsic = Extrinsic(cam_i.asset_id, cam0_id_, Array6d::Zero());
        } else {
            // LCOV_EXCL_START
            extrinsic = ValueOrThrow(database::ExtrinsicSelect(db.get(), stereo_rig_opt_id, cam_i.asset_id, cam0_id_));
            // LCOV_EXCL_STOP
        }

        ba_input_.emplace_back(
            CameraProblemInput{cam_i.asset_id, camera_info, intrinsic, targets, extrinsic.se3_a_b, false, false});
    }
}

Hash VisualInertialOpt::CacheKey() const {
    Hash const initial_hash{hashing::HashArgs(imu_id_.value, imu_data_id_.value, cam0_id_.value, imu_data_,
                                              spline_->ControlPoints(), spline_->GetTimeHandler().t0_ns_,
                                              spline_->GetTimeHandler().delta_t_ns_, extrinsic_imu_rig_, gravity_)};

    // TODO(Jack): Logic copy and pasted from stereo opt step.
    // TODO(Jack): If we end up keeping the CameraProblemInput type we should add a serialize function for it directly!
    return std::ranges::fold_left(ba_input_, initial_hash, [this](Hash const& hash, auto const& camera) {
        return hashing::HashArgs(hash, camera.camera_id.value, cam_target_ids_.at(camera.camera_id).value,
                                 camera.camera_info, camera.intrinsic, camera.targets, camera.extrinsic,
                                 camera.optimize_intrinsic, camera.optimize_extrinsic);
    });
}

void VisualInertialOpt::Execute(StepId step_id, SqlitePtr const db) const {
    auto const problem{VisualInertial::MultiCamProblem(cam0_id_, *spline_, extrinsic_imu_rig_.se3_a_b, gravity_,
                                                       ba_input_, imu_data_)};
    auto const [result, ceres_state]{optimization::VisualInertial::Solve(problem, num_threads_)};

    // TODO(Jack): Add a to_json() for the vi result.
    // TOOD(Jack): Should we add a constructor/factory that just lets us update the se3 part?
    Extrinsic const extrinsic_imu_rig{imu_id_, cam0_id_, result.inertial_state.se3_imu_rig};
    log->info(logging::ToOneLineJson(StepLogInfo{Type(), step_id},
                                     {{"extrinsic", extrinsic_imu_rig},
                                      {"gravity", logging::Round(result.inertial_state.gravity_w)},  // LCOV_EXCL_LINE
                                      {"solver_summary", ceres_state.solver_summary}}));

    database::SplineInfoInsert(db.get(), step_id, cam0_id_, result.rig.spline.GetTimeHandler());
    database::ControlPointsInsert(db.get(), step_id, cam0_id_, result.rig.spline.ControlPoints());
    database::GravityInsert(db.get(), step_id, result.inertial_state.gravity_w);

    // Diagnostic output - reprojection errors
    VisualInertial::Problem const optimized_problem{problem, result.rig, result.inertial_state, result.camera_states};
    auto const ba_problem{optimization::ConvertProblem(optimized_problem)};
    auto const residuals{optimization::EvaluateResiduals(ba_problem)};

    // TODO(Jack): One day if we adopt a spline optimization Result type we can add a transform function to RigState
    // here like we do for the regular bundle adjustment.
    // NOTE(Jack): The camera intrinsics and extrinsics are constant here, but every step writes its full result so that
    // it can be used alone.
    std::vector<Extrinsic> extrinsics{extrinsic_imu_rig};
    for (auto const& camera : ba_input_) {
        auto const& state{result.camera_states.at(camera.camera_id)};
        database::IntrinsicInsert(db.get(), step_id, camera.camera_id, camera.camera_info.camera_model,
                                  {state.intrinsic.value});

        // The identity extrinsic of the reference camera is added by RigStateInsert().
        if (camera.camera_id != cam0_id_) {
            extrinsics.push_back({camera.camera_id, cam0_id_, state.extrinsic});  // LCOV_EXCL_LINE
        }
    }
    transforms::RigState const rig_state{cam0_id_, ba_problem.rig.frames, transforms::Extrinsics{extrinsics}};
    database::RigStateInsert(db.get(), step_id, cam_target_ids_.at(cam0_id_), rig_state);
    database::ReprojectionErrorsInsert(db.get(), step_id, cam_target_ids_, residuals);

    // Diagnostic output - imu errors
    ImuErrors const imu_errors{optimization::EvaluateImuError(imu_data_, extrinsic_imu_rig,
                                                              result.inertial_state.gravity_w, result.rig.spline)};
    database::ImuErrorsInsert(db.get(), step_id, imu_data_id_, imu_id_, imu_errors);
}

}  // namespace reprojection::steps
