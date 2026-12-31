#include "database/calib_db.hpp"

#include <format>
#include <ranges>

#include "database/sqlite_exception.hpp"
// cppcheck-suppress missingInclude
#include "generated/sql.hpp"

#include "db_semantics.hpp"
#include "serialization.hpp"
#include "sqlite_helpers.hpp"
#include "toml_converters.hpp"

namespace reprojection::database {

SqlitePtr OpenCalibDb(std::filesystem::path const& db_path, bool const create, bool const read_only) {
    if (create and read_only) {
        throw std::runtime_error(
            "You requested to open a database object with both options 'create' and 'read_only' true. This is "
            "an invalid combination as creating a database requires writing to it!");
    }

    sqlite3* db{nullptr};
    int code;
    if (create) {
        code = sqlite3_open_v2(db_path.c_str(), &db, SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE, nullptr);
    } else if (read_only) {
        code = sqlite3_open_v2(db_path.c_str(), &db, SQLITE_OPEN_READONLY, nullptr);
    } else {
        code = sqlite3_open_v2(db_path.c_str(), &db, SQLITE_OPEN_READWRITE, nullptr);
    }

    if (code != SQLITE_OK) {
        // TODO(Jack): Is it valid here to try to get an error message here from an improperly opened db pointer?
        // TODO(Jack): Do we need to close the database here?
        throw SqliteException(db);  // LCOV_EXCL_LINE
    }

    if (read_only) {
        ExecuteStatement("PRAGMA foreign_keys = ON;", db);
    } else {
        InitializeCalibDb(db);
    }

    // WARN(Jack): This lambda here is our way of ensuring (at least I hope so), the proper closure/destruction of the
    // db. Note that every place that we create a SqlitePtr we need to pass this lambda which is a little hacky. But
    // hopefully this function is the only function we ever use to open a calibration database and therefore it won't be
    // a problem.
    return SqlitePtr{db, [](sqlite3* const db) { sqlite3_close_v2(db); }};
}

void InitializeCalibDb(sqlite3* const db) {
    ExecuteStatement(sql_statements::asset_groups_table, db);
    ExecuteStatement(sql_statements::assets_table, db);
    ExecuteStatement(sql_statements::camera_info_table, db);
    ExecuteStatement(sql_statements::camera_poses_table, db);
    ExecuteStatement(sql_statements::control_points_table, db);
    ExecuteStatement(sql_statements::extracted_targets_table, db);
    ExecuteStatement(sql_statements::extrinsics_table, db);
    ExecuteStatement(sql_statements::gravity_table, db);
    ExecuteStatement(sql_statements::images_table, db);
    ExecuteStatement(sql_statements::imu_data_table, db);
    ExecuteStatement(sql_statements::imu_errors_table, db);
    ExecuteStatement(sql_statements::intrinsics_table, db);
    ExecuteStatement(sql_statements::reprojection_errors_table, db);
    ExecuteStatement(sql_statements::spline_info_table, db);
    ExecuteStatement(sql_statements::steps_table, db);
    ExecuteStatement(sql_statements::target_info_table, db);
    ExecuteStatement(sql_statements::workflow_assets_table, db);
    ExecuteStatement(sql_statements::workflow_steps_table, db);
    ExecuteStatement(sql_statements::workflows_table, db);

    // This trigger enforces that when a step becomes unreferenced (i.e. it does not belong to any workflow) it gets
    // deleted. This should keep the database clean.
    ExecuteStatement(sql_statements::steps_delete_trigger, db);

    // NOTE(Jack): We use the foreign key constraint between some tables to enforce data consistency. For
    // example a row in the extracted targets table can only possibly exist if there is a corresponding entry in the
    // images table.
    //
    // That being said sqlite has the foreign key option off by default (https://sqlite.org/foreignkeys.html) so
    // we need to manually turn it on here, and for each database connection.
    ExecuteStatement("PRAGMA foreign_keys = ON;", db);
}

void AssetGroupInsert(sqlite3* const db, std::vector<AssetId> const& asset_ids) {
    auto const binder{[asset_ids](sqlite3_stmt* const stmt) { Bind(stmt, 1, AssetGroupSignature(asset_ids)); }};

    ExecuteStatement(sql_statements::asset_groups_insert, binder, db);
}

AssetId GetOrCreateAsset(sqlite3* const db, AssetType const type, Name const& name) {
    if (auto const result{ReadAssetId(db, type, name)}) {
        return *result;
    } else {
        return InsertAsset(db, type, name);
    }
}

WorkflowId GetOrCreateWorkflow(sqlite3* const db, WorkflowType const type, std::vector<AssetId> const& assets) {
    std::string const signature{AssetGroupSignature(assets)};

    WorkflowId id;
    if (auto const result{ReadWorkflowId(db, type, signature)}) {
        id = *result;
    } else {
        id = InsertWorkflowId(db, type, signature);
    }

    // NOTE(Jack): This is a unique component of the workflow creation that we do not find in the step or asset
    // "GetOrCreate" methods.
    WorkflowAssetsReplace(db, id, assets);

    return id;
}

void WorkflowAssetsReplace(sqlite3* const db, WorkflowId const workflow_id, std::vector<AssetId> const& asset_ids) {
    // WARN(Jack): Because sqlite does not allow transactions inside transactions we have to handroll the loop
    // workflow_assets_insert loop below instead of using the batch execute function. That is because we want the
    // workflow_assets_delete and then the new insertion to be one atomic transaction.
    SqlTransaction transaction{db};

    ExecuteStatement(
        sql_statements::workflow_assets_delete,
        [workflow_id](sqlite3_stmt* const stmt) { Bind(stmt, 1, workflow_id.value); }, db);

    // TODO(Jack): It is important to note that exactly here the order of the asset_id vector becomes the index of the
    // asset. It does not require a "fix" necessarily but this sort of implicit behavior is something we need to keep
    // our eye on!
    for (std::size_t index{0}; index < std::size(asset_ids); ++index) {
        ExecuteStatement(
            sql_statements::workflow_assets_insert,
            [&](sqlite3_stmt* const stmt) {
                Bind(stmt, 1, workflow_id.value);
                Bind(stmt, 2, asset_ids[index].value);
                Bind(stmt, 3, index);
            },
            db);
    }

    transaction.Commit();
}

void WorkflowStepUpsert(sqlite3* const db, WorkflowId const workflow_id, StepId const step_id, StepType const step_type,
                        std::vector<AssetId> const& asset_ids) {
    auto const binder{[workflow_id, step_id, step_type, asset_ids](sqlite3_stmt* const stmt) {
        Bind(stmt, 1, workflow_id.value);
        Bind(stmt, 2, step_id.value);
        Bind(stmt, 3, ToString(step_type));
        Bind(stmt, 4, AssetGroupSignature(asset_ids));
    }};

    ExecuteStatement(sql_statements::workflow_steps_upsert, binder, db);
}

std::expected<StepId, std::string> WorkflowStepSelect(sqlite3* const db, WorkflowId const workflow_id,
                                                      StepType const step_type, std::vector<AssetId> const& asset_ids) {
    std::string const type{ToString(step_type)};
    std::string const signature{AssetGroupSignature(asset_ids)};

    // TODO(Jack): Instead of manually filtering here we could add an sql query that does it itself. But for now this
    // works.
    std::optional<StepId> step_id;
    ExecuteQuery(db, sql_statements::workflow_steps_select_all, nullptr, [&](sqlite3_stmt* const stmt) {
        auto const text{[stmt](int const col) {
            return std::string_view{reinterpret_cast<char const*>(sqlite3_column_text(stmt, col))};
        }};

        if (sqlite3_column_int64(stmt, 0) == workflow_id.value and text(2) == type and text(3) == signature) {
            step_id = StepId{sqlite3_column_int64(stmt, 1)};
        }
    });

    if (step_id) {
        return *step_id;
    } else {
        return std::unexpected(
            std::format("{{'database::': '{}', 'workflow_id': {}, 'step_type': '{}', 'asset_group_signature': '{}'}}",
                        "WorkflowStepSelect", workflow_id.value, type, signature));
    }
}

// TODO(Jack): The semantics are confusing because while the cache_key is passed here it is never written into the
// step, it is only used to check for a cache hit or not. To actually write the cache key to the db you need to call
// StepCacheKeyUpdate.
std::pair<StepId, CacheStatus> GetOrCreateStep(sqlite3* const db, StepType const type, Hash const& cache_key) {
    auto const result{ReadStepId(db, type, cache_key)};
    if (result.has_value()) {
        return std::make_pair(*result, CacheStatus::CacheHit);
    }

    return std::make_pair(InsertStep(db, type), CacheStatus::CacheMiss);
}

// TODO(Jack): How do we handle the case when we are asked to complete a step which does not exist? Throw? Does it
// already do that?
void StepCacheKeyUpdate(sqlite3* const db, StepId const step_id, Hash const& cache_key) {
    auto const binder{[step_id, cache_key](sqlite3_stmt* const stmt) {
        Bind(stmt, 1, cache_key.value);
        Bind(stmt, 2, step_id.value);
    }};

    ExecuteStatement(sql_statements::steps_update_cache_key, binder, db);
}

// NOTE(Jack): We added this because when we added the calibration for databases with already extracted data we needed
// to manually update several steps cache keys. To ensure that we did not mangle the database we needed to do this
// inside of a transaction. Because the transaction is private to the database/ module we needed to implement this
// function here and call it from outside. That was a better abstraction than making the sql transaction type public.
void StepCacheKeysUpdate(sqlite3* const db, std::map<StepId, Hash> const& cache_keys) {
    SqlTransaction transaction{db};

    for (auto const& [step_id, cache_key] : cache_keys) {
        StepCacheKeyUpdate(db, step_id, cache_key);
    }

    transaction.Commit();
}

void CameraInfoInsert(sqlite3* const db, StepId const step_id, AssetId const asset_id, CameraInfo const& camera_info) {
    auto const binder{[step_id, asset_id, camera_info](sqlite3_stmt* const stmt) {
        Bind(stmt, 1, step_id.value);
        Bind(stmt, 2, asset_id.value);
        Bind(stmt, 3, ToString(camera_info.camera_model));
        Bind(stmt, 4, static_cast<int64_t>(camera_info.bounds.v_max));
        Bind(stmt, 5, static_cast<int64_t>(camera_info.bounds.u_max));
    }};

    ExecuteStatement(sql_statements::camera_info_insert, binder, db);
}

std::expected<CameraInfo, std::string> CameraInfoSelect(sqlite3* const db, StepId const step_id,
                                                        AssetId const asset_id) {
    std::optional<CameraInfo> camera_info{std::nullopt};

    ExecuteQuery(
        db, sql_statements::camera_info_select,
        [step_id, asset_id](sqlite3_stmt* const stmt) {
            Bind(stmt, 1, step_id.value);
            Bind(stmt, 2, asset_id.value);
        },
        [&camera_info](sqlite3_stmt* const stmt) {
            CameraInfo result;
            result.camera_model = ToCameraModel(reinterpret_cast<char const*>(sqlite3_column_text(stmt, 0)));
            result.bounds.v_max = sqlite3_column_int(stmt, 1);
            result.bounds.v_min = 0;
            result.bounds.u_max = sqlite3_column_int(stmt, 2);
            result.bounds.u_min = 0;

            camera_info = result;
        });

    if (camera_info) {
        return *camera_info;
    } else {
        return std::unexpected(std::format("{{'database::': '{}', 'step_id': {}, 'asset_id': {}}}", "CameraInfoSelect",
                                           step_id.value, asset_id.value));
    }
}

void CameraPosesInsert(sqlite3* const db, StepId const step_id, StepId source_step_id, AssetId const asset_id,
                       Frames const& camera_poses) {
    auto const binder{[step_id, source_step_id, asset_id](sqlite3_stmt* const stmt, auto const& data_i) {
        auto const& [timestamp_ns, frame] = data_i;

        Bind(stmt, 1, step_id.value);
        Bind(stmt, 2, source_step_id.value);
        Bind(stmt, 3, asset_id.value);
        Bind(stmt, 4, timestamp_ns);
        BindEigenColumn<Array6d>(stmt, 5, frame.value);
    }};

    BatchExecuteStatement(sql_statements::camera_poses_insert, camera_poses, binder, db);
}

Frames CameraPosesSelect(sqlite3* const db, StepId step_id, AssetId asset_id) {
    Frames data;

    ExecuteQuery(
        db, sql_statements::camera_poses_select,
        [step_id, asset_id](sqlite3_stmt* const stmt) {
            Bind(stmt, 1, step_id.value);
            Bind(stmt, 2, asset_id.value);
        },
        [&data](sqlite3_stmt* const stmt) {
            uint64_t const timestamp_ns{static_cast<uint64_t>(sqlite3_column_int64(stmt, 0))};
            Array6d const loaded{ReadEigenColumn<6>(stmt, 1)};

            data.insert(Frame{timestamp_ns, loaded});
        });

    return data;
}  // LCOV_EXCL_LINE

void ControlPointsInsert(sqlite3* const db, StepId const step_id, AssetId const asset_id,
                         spline::Matrix2NXd const& data) {
    // NOTE(Jack): This lets use treat the columns of the eigen matrix like a regular type that we can iterate over.
    // This is required to be compatible with BatchExecuteStatement().
    auto indexed_control_point_columns{[](auto const& control_points) {
        return std::views::iota(0, static_cast<int>(control_points.cols())) |
               std::views::transform(
                   [&control_points](int const i) { return std::pair{i, Array6d{control_points.col(i)}}; });
    }};

    auto const binder{[step_id, asset_id](sqlite3_stmt* const stmt, auto const& data_i) {
        auto const& [i, control_point]{data_i};

        Bind(stmt, 1, step_id.value);
        Bind(stmt, 2, asset_id.value);
        Bind(stmt, 3, static_cast<int64_t>(i));
        BindEigenColumn<Array6d>(stmt, 4, control_point);
    }};

    BatchExecuteStatement(sql_statements::control_points_insert, indexed_control_point_columns(data), binder, db);
}

spline::Matrix2NXd ControlPointsSelect(sqlite3* const db, StepId const step_id, AssetId const asset_id) {
    std::vector<Eigen::Matrix<double, 6, 1>> points;
    ExecuteQuery(
        db, sql_statements::control_points_select,
        [step_id, asset_id](sqlite3_stmt* const stmt) {
            Bind(stmt, 1, step_id.value);
            Bind(stmt, 2, asset_id.value);
        },
        [&points](sqlite3_stmt* stmt) { points.emplace_back(ReadEigenColumn<6>(stmt, 1)); });

    // NOTE(Jack): This only works because in the sql statement we load them ordered by the idx (ex. ORDER BY idx
    // ASC). If we did not do that then we would need to use the idx itself to place the control points in the right
    // column.
    spline::Matrix2NXd control_points(6, std::size(points));
    for (size_t i{0}; i < std::size(points); ++i) {
        control_points.col(i) = points[i];
    }

    return control_points;
}

// NOTE(Jack): This "source_step_id" idea here is an important part of establishing a foreign key relationship
// between two data tables.
void TargetsInsert(sqlite3* const db, StepId const step_id, StepId const source_step_id, AssetId const asset_id,
                   TargetSamples const& data) {
    auto const binder{[step_id, source_step_id, asset_id](sqlite3_stmt* const stmt, auto const& data_i) {
        auto const& [timestamp_ns, target]{data_i};

        protobuf_serialization::ExtractedTargetProto const serialized{Serialize(target)};
        std::string buffer;
        if (not serialized.SerializeToString(&buffer)) {
            throw std::runtime_error(  // LCOV_EXCL_LINE
                std::format("ExtractedTargetProto.SerializeToString() failed: step_id '{}', source_step_id '{}', "
                            "asset_id '{}', timestamp_ns '{}'",
                            step_id.value, source_step_id.value, asset_id.value, timestamp_ns));  // LCOV_EXCL_LINE
        }

        Bind(stmt, 1, step_id.value);
        Bind(stmt, 2, source_step_id.value);
        Bind(stmt, 3, asset_id.value);
        Bind(stmt, 4, timestamp_ns);
        BindBlob(stmt, 5, std::as_bytes(std::span{buffer}));
    }};

    BatchExecuteStatement(sql_statements::extracted_targets_insert, data, binder, db);
}

TargetSamples TargetsSelect(sqlite3* const db, StepId const step_id, AssetId const asset_id) {
    TargetSamples data;

    ExecuteQuery(
        db, sql_statements::extracted_targets_select,
        [step_id, asset_id](sqlite3_stmt* const stmt) {
            Bind(stmt, 1, step_id.value);
            Bind(stmt, 2, asset_id.value);
        },
        [&data](sqlite3_stmt* const stmt) {
            uint64_t const timestamp_ns{static_cast<uint64_t>(sqlite3_column_int64(stmt, 0))};

            auto const blob{SqliteBlob(stmt, 1)};
            protobuf_serialization::ExtractedTargetProto serialized;
            serialized.ParseFromArray(std::data(blob), static_cast<int>(std::size(blob)));

            auto const deserialized{Deserialize(serialized)};
            if (not deserialized) {
                throw std::runtime_error(std::format(  // LCOV_EXCL_LINE
                    "ExtractedTargetProto.ParseFromArray()/Deserialize() failed: "
                    "timestamp_ns '{}'",  // LCOV_EXCL_LINE
                    timestamp_ns));       // LCOV_EXCL_LINE
            }

            data.insert({timestamp_ns, deserialized.value()});
        });

    return data;
}  // LCOV_EXCL_LINE

void ExtrinsicInsert(sqlite3* const db, StepId step_id, Extrinsic const& extrinsic) {
    auto const binder{[step_id, extrinsic](sqlite3_stmt* const stmt) {
        Bind(stmt, 1, step_id.value);
        Bind(stmt, 2, extrinsic.frame_a.value);
        Bind(stmt, 3, extrinsic.frame_b.value);
        BindEigenColumn<Array6d>(stmt, 4, extrinsic.se3_a_b);
    }};

    ExecuteStatement(sql_statements::extrinsics_insert, binder, db);
}

std::expected<Extrinsic, std::string> ExtrinsicSelect(sqlite3* const db, StepId const step_id, AssetId const asset_a_id,
                                                      AssetId const asset_b_id) {
    std::optional<Array6d> se3_a_b{std::nullopt};

    ExecuteQuery(
        db, sql_statements::extrinsics_select,
        [step_id, asset_a_id, asset_b_id](sqlite3_stmt* const stmt) {
            Bind(stmt, 1, step_id.value);
            Bind(stmt, 2, asset_a_id.value);
            Bind(stmt, 3, asset_b_id.value);
        },
        [&se3_a_b](sqlite3_stmt* const stmt) { se3_a_b = ReadEigenColumn<6>(stmt, 0); });

    if (se3_a_b) {
        return Extrinsic{asset_a_id, asset_b_id, *se3_a_b};
    } else {
        return std::unexpected(std::format("{{'database::': '{}', 'step_id': {}, 'asset_a_id': {}, 'asset_b_id': {}}}",
                                           "ExtrinsicSelect", step_id.value, asset_a_id.value, asset_b_id.value));
    }
}

// TODO(Jack): Should gravity be assocaited with any asset or any other piece of information? Currently the way we
// store it we have no idea about what frame its in or anything else besides which step it comes from.
void GravityInsert(sqlite3* const db, StepId const step_id, Vector3d const& gravity) {
    auto const binder{[step_id, gravity](sqlite3_stmt* const stmt) {
        Bind(stmt, 1, step_id.value);
        BindEigenColumn<Vector3d>(stmt, 2, gravity);
    }};

    ExecuteStatement(sql_statements::gravity_insert, binder, db);
}

std::expected<Vector3d, std::string> GravitySelect(sqlite3* const db, StepId const step_id) {
    std::optional<Vector3d> gravity;

    ExecuteQuery(
        db, sql_statements::gravity_select, [step_id](sqlite3_stmt* const stmt) { Bind(stmt, 1, step_id.value); },
        [&gravity](sqlite3_stmt* const stmt) { gravity = ReadEigenColumn<3>(stmt, 0); });

    if (gravity) {
        return *gravity;
    } else {
        return std::unexpected(std::format("{{'database::': '{}', 'step_id': {}}}", "GravitySelect", step_id.value));
    }
}

void ImagesInsert(sqlite3* const db, StepId const step_id, AssetId const asset_id, ImageSamples const& data) {
    auto const binder{[step_id, asset_id](sqlite3_stmt* const stmt, auto const& data_i) {
        auto const& [timestamp_ns, buffer]{data_i};

        Bind(stmt, 1, step_id.value);
        Bind(stmt, 2, asset_id.value);
        Bind(stmt, 3, timestamp_ns);

        if (buffer.data.empty()) {
            BindNull(stmt, 4);
        } else {
            BindBlob(stmt, 4, std::as_bytes(std::span{buffer.data}));
        }
    }};

    BatchExecuteStatement(sql_statements::images_insert, data, binder, db);
}

ImageSamples ImagesSelect(sqlite3* const db, StepId const step_id, AssetId const asset_id) {
    ImageSamples data;

    ExecuteQuery(
        db, sql_statements::images_select,
        [step_id, asset_id](sqlite3_stmt* const stmt) {
            Bind(stmt, 1, step_id.value);
            Bind(stmt, 2, asset_id.value);
        },
        [&data](sqlite3_stmt* const stmt) {
            uint64_t const timestamp_ns{static_cast<uint64_t>(sqlite3_column_int64(stmt, 0))};

            auto const blob{SqliteBlob(stmt, 1)};
            std::span<uchar const> blob_span{reinterpret_cast<uchar const*>(blob.data()), blob.size()};
            std::vector<uchar> buffer(std::cbegin(blob_span), std::cend(blob_span));

            // TODO(Jack): Should we represent empty images with std::optional? Currently this will load all images,
            // and if the image is a null value it will just be a buffer with length zero.
            data.insert({timestamp_ns, ImageBuffer{buffer}});
        });

    return data;
}  // LCOV_EXCL_LINE

void ImuDataInsert(sqlite3* const db, StepId step_id, AssetId asset_id, ImuSamples const& data) {
    auto const binder{[step_id, asset_id](sqlite3_stmt* const stmt, auto const& data_i) {
        auto const& [timestamp_ns, imu_data_i]{data_i};

        Bind(stmt, 1, step_id.value);
        Bind(stmt, 2, asset_id.value);
        Bind(stmt, 3, timestamp_ns);

        BindEigenColumn<Vector3d>(stmt, 4, imu_data_i.angular_velocity);
        BindEigenColumn<Vector3d>(stmt, 7, imu_data_i.linear_acceleration);
    }};

    BatchExecuteStatement(sql_statements::imu_data_insert, data, binder, db);
}

ImuSamples ImuDataSelect(sqlite3* const db, StepId const step_id, AssetId const asset_id) {
    ImuSamples data;

    ExecuteQuery(
        db, sql_statements::imu_data_select,
        [step_id, asset_id](sqlite3_stmt* const stmt) {
            Bind(stmt, 1, step_id.value);
            Bind(stmt, 2, asset_id.value);
        },
        [&data](sqlite3_stmt* const stmt) {
            uint64_t const timestamp_ns{static_cast<uint64_t>(sqlite3_column_int64(stmt, 0))};
            Array6d const imu_data_i{ReadEigenColumn<6>(stmt, 1)};

            data.insert(ImuSample{timestamp_ns, {imu_data_i.topRows<3>(), imu_data_i.bottomRows<3>()}});
        });

    return data;
}  // LCOV_EXCL_LINE

void ImuErrorsInsert(sqlite3* db, StepId step_id, StepId source_step_id, AssetId asset_id, ImuErrors const& data) {
    auto const binder{[step_id, source_step_id, asset_id](sqlite3_stmt* const stmt, auto const& data_i) {
        auto const& [timestamp_ns, imu_error_i]{data_i};

        Bind(stmt, 1, step_id.value);
        Bind(stmt, 2, source_step_id.value);
        Bind(stmt, 3, asset_id.value);
        Bind(stmt, 4, timestamp_ns);

        BindEigenColumn<Vector3d>(stmt, 5, imu_error_i.delta_angular_velocity);
        BindEigenColumn<Vector3d>(stmt, 8, imu_error_i.delta_linear_acceleration);
    }};

    BatchExecuteStatement(sql_statements::imu_errors_insert, data, binder, db);
}

void IntrinsicInsert(sqlite3* const db, StepId const step_id, AssetId const asset_id, CameraModel const camera_model,
                     Intrinsic const& data) {
    auto const binder{[step_id, asset_id, camera_model, data](sqlite3_stmt* const stmt) {
        Bind(stmt, 1, step_id.value);
        Bind(stmt, 2, asset_id.value);
        Bind(stmt, 3, ToString(camera_model));
        Bind(stmt, 4, ToToml(camera_model, data.value));
    }};

    ExecuteStatement(sql_statements::intrinsics_insert, binder, db);
}

std::expected<Intrinsic, std::string> IntrinsicSelect(sqlite3* const db, StepId step_id, AssetId asset_id) {
    std::optional<Intrinsic> intrinsic{std::nullopt};

    ExecuteQuery(
        db, sql_statements::intrinsics_select,
        [step_id, asset_id](sqlite3_stmt* const stmt) {
            Bind(stmt, 1, step_id.value);
            Bind(stmt, 2, asset_id.value);
        },
        [&intrinsic](sqlite3_stmt* const stmt) {
            CameraModel const camera_model{
                ToCameraModel(std::string(reinterpret_cast<char const*>(sqlite3_column_text(stmt, 0))))};

            Intrinsic const result{
                FromToml(camera_model, std::string(reinterpret_cast<char const*>(sqlite3_column_text(stmt, 1))))};
            intrinsic = result;
        });

    if (intrinsic) {
        return *intrinsic;
    } else {
        return std::unexpected(std::format("{{'database::': '{}', 'step_id': {}, 'asset_id': {}}}", "IntrinsicSelect",
                                           step_id.value, asset_id.value));
    }
}  // LCOV_EXCL_LINE

void ReprojectionErrorsInsert(sqlite3* const db, StepId const step_id, std::map<AssetId, StepId> const& cam_target_ids,
                              std::vector<ReprojectionError> const& data) {
    auto const binder{[step_id, cam_target_ids](sqlite3_stmt* const stmt, auto const& data_i) {
        auto const& [asset_id, sample_timestamp_ns, frame_timestamp_ns, reprojection_error] = data_i;

        protobuf_serialization::ArrayX2dProto const serialized{Serialize(reprojection_error)};
        std::string buffer;
        if (not serialized.SerializeToString(&buffer)) {
            // LCOV_EXCL_START
            throw std::runtime_error(
                std::format("ArrayX2dProto.SerializeToString() failed: 'step_id' {}, 'source_step_id' {}, "
                            "'asset_id' {}, 'sample_timestamp_ns' {}, 'frame_timestamp_ns' {}.",
                            step_id.value, cam_target_ids.at(asset_id).value, asset_id.value, sample_timestamp_ns,
                            frame_timestamp_ns));
            // LCOV_EXCL_STOP
        }

        Bind(stmt, 1, step_id.value);
        Bind(stmt, 2, cam_target_ids.at(asset_id).value);
        Bind(stmt, 3, asset_id.value);
        Bind(stmt, 4, sample_timestamp_ns);
        Bind(stmt, 5, frame_timestamp_ns);
        BindBlob(stmt, 6, std::as_bytes(std::span{buffer}));
    }};

    BatchExecuteStatement(sql_statements::reprojection_errors_insert, data, binder, db);
}

void RigStateInsert(sqlite3* const db, StepId const step_id, StepId const source_step_id,
                    transforms::RigState const& data) {
    // TODO(Jack): The refactor to a rig centric schema is not yet complete (08.09.2026) and this is a clear place where
    // you can see it. Instead of migrating to a rig_poses table and adding a "RigStateSelect()" method we are only
    // writing the RigState struct to the database using the legacy tooling. This migration will complete itself one
    // day soon I hope!
    CameraPosesInsert(db, step_id, source_step_id, data.rig_frame_asset_id, data.poses);

    // NOTE(Jack): Every rig has a self referencing identity extrinsic for the reference cam/cam0.
    // TODO(Jack): One day should our rig state support the identity self transform or define a separate rig asset so we
    // can put this tf in the extrinsic container without problem?
    Extrinsic const identity{data.rig_frame_asset_id, data.rig_frame_asset_id, Array6d::Zero()};
    ExtrinsicInsert(db, step_id, identity);

    // TODO(Jack): Should we make the extrinsic insertion operation a batch insertion operation?
    for (auto const& extrinsic_i : data.extrinsics.Values()) {
        ExtrinsicInsert(db, step_id, extrinsic_i);
    }
}

void SplineInfoInsert(sqlite3* const db, StepId step_id, AssetId asset_id, spline::TimeHandler const& time_handler) {
    auto const binder{[step_id, asset_id, time_handler](sqlite3_stmt* const stmt) {
        Bind(stmt, 1, step_id.value);
        Bind(stmt, 2, asset_id.value);
        // TODO(Jack): At this time we only support (and therefore hardcode) pose splines. In the future we will add
        // the bias splines for the imu and this will actually become relevant.
        Bind(stmt, 3, "pose");
        Bind(stmt, 4, time_handler.t0_ns_);
        Bind(stmt, 5, time_handler.delta_t_ns_);
    }};

    ExecuteStatement(sql_statements::spline_info_insert, binder, db);
}

// TODO(Jack): Does adding a real SplineInfo struct make sense? Would that simplify some of the complexity we had
// while trying to unify the spline representations?
// TODO(Jack): At this point we made this function/concept over generic by talking about "spline info" but actually
// only really using the time handler. Once we add a bias spline one day we will need to refactor this code (see
// below).
std::expected<spline::TimeHandler, std::string> SplineInfoSelect(sqlite3* const db, StepId const step_id,
                                                                 AssetId const asset_id) {
    std::optional<spline::TimeHandler> time_handler{std::nullopt};

    ExecuteQuery(
        db, sql_statements::spline_info_select,
        [step_id, asset_id](sqlite3_stmt* const stmt) {
            Bind(stmt, 1, step_id.value);
            Bind(stmt, 2, asset_id.value);
        },
        [&time_handler](sqlite3_stmt* const stmt) {
            // WARN(Jack): We ignore the spline_type in column 0 for now but once we fully adapt the spline_type
            // concept when we hopefully introduce bias splines we need to add this back!
            uint64_t const t0_ns{static_cast<uint64_t>(sqlite3_column_int64(stmt, 1))};
            uint64_t const delta_t_ns{static_cast<uint64_t>(sqlite3_column_int64(stmt, 2))};

            time_handler = spline::TimeHandler{t0_ns, delta_t_ns};
        });

    if (time_handler) {
        return *time_handler;
    } else {
        return std::unexpected(std::format("{{'database::': '{}', 'step_id': {}, 'asset_id': {}}}", "SplineInfoSelect",
                                           step_id.value, asset_id.value));
    }
}

void StepDelete(sqlite3* const db, StepId const step_id) {
    auto const binder{[step_id](sqlite3_stmt* const stmt) { Bind(stmt, 1, step_id.value); }};

    ExecuteStatement(sql_statements::steps_delete, binder, db);
}

void TargetInfoInsert(sqlite3* const db, StepId const step_id, AssetId const asset_id, TargetInfo const& target_info) {
    auto const binder{[step_id, asset_id, target_info](sqlite3_stmt* const stmt) {
        Bind(stmt, 1, step_id.value);
        Bind(stmt, 2, asset_id.value);
        Bind(stmt, 3, ToString(target_info.target_type));
        Bind(stmt, 4, static_cast<int64_t>(target_info.height));
        Bind(stmt, 5, static_cast<int64_t>(target_info.width));
        Bind(stmt, 6, target_info.unit_dimension);
        Bind(stmt, 7, static_cast<int64_t>(target_info.asymmetric));
    }};

    ExecuteStatement(sql_statements::target_info_insert, binder, db);
}

std::expected<TargetInfo, std::string> TargetInfoSelect(sqlite3* const db, StepId const step_id,
                                                        AssetId const asset_id) {
    std::optional<TargetInfo> target_info{std::nullopt};

    ExecuteQuery(
        db, sql_statements::target_info_select,
        [step_id, asset_id](sqlite3_stmt* const stmt) {
            Bind(stmt, 1, step_id.value);
            Bind(stmt, 2, asset_id.value);
        },
        [&target_info](sqlite3_stmt* const stmt) {
            TargetInfo result;
            result.target_type = ToTargetType(reinterpret_cast<char const*>(sqlite3_column_text(stmt, 0)));
            result.height = sqlite3_column_int(stmt, 1);
            result.width = sqlite3_column_int(stmt, 2);
            result.unit_dimension = sqlite3_column_double(stmt, 3);
            result.asymmetric = static_cast<bool>(sqlite3_column_int(stmt, 4));

            target_info = result;
        });

    if (target_info) {
        return *target_info;
    } else {
        return std::unexpected(std::format("{{'database::': '{}', 'step_id': {}, 'asset_id': {}}}", "TargetInfoSelect",
                                           step_id.value, asset_id.value));
    }
}

}  // namespace reprojection::database