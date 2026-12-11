#include "db_semantics.hpp"

#include <sqlite3.h>

// cppcheck-suppress missingInclude
#include "generated/sql.hpp"
#include "types/database_types.hpp"

#include "sqlite_helpers.hpp"

namespace reprojection::database {

std::optional<AssetId> ReadAssetId(sqlite3* const db, AssetType const type, Name const& name) {
    auto const binder{[type, name](sqlite3_stmt* stmt) {
        Bind(stmt, 1, ToString(type));
        Bind(stmt, 2, name.value);
    }};

    std::optional<AssetId> data;
    ExecuteQuery(db, sql_statements::assets_select, binder, [&data](sqlite3_stmt* const stmt) {
        AssetId const asset_id{sqlite3_column_int64(stmt, 0)};
        Name const name{std::string(reinterpret_cast<char const*>(sqlite3_column_text(stmt, 1)))};

        data = asset_id;
    });

    return data;
}  // LCOV_EXCL_LINE

AssetId InsertAsset(sqlite3* const db, AssetType const type, Name const& name) {
    auto const binder{[type,  name](sqlite3_stmt* stmt) {
        Bind(stmt, 1, ToString(type));
        Bind(stmt, 2, name.value);
    }};

    AssetId data{-1};
    ExecuteQuery(db, sql_statements::assets_insert, binder,
                 [&data](sqlite3_stmt* const stmt) { data.value = sqlite3_column_int64(stmt, 0); });

    return data;
}

// TODO(Jack): This is nearly identical to ReadStepId(). Any useful way to reduce copy paste?
std::optional<WorkflowId> ReadWorkflowId(sqlite3* db, WorkflowType type, std::string_view signature) {
    auto const binder{[type, signature](sqlite3_stmt* stmt) {
        Bind(stmt, 1, ToString(type));
        Bind(stmt, 2, signature);
    }};

    std::optional<WorkflowId> data;
    ExecuteQuery(db, sql_statements::workflows_select, binder, [&data](sqlite3_stmt* const stmt) {
        WorkflowId const workflow_id{sqlite3_column_int64(stmt, 0)};

        data = workflow_id;
    });

    return data;
}

// TODO(Jack): This is very similar to InsertStep(). Any useful way to reduce copy paste?
WorkflowId InsertWorkflowId(sqlite3* db, WorkflowType type, std::string_view signature) {
    auto const binder{[type, signature](sqlite3_stmt* stmt) {
        Bind(stmt, 1, ToString(type));
        Bind(stmt, 2, signature);
    }};

    WorkflowId data{-1};
    ExecuteQuery(db, sql_statements::workflows_insert, binder,
                 [&data](sqlite3_stmt* const stmt) { data.value = sqlite3_column_int64(stmt, 0); });

    return data;
}

std::optional<StepId> ReadStepId(sqlite3* const db, StepType const type, Hash const& cache_key) {
    auto const binder{[type, cache_key](sqlite3_stmt* stmt) {
        Bind(stmt, 1, ToString(type));
        Bind(stmt, 2, cache_key.value);
    }};

    std::optional<StepId> data;
    ExecuteQuery(db, sql_statements::steps_select, binder, [&data](sqlite3_stmt* const stmt) {
        StepId const step_id{sqlite3_column_int64(stmt, 0)};

        data = step_id;
    });

    return data;
}

StepId InsertStep(sqlite3* const db, StepType const type) {
    auto const binder{[type](sqlite3_stmt* stmt) {
        Bind(stmt, 1, ToString(type));
        BindNull(stmt, 2);
    }};

    StepId data{-1};
    ExecuteQuery(db, sql_statements::steps_insert, binder,
                 [&data](sqlite3_stmt* const stmt) { data.value = sqlite3_column_int64(stmt, 0); });

    return data;
}

}  // namespace reprojection::database