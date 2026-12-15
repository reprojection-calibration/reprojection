#pragma once

#include <sqlite3.h>

#include <memory>
#include <string>

namespace reprojection::testing_utilities {

struct SqliteCloser {
    void operator()(sqlite3* const db) const { sqlite3_close_v2(db); }
};
struct StmtFinalizer {
    void operator()(sqlite3_stmt* const stmt) const { sqlite3_finalize(stmt); }
};

using TestDb = std::unique_ptr<sqlite3, SqliteCloser>;
using TestStmt = std::unique_ptr<sqlite3_stmt, StmtFinalizer>;

inline TestDb OpenTestDb() {
    sqlite3* db{nullptr};
    sqlite3_open_v2(":memory:", &db, SQLITE_OPEN_READWRITE, nullptr);

    return TestDb{db};
}

inline TestStmt PrepareTestStmt(sqlite3* const db, std::string const& sql) {
    sqlite3_stmt* stmt{nullptr};
    sqlite3_prepare_v2(db, sql.c_str(), -1, &stmt, nullptr);

    return TestStmt{stmt};
}

inline TestDb OpenTableDb() {
    auto db{OpenTestDb()};

    sqlite3_exec(db.get(), "CREATE TABLE t (x INTEGER)", nullptr, nullptr, nullptr);

    return db;
}  // LCOV_EXCL_LINE

inline int RowCount(sqlite3* const db) {
    auto const stmt{PrepareTestStmt(db, "SELECT COUNT(*) FROM t")};

    sqlite3_step(stmt.get());

    return sqlite3_column_int(stmt.get(), 0);
}

}  // namespace reprojection::testing_utilities