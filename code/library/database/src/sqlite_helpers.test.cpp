#include "sqlite_helpers.hpp"

#include <gtest/gtest.h>

#include <sqlite3.h>

#include "testing_utilities/sqlite_test_utils.hpp"

using namespace reprojection;

TEST(DatabaseSqliteHelpers, TestCommitPersistsChanges) {
    auto const db{testing_utilities::OpenTableDb()};

    database::SqlTransaction transaction{db.get()};
    sqlite3_exec(db.get(), "INSERT INTO t VALUES (1)", nullptr, nullptr, nullptr);
    transaction.Commit();

    EXPECT_EQ(testing_utilities::RowCount(db.get()), 1);
}

TEST(DatabaseSqliteHelpers, TestDestructorRollsBackUncommitted) {
    auto const db{testing_utilities::OpenTableDb()};

    {
        database::SqlTransaction const transaction{db.get()};
        sqlite3_exec(db.get(), "INSERT INTO t VALUES (1)", nullptr, nullptr, nullptr);
    }

    EXPECT_EQ(testing_utilities::RowCount(db.get()), 0);
}

TEST(DatabaseSqliteHelpers, TestDoubleCommitThrows) {
    auto const db{testing_utilities::OpenTableDb()};

    database::SqlTransaction transaction{db.get()};
    transaction.Commit();

    EXPECT_THROW(transaction.Commit(), std::logic_error);
}