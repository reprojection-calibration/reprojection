#include "database/sqlite_exception.hpp"

#include <gtest/gtest.h>

#include <sqlite3.h>

#include "testing_utilities/sqlite_test_utils.hpp"

using namespace reprojection;

TEST(DatabaseSqliteException, TestSqliteException) {
    auto const db{testing_utilities::OpenTestDb()};
    std::string const dummy_sql{"SELECT 1;"};
    auto const stmt{testing_utilities::PrepareTestStmt(db.get(), dummy_sql)};

    auto result{database::SqliteException(db.get(), dummy_sql)};
    EXPECT_EQ(std::string(result.what()),
              "\n[SQLite Exception]\n----------------------------------------\nSQL Query:  SELECT 1;\n\nError Code : "
              "0\nError Msg  : not an error\n----------------------------------------");

    result = database::SqliteException(db.get(), stmt.get());
    EXPECT_EQ(std::string(result.what()),
              "\n[SQLite Exception]\n----------------------------------------\nSQL Query:  SELECT 1;\n\nError Code : "
              "0\nError Msg  : not an error\n----------------------------------------");

    result = database::SqliteException(db.get());
    EXPECT_EQ(std::string(result.what()),
              "\n[SQLite Exception]\n----------------------------------------\n\nError Code : 0\nError Msg  : not an "
              "error\n----------------------------------------");

    result = database::SqliteException(stmt.get());
    EXPECT_EQ(std::string(result.what()),
              "\n[SQLite Exception]\n----------------------------------------\nSQL Query:  SELECT "
              "1;\n----------------------------------------");
}