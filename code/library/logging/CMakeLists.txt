set(LIBRARY_NAME "logging")

set(SRC_FILES
        src/logging.cpp
)

set(PUBLIC_LINK_LIBRARIES
        Ceres::ceres
        Eigen3::Eigen
        config
        nlohmann_json::nlohmann_json
        optimization
        spdlog::spdlog
        tomlplusplus::tomlplusplus
        transforms
        types_internal
)
AddLibrary()


set(TEST_LINK_LIBRARIES
        testing_utilities
)
set(TESTS
        test/json.test.cpp
        test/logging.test.cpp
)
AddTests()