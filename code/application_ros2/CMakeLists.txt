cmake_minimum_required(VERSION 3.10)
project(application_ros2)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Werror -Wall -Wextra -Wpedantic)
endif ()

include(../resources/cmake_macros/add_examples.cmake)
include(../resources/cmake_macros/add_library.cmake)
include(../resources/cmake_macros/add_tests.cmake)

# Adopted from https://runebook.dev/en/docs/cmake/prop_tgt/build_rpath_use_origin
set(CMAKE_INSTALL_RPATH "\$ORIGIN/../lib")
set(CMAKE_BUILD_WITH_INSTALL_RPATH OFF)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

find_package(cv_bridge REQUIRED)
find_package(feature_extraction 1.2.0 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(reprojection REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tomlplusplus REQUIRED)

set(INCLUDE_DIRECTORIES
        ${sensor_msgs_INCLUDE_DIRS}
)
set(PRIVATE_LINK_LIBRARIES
        cv_bridge::cv_bridge
        rclcpp::rclcpp
        rosbag2_cpp::rosbag2_cpp
        reprojection::application
        tomlplusplus::tomlplusplus
)

set(LIBRARY_NAME ${PROJECT_NAME})
set(SRC_FILES
        src/msg_parsing.cpp
        src/reprojection.cpp
)
AddLibrary()

find_package(GTest REQUIRED)
enable_testing()
set(TESTS
        src/msg_parsing.test.cpp
        test/reprojection.test.cpp
)
AddTests()

set(EXAMPLES
        examples/reprojection_app.cpp
)
set(INSTALL_EXAMPLES ON)
AddExamples()
