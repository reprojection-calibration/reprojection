cmake_minimum_required(VERSION 3.20)

# NOTE(Jack): This is the one version of the entire repository. The applications are intentionally not versioned
# separately. When a change of this version is merged to main, CI creates the matching git tag and release. See the
# "Releasing" section of the README.
project(
        reprojection
        VERSION 5.0.0
        LANGUAGES C CXX
)

option(BUILD_SHARED_LIBS "Build the library packages as shared libraries" ON)
option(REPROJECTION_ENABLE_COVERAGE "Enable code coverage instrumentation" OFF)
option(REPROJECTION_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)
option(REPROJECTION_WITH_GUI "Build the GUI image viewer and video capture (requires OpenCV highgui and videoio)" ON)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if (CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
    if (REPROJECTION_WARNINGS_AS_ERRORS)
        add_compile_options(-Werror)
    endif ()
endif ()

# Helper macros to prevent insane copy and paste in all subdirectories
include(../resources/cmake_macros/add_examples.cmake)
include(../resources/cmake_macros/add_library.cmake)
include(../resources/cmake_macros/add_tests.cmake)

# Adopted from https://runebook.dev/en/docs/cmake/prop_tgt/build_rpath_use_origin
set(CMAKE_INSTALL_RPATH "\$ORIGIN/../lib")
set(CMAKE_BUILD_WITH_INSTALL_RPATH OFF)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

find_package(Ceres REQUIRED)

find_package(Eigen3 REQUIRED)
if (REPROJECTION_WITH_GUI)
    find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui videoio)
else ()
    find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
endif ()
find_package(OpenSSL REQUIRED)
find_package(Protobuf REQUIRED)
find_package(SQLite3 REQUIRED)
find_package(apriltag REQUIRED)
find_package(feature_extraction 1.2.0 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(spdlog REQUIRED)
find_package(tomlplusplus REQUIRED)

if (BUILD_DOCS)
    find_package(Doxygen REQUIRED)

    set(DOXYGEN_ALWAYS_DETAILED_SEC YES) # Required to display the inline code when their is only a brief descriptor.
    set(DOXYGEN_HIDE_UNDOC_MEMBERS YES)
    set(DOXYGEN_HIDE_UNDOC_CLASSES YES)
    set(DOXYGEN_HTML_OUTPUT "html")
    set(DOXYGEN_OUTPUT_DIRECTORY "docs")
    set(DOXYGEN_WARN_IF_UNDOCUMENTED "NO")
    set(DOXYGEN_PROJECT_NAME "Reprojection")
    set(DOXYGEN_USE_MDFILE_AS_MAINPAGE "${PROJECT_SOURCE_DIR}/README.md")
    # Only document the library itself and not the applications, demos or tests.
    set(DOXYGEN_EXCLUDE_PATTERNS
            "*/demos/*"
            "*/examples/*"
            "*/test/*"
            "*/testing_mocks/*"
            "*/testing_utilities/*"
            "*.test.cpp"
    )

    doxygen_add_docs(
            docs
            "${PROJECT_SOURCE_DIR}"
    )
endif ()

include(CTest)
if (BUILD_TESTING)
    find_package(GTest REQUIRED)
endif ()

add_subdirectory(application)
add_subdirectory(calibration)
add_subdirectory(config)
add_subdirectory(database)
if (REPROJECTION_WITH_GUI)
    add_subdirectory(demos)
endif ()
add_subdirectory(eigen_utilities)
add_subdirectory(geometry)
add_subdirectory(hashing)
if (REPROJECTION_WITH_GUI)
    add_subdirectory(image_viewer)
endif ()
add_subdirectory(logging)
add_subdirectory(optimization)
add_subdirectory(pnp)
add_subdirectory(projection_functions)
add_subdirectory(spline)
add_subdirectory(steps)
add_subdirectory(testing_mocks)
add_subdirectory(testing_utilities)
add_subdirectory(time_sync)
add_subdirectory(transforms)
add_subdirectory(types)
add_subdirectory(types_internal)
if (REPROJECTION_WITH_GUI)
    add_subdirectory(video_capture)
endif ()

install(EXPORT reprojectionTargets
        FILE reprojectionTargets.cmake
        NAMESPACE reprojection::
        DESTINATION lib/cmake/reprojection
)

include(CMakePackageConfigHelpers)
write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/reprojectionConfigVersion.cmake
        COMPATIBILITY SameMajorVersion
)
install(FILES
        ${CMAKE_CURRENT_BINARY_DIR}/reprojectionConfigVersion.cmake
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/reprojectionConfig.cmake
        DESTINATION lib/cmake/reprojection
)