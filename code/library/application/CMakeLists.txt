set(LIBRARY_NAME "application")

configure_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/src/version.hpp.in
        ${CMAKE_CURRENT_BINARY_DIR}/generated/version.hpp
        @ONLY
)

set(SRC_FILES
        src/calibration.cpp
        src/calibration_toml.cpp
        src/cli_utils.cpp
        src/io.cpp
        src/reprojection_calibration.cpp
        src/version.cpp
)
set(INCLUDE_DIRECTORIES
        ${CMAKE_CURRENT_BINARY_DIR} # Generated version header file is found here
)

set(PRIVATE_LINK_LIBRARIES
        SQLite3::SQLite3
        config
        database
        geometry
        logging
        steps
        types_internal
)
set(PUBLIC_LINK_LIBRARIES
        ${OpenCV_LIBS}
        tomlplusplus::tomlplusplus
        types
)

set(REPROJECTION_INSTALL_HEADERS ON)
AddLibrary()

set(TEST_LINK_LIBRARIES
        hashing
        testing_mocks
        testing_utilities
)
set(TESTS
        src/calibration_toml.test.cpp
        src/io.test.cpp
        test/cli_utils.test.cpp
        test/reprojection_calibration.test.cpp
        test/version.test.cpp
)
AddTests()

if (REPROJECTION_WITH_GUI)
    set(EXAMPLES
            examples/calibration.cpp
    )
    set(PRIVATE_LINK_LIBRARIES
            ${PRIVATE_LINK_LIBRARIES}
            video_capture
    )

    AddExamples()
endif ()