set(LIBRARY_NAME "application")

set(SRC_FILES
        src/calibration.cpp
        src/cli_utils.cpp
        src/io.cpp
        src/reprojection_calibration.cpp
)

set(PRIVATE_LINK_LIBRARIES
        SQLite3::SQLite3
        config
        database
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
        src/io.test.cpp
        test/cli_utils.test.cpp
        test/reprojection_calibration.test.cpp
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