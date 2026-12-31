set(LIBRARY_NAME "steps")

# NOTE(Jack): Instead of using c-style macros or something like that we control the source code usage directly here in the CMakeLists.
if (REPROJECTION_WITH_GUI)
    set(EXTRACTION_DISPLAY_SRC src/extraction_display_gui.cpp)
else ()
    set(EXTRACTION_DISPLAY_SRC src/extraction_display_headless.cpp)
endif ()

set(SRC_FILES
        ${EXTRACTION_DISPLAY_SRC}
        src/bundle_adjustment.cpp
        src/camera_info.cpp
        src/feature_extraction.cpp
        src/imu_data_loading.cpp
        src/initialize_workflow.cpp
        src/intrinsic_init.cpp
        src/pose_init.cpp
        src/result_writer.cpp
        src/spline_init.cpp
        src/stereo_rig_init.cpp
        src/stereo_rig_opt.cpp
        src/target_info.cpp
        src/visual_inertial_init.cpp
        src/visual_inertial_opt.cpp
)

set(PRIVATE_LINK_LIBRARIES
        calibration
        hashing
        $<$<BOOL:${REPROJECTION_WITH_GUI}>:image_viewer>
        optimization
        types
        types_internal
)
set(PUBLIC_LINK_LIBRARIES
        config
        database
        logging
        reprojection::feature_extraction
        spline
)

AddLibrary()

set(TEST_LINK_LIBRARIES
        testing_mocks
        testing_utilities
)
set(TESTS
        test/bundle_adjustment.test.cpp
        test/camera_info.test.cpp
        test/feature_extraction.test.cpp
        test/imu_data_loading.test.cpp
        test/initialize_workflow.test.cpp
        test/intrinsic_init.test.cpp
        test/pose_init.test.cpp
        test/spline_init.test.cpp
        test/step_runner.test.cpp
        test/stereo_rig_init.test.cpp
        test/stereo_rig_opt.test.cpp
        test/target_info.test.cpp
        test/visual_inertial_init.test.cpp
        test/visual_inertial_opt.test.cpp
)
AddTests()
