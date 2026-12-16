ARG BASE_IMAGE=ubuntu:24.04@sha256:186072bba1b2f436cbb91ef2567abca677337cfc786c86e107d25b7072feef0c
ARG PYTHON_3_12_SLIM=python:3.12-slim@sha256:3d5ed973e45820f5ba5e46bd065bd88b3a504ff0724d85980dcd05eab361fcf4

FROM ${BASE_IMAGE} AS configuration-stage

ARG DEBIAN_FRONTEND=noninteractive
ARG SOURCE_INSTALL_UTILS=building/install_scripts/source_install_utils.sh

# Note that -euo pipefail restores sanity to bash scripts. Google it!
SHELL ["/bin/bash", "-euo", "pipefail", "-c"]
WORKDIR /buildroot

# NOTE(Jack): What is going on here? Let me explain :)
#
# We use an sqlite database for both the calibration process and the post-calibration report generation and dashboard
# visualizations. To prevent code duplication we write our sql statements into text files in the `code/resources/sql` folder. This
# prevents us from having to write out the command in the source code in two places - a basic good design principle.
#
# The challenge however is how to deliver the sql statement files to both the libary and python visualization code?
# These environmental variables here are the solution to that problem. The most important factor is that for the python
# code we need to actually copy the files into the image because they are loaded at run time. I should also note that if
# your are doing local development of the python tooling you will need to set REPROJECTION_SQL_PYTHON_DIR to the correct
# folder on the host system.
ENV REPROJECTION_SQL_DIR=code/thirdparty/schemas/sql
ENV REPROJECTION_SQL_PYTHON_DIR=/temporary/${REPROJECTION_SQL_DIR}


FROM configuration-stage AS apt-base-stage

ARG APT_INSTALL_BASE_DEPS=building/install_scripts/apt_install_base_deps.sh
RUN --mount=type=bind,source=${APT_INSTALL_BASE_DEPS},target=/temporary/${APT_INSTALL_BASE_DEPS} \
    /temporary/${APT_INSTALL_BASE_DEPS}

ARG APT_INSTALL_LIBRARY_DEPS=building/install_scripts/apt_install_library_deps.sh
RUN --mount=type=bind,source=${APT_INSTALL_LIBRARY_DEPS},target=/temporary/${APT_INSTALL_LIBRARY_DEPS} \
    /temporary/${APT_INSTALL_LIBRARY_DEPS}

# NOTE(Jack): We use c++ 23 in the library and we want to support source builds on ubuntu 20 (for ROS Noble) and on
# ubuntu 24 (ROS 2 and all other development). The default gcc on ubuntu 24 is gcc13 (which supports full c++ 23 by
# default) so we also install gcc13 and set it as the primary compiler on ubuntu 20 and 22.
# WARN(Jack): Code coverage does not work ubuntu 20 and 22! There is some problem with gcov which can be fixed easily in
# the apt_install_gcc13.sh script, but there is a more complicated problem that has to do with perl packages and other
# non-trivial version issues. Because we will only run the the full build/debug/test/coverage pipeline on our ubuntu 24
# development we ignore this for now. But if you try to run code coverage on another base image build, it will probably
# not work!
ARG APT_INSTALL_GCC13=building/install_scripts/apt_install_gcc13.sh
RUN --mount=type=bind,source=${APT_INSTALL_GCC13},target=/temporary/${APT_INSTALL_GCC13} \
    /temporary/${APT_INSTALL_GCC13}

ARG APT_INSTALL_CMAKE=building/install_scripts/apt_install_cmake.sh
RUN --mount=type=bind,source=${APT_INSTALL_CMAKE},target=/temporary/${APT_INSTALL_CMAKE} \
    /temporary/${APT_INSTALL_CMAKE}

ARG APT_INSTALL_PYENV_DEPS=building/install_scripts/apt_install_pyenv_deps.sh
RUN --mount=type=bind,source=${APT_INSTALL_PYENV_DEPS},target=/temporary/${APT_INSTALL_PYENV_DEPS} \
    /temporary/${APT_INSTALL_PYENV_DEPS}

FROM apt-base-stage AS source-build-stage

ARG SOURCE_INSTALL_CERES=building/install_scripts/source_install_ceres.sh
RUN --mount=type=bind,source=${SOURCE_INSTALL_UTILS},target=/temporary/${SOURCE_INSTALL_UTILS} \
    --mount=type=bind,source=${SOURCE_INSTALL_CERES},target=/temporary/${SOURCE_INSTALL_CERES} \
    /temporary/${SOURCE_INSTALL_CERES}

ARG SOURCE_INSTALL_SMALL_LIBRARIES=building/install_scripts/source_install_small_libraries.sh
RUN --mount=type=bind,source=${SOURCE_INSTALL_UTILS},target=/temporary/${SOURCE_INSTALL_UTILS} \
    --mount=type=bind,source=${SOURCE_INSTALL_SMALL_LIBRARIES},target=/temporary/${SOURCE_INSTALL_SMALL_LIBRARIES} \
    /temporary/${SOURCE_INSTALL_SMALL_LIBRARIES}

ARG SOURCE_INSTALL_SQLITE=building/install_scripts/source_install_sqlite.sh
RUN --mount=type=bind,source=${SOURCE_INSTALL_UTILS},target=/temporary/${SOURCE_INSTALL_UTILS} \
    --mount=type=bind,source=${SOURCE_INSTALL_SQLITE},target=/temporary/${SOURCE_INSTALL_SQLITE} \
      /temporary/${SOURCE_INSTALL_SQLITE}


FROM apt-base-stage AS base-stage

COPY --from=source-build-stage /usr/local /usr/local
RUN ldconfig

# TODO(Jack): We cannot install to the default $HOME directory (pyenv's default) because in our current userless setup
# that defaults to /root. This is fine during the build process but the second that we actually want to run the
# the dashboard for example we get 'permission denied' errors from the python environment.
ENV PYENV_ROOT="/opt/.pyenv"
ENV PATH="${PYENV_ROOT}/shims:${PYENV_ROOT}/bin:${PATH}"

# NOTE(Jack): Here we set python 3.12 as the global python version so that way we are consistent across all base images
# regardless of the application. This is why we needed to add '${PYENV_ROOT}/shims' to the PATH, because that is how
# pyenv controls which python is dispatched (https://stackoverflow.com/questions/2116142/what-is-a-shim). The reason
# that we set the global python version here and not in the pyenv installation script is because developers might run
# the INSTALL_PYENV script locally as part of the python tooling venv installation, and we do not want to change a
# users local system property like their global version :)
ARG INSTALL_PYENV=building/install_scripts/install_pyenv.sh
RUN --mount=type=bind,source=${INSTALL_PYENV},target=/temporary/${INSTALL_PYENV} \
    /temporary/${INSTALL_PYENV}; \
    pyenv global 3.12

ARG BINDING_BUILD_VENV=/buildroot/.venv-binding-build
RUN --mount=type=bind,source=building/scripts/requirements-binding-build-env.txt,target=/temporary/building/scripts/requirements-binding-build-env.txt \
    python -m venv ${BINDING_BUILD_VENV}; \
    ${BINDING_BUILD_VENV}/bin/python \
      -m pip install -r /temporary/building/scripts/requirements-binding-build-env.txt

ENV REPROJECTION_VENV=/buildroot/.venv-reprojection


FROM configuration-stage AS code-checks-stage

ARG APT_INSTALL_CODE_CHECK_DEPS=building/install_scripts/apt_install_code_check_deps.sh
RUN --mount=type=bind,source=${APT_INSTALL_CODE_CHECK_DEPS},target=/temporary/${APT_INSTALL_CODE_CHECK_DEPS} \
    /temporary/${APT_INSTALL_CODE_CHECK_DEPS}

ARG CODE_CHECKS=building/scripts/code_checks.sh
RUN --mount=type=bind,source=${CODE_CHECKS},target=/temporary/${CODE_CHECKS} \
    --mount=type=bind,source=.clang-format,target=/temporary/.clang-format \
    --mount=type=bind,source=building/,target=/temporary/building \
    --mount=type=bind,source=code/,target=/temporary/code \
    /temporary/${CODE_CHECKS}


# NOTE(Jack): Python venvs can be heavy, confusing, and hard to handle sometimes. As an expedient to get the python
# code checks up and running with the minumum viable dependencies we simply inherit from a default python base image
# and install what we need to get the code checks done. Unintentionally this caused problems with isort not being able
# to disinguish between "first party" and "third party" packages. But we solve it, please see the note in
# code_checks_python.sh for more details.
FROM ${PYTHON_3_12_SLIM} AS code-checks-python-stage

RUN pip install black isort

ARG CODE_CHECKS_PYTHON=building/scripts/code_checks_python.sh
RUN --mount=type=bind,source=${CODE_CHECKS_PYTHON},target=/temporary/${CODE_CHECKS_PYTHON} \
    --mount=type=bind,source=code/,target=/temporary/code \
    /temporary/${CODE_CHECKS_PYTHON}

FROM base-stage AS python-binding-stage

# TODO(Jack): I wish we could also run the binding c++ side unit tests here but we do not.
RUN --mount=type=bind,source=code/library/,target=/temporary/code/library \
    --mount=type=bind,source=code/resources/,target=/temporary/code/resources \
    --mount=type=bind,source=code/thirdparty/schemas/,target=/temporary/code/thirdparty/schemas \
    --mount=type=bind,source=code/test_data/calibration_config.toml,target=/temporary/code/test_data/calibration_config.toml \
        ${BINDING_BUILD_VENV}/bin/python \
          -m build \
          -Ccmake.define.BUILD_TESTING=OFF  \
          -Ccmake.define.REPROJECTION_BUILD_PYTHON_BINDINGS=ON  \
          --outdir /buildroot/wheels  \
          --wheel \
          /temporary/code/library/projection_functions


FROM base-stage AS python-tooling-stage

RUN --mount=type=bind,source=building/scripts/requirements-reprojection-env.txt,target=/temporary/building/scripts/requirements-reprojection-env.txt \
    python -m venv ${REPROJECTION_VENV}; \
    ${REPROJECTION_VENV}/bin/python \
      -m pip install -r /temporary/building/scripts/requirements-reprojection-env.txt

# Copy the code directly in because python has a lot of inplace build artefacts that are hard to keep off the local
# system or run without special permissions that docker cannot provide. We copy it to the temporary directory so that
# the scripts will work if we run this with a local mount of the code into the live container. This is a contradiction
# because we copy the files in so they are not temporary.
COPY code/python_tooling /temporary/code/python_tooling
COPY ${REPROJECTION_SQL_DIR} ${REPROJECTION_SQL_PYTHON_DIR}

ARG PACKAGE_DIRECTORY=/temporary/code/python_tooling
ARG PROTO_DIRECTORY=/temporary/code/thirdparty/schemas/proto

# Install the python binding wheel into the python tooling venv.
RUN --mount=type=bind,from=python-binding-stage,source=/buildroot/wheels,target=/temporary/wheels \
    ${REPROJECTION_VENV}/bin/python \
      -m pip install /temporary/wheels/*.whl

ARG BUILD_PYTHON_TOOLING=building/scripts/build_python_tooling.sh
RUN --mount=type=bind,source=${BUILD_PYTHON_TOOLING},target=/temporary/${BUILD_PYTHON_TOOLING} \
    --mount=type=bind,source=code/thirdparty/schemas/proto,target=${PROTO_DIRECTORY} \
    --mount=type=bind,source=code/test_data/calibration_config.toml,target=/temporary/code/test_data/calibration_config.toml \
    RUN_TESTS=1 /temporary/${BUILD_PYTHON_TOOLING}


FROM python-tooling-stage AS dashboard-stage

COPY building/scripts/entrypoint_dashboard.sh /buildroot/entrypoint_dashboard.sh

ENTRYPOINT ["/buildroot/entrypoint_dashboard.sh"]


FROM dashboard-stage AS dashboard-smoke-test-stage

HEALTHCHECK --interval=1s --timeout=5s --retries=5 CMD curl --fail http://127.0.0.1:8050 || exit 1


# The code coverage solution here was adopted from https://github.com/reprojection-calibration/cpp-coverage-example
#
# A difference from the tutorial we adopted this from, is that instead of doing it all in the github action, I wanted to
# do it here in docker stages. And to be perfectly honest I could not
# quickly figure out how to do it like he did it in the reference repo, and this should be improved. For example in the
# reference repo the html report is saved as an artefact which can be viewed on github, which is awesome and currently
# not the case here. Instead we have two paths, (1) the code-coverage-report-stage which can be run and used to view the
# report locally and (2) the code-coverage-assertion-stage which is executed in CI (and of course can be locally as
# well) and will fail if the code coverage is not 100%. Somehow it would be nice if we could align this in one docker
# stage, but the need to be able to view the logs in the built image means that we cannot have the stage fail before
# the build is finished.
#
# Another problem that is related to lcov directly, are some false positives on line with curly brackets after return
# statements. I am not the first person to face this problem (https://github.com/linux-test-project/lcov/issues/129) and
# there might already be a solution, but I took the shortcut and just added some LCOV_EXCL_LINE suppression statements
# to get past the problem.
FROM base-stage AS debug-build-stage

# TODO(Jack): Enable a sanitizer by default. This helped me find a lot of memory bugs and probably should be default!
# NOTE(Jack): We have to use RelWithDebInfo here because Debug runs soooo slow with some tests that do optimizations
# using ceres autodiff.

RUN --mount=type=bind,source=${SOURCE_INSTALL_UTILS},target=/temporary/${SOURCE_INSTALL_UTILS} \
    --mount=type=bind,source=code/library/,target=/temporary/code/library \
    --mount=type=bind,source=code/resources/,target=/temporary/code/resources \
    --mount=type=bind,source=code/thirdparty/schemas/,target=/temporary/code/thirdparty/schemas \
    --mount=type=bind,source=code/test_data/calibration_config.toml,target=/temporary/code/test_data/calibration_config.toml \
      source ${BINDING_BUILD_VENV}/bin/activate; \
      source /temporary/${SOURCE_INSTALL_UTILS}; \
      cmake_build \
        /temporary/code/library \
        -DCMAKE_BUILD_TYPE=RelWithDebInfo \
        -DBUILD_TESTING=ON \
        -DREPROJECTION_BUILD_PYTHON_BINDINGS=ON \
        -DREPROJECTION_ENABLE_COVERAGE=ON \
        -Dpybind11_DIR="$(python -m pybind11 --cmakedir)"; \
      cmake_test \
        /temporary/code/library


FROM base-stage AS no-gui-build-stage

RUN --mount=type=bind,source=${SOURCE_INSTALL_UTILS},target=/temporary/${SOURCE_INSTALL_UTILS} \
    --mount=type=bind,source=code/library/,target=/temporary/code/library \
    --mount=type=bind,source=code/resources/,target=/temporary/code/resources \
    --mount=type=bind,source=code/thirdparty/schemas/,target=/temporary/code/thirdparty/schemas \
    --mount=type=bind,source=code/test_data/calibration_config.toml,target=/temporary/code/test_data/calibration_config.toml \
      source /temporary/${SOURCE_INSTALL_UTILS}; \
      cmake_build \
        /temporary/code/library \
        -DBUILD_TESTING=ON \
        -DREPROJECTION_WITH_GUI=OFF; \
      cmake_test \
        /temporary/code/library


FROM debug-build-stage AS code-coverage-stage

ARG CODE_COVERAGE=building/scripts/code_coverage.sh
RUN --mount=type=bind,source=${CODE_COVERAGE},target=/temporary/${CODE_COVERAGE} \
    --mount=type=bind,source=code/,target=/temporary/code \
    /temporary/${CODE_COVERAGE}


FROM code-coverage-stage AS code-coverage-assertion-stage

ARG CODE_COVERAGE_ASSERTION=building/scripts/code_coverage_assertion.sh
RUN --mount=type=bind,source=${CODE_COVERAGE_ASSERTION},target=/temporary/${CODE_COVERAGE_ASSERTION} \
    --mount=type=bind,source=code/,target=/temporary/code \
    /temporary/${CODE_COVERAGE_ASSERTION}


FROM nginx:1.29.2 AS code-coverage-report-stage

# Open http://localhost:8080 to view the report
COPY --from=code-coverage-stage  /buildroot/coverage-report  /usr/share/nginx/html


FROM base-stage AS docs-stage

ARG INSTALL_DOXYGEN=building/install_scripts/install_doxygen.sh
RUN --mount=type=bind,source=${SOURCE_INSTALL_UTILS},target=/temporary/${SOURCE_INSTALL_UTILS} \
    --mount=type=bind,source=${INSTALL_DOXYGEN},target=/temporary/${INSTALL_DOXYGEN} \
        /temporary/${INSTALL_DOXYGEN}

# WARN(Jack): Do not hard code/copy paste the docs build directory in multiple places!
# TODO(Jack): We should only need the source code to build the docs! The fact that we also need the resources and the
# calibration config shows that our cmake process is a little out of control.
RUN --mount=type=bind,source=code/library/,target=/temporary/code/library \
    --mount=type=bind,source=code/resources,target=/temporary/code/resources \
    --mount=type=bind,source=code/thirdparty/schemas/,target=/temporary/code/thirdparty/schemas \
    --mount=type=bind,source=code/test_data/calibration_config.toml,target=/temporary/code/test_data/calibration_config.toml \
    cmake -B "/buildroot/build-docs" -S "/temporary/code/library" \
        -DBUILD_DOCS=ON; \
    cmake --build "/buildroot/build-docs" --target docs


FROM nginx:1.29.2 AS docs-report-stage

# WARN(Jack): Hardcoding the doc version here seems hacky. If we just use this for local development it can work but I
# would rather have something like a version env var.
COPY --from=docs-stage  /buildroot/build-docs/docs/0.0.0  /usr/share/nginx/html


FROM base-stage AS development-stage

RUN apt-get update;  \
    apt-get install --no-install-recommends --yes  \
        gdb; \
    rm --force --recursive /var/lib/apt/lists/*

# TODO(Jack): I wish we could do something like 'pyenv set global ${BINDING_BUILD_VENV}' but I could not get that to
# work.
ENV PATH="${BINDING_BUILD_VENV}/bin:${PATH}"
# TODO(Jack): I wish we could call something like '$(python -m pybind11 --cmakedir' instead of hardcoding it here or
# be able to call that directly in the CLion dev toolchain but it does not allow us to evaluate expressions in the cmake
# configuration, so our best option is to export this as an environmental variable here.
ENV PYBIND11_DIR=/buildroot/.venv-binding-build/lib/python3.12/site-packages/pybind11/share/cmake/pybind11


# NOTE(Jack): In the CI pipeline and for local development we often need debugging and code coverage, therefore we do
# Debug builds. However for applications we want them to be as fast as possible so we need a Release type build. We add
# this stage to host that build so that it can be used by all applications.
# NOT EXECUTED IN CI!!!
FROM base-stage AS library-release-build-stage

RUN --mount=type=bind,source=${SOURCE_INSTALL_UTILS},target=/temporary/${SOURCE_INSTALL_UTILS} \
    --mount=type=bind,source=code/library/,target=/temporary/code/library \
    --mount=type=bind,source=code/resources/,target=/temporary/code/resources \
    --mount=type=bind,source=code/thirdparty/schemas/,target=/temporary/code/thirdparty/schemas \
    --mount=type=bind,source=code/test_data/calibration_config.toml,target=/temporary/code/test_data/calibration_config.toml \
        source /temporary/${SOURCE_INSTALL_UTILS}; \
        cmake_build \
            /temporary/code/library \
            -DCMAKE_INSTALL_PREFIX=/opt/reprojection; \
        cmake_install \
          /temporary/code/library

# TODO(Jack): This is terrible... What we have here is basically completely copy pasted from library-release-build-stage
# except that here we set INSTALL_EXAMPLES=ON. This all comes from the fact that we have no real packaging solution and
# cannot specify which parts to install where. Instead we have to rebuild the entire thing because in the dependent
# stages we copy the entire /opt/reprojection folder. We need to use something like cpack to solve this and eliminate
# the duplication.
FROM base-stage AS release-build-stage

RUN --mount=type=bind,source=${SOURCE_INSTALL_UTILS},target=/temporary/${SOURCE_INSTALL_UTILS} \
    --mount=type=bind,source=code/library/,target=/temporary/code/library \
    --mount=type=bind,source=code/resources/,target=/temporary/code/resources \
    --mount=type=bind,source=code/thirdparty/schemas/,target=/temporary/code/thirdparty/schemas \
    --mount=type=bind,source=code/test_data/calibration_config.toml,target=/temporary/code/test_data/calibration_config.toml \
        source /temporary/${SOURCE_INSTALL_UTILS}; \
        cmake_build \
            /temporary/code/library \
            -DCMAKE_INSTALL_PREFIX=/opt/reprojection \
            -DREPROJECTION_INSTALL_EXAMPLES=ON; \
        cmake_install \
            /temporary/code/library


# NOTE(Jack): We isolate the data download here so that under no circumstance is it possible to bust the cash and force
# a redownload, unless of course you change the download script itself.
FROM ubuntu:24.04@sha256:186072bba1b2f436cbb91ef2567abca677337cfc786c86e107d25b7072feef0c AS test-data-download-stage

ARG DOWNLOAD_TEST_DATA=building/install_scripts/download_test_data.sh
RUN --mount=type=bind,source=${DOWNLOAD_TEST_DATA},target=/temporary/${DOWNLOAD_TEST_DATA} \
    /temporary/${DOWNLOAD_TEST_DATA}


FROM ${PYTHON_3_12_SLIM} AS test-data-stage

COPY --from=test-data-download-stage /data/dataset-calib-imu4_512_16.bag /data/dataset-calib-imu4_512_16.bag

ARG CONVERT_TEST_DATA=building/scripts/convert_test_data.sh
ARG ROS1_BAG_TOPIC_TO_MP4=building/scripts/tum_image_topic_to_mp4.py
RUN --mount=type=bind,source=${CONVERT_TEST_DATA},target=/temporary/${CONVERT_TEST_DATA} \
    --mount=type=bind,source=${ROS1_BAG_TOPIC_TO_MP4},target=/temporary/${ROS1_BAG_TOPIC_TO_MP4} \
    /temporary/${CONVERT_TEST_DATA}

# NOTE(Jack): I normally like to copy or mount files in the repository to `/temporary`. Consistently doing this means
# that you could mount the repository to a docker container at `/temporary` and all scripts/paths etc. would work just
# like they do when run during the build process. However here
COPY code/test_data/dataset-calib-imu4_512_16.calib.db3 /data/ros1/dataset-calib-imu4_512_16.calib.db3
COPY code/test_data/dataset-calib-imu4_512_16.calib.db3 /data/ros2/dataset-calib-imu4_512_16.calib.db3
COPY code/test_data/dataset-calib-imu4_512_16.calib.db3 /data/video_file/dataset-calib-imu4_512_16.calib.db3

# TODO(Jack): Even though I did not expect the cache key for the ROS1 and ROS2 feature extraction to be the exact same
# (due to timestamp handling - double vs. int), they are the same. Also the removal of the IMU data is the same. That
# means there is no reason to duplicate the process here. Is there any nice way to eliminate the duplication here that
# is worth our time and effort?
# NOTE(Jack): We do not update the /cam1 cache key for the video-file data because as of today (1.9.2026) we only
# support monocular camera calibration.
ARG UPDATE_FEATURE_EXTRACTION_CACHE=building/scripts/update_feature_extraction_cache_key.py
RUN --mount=type=bind,source=${UPDATE_FEATURE_EXTRACTION_CACHE},target=/temporary/${UPDATE_FEATURE_EXTRACTION_CACHE} \
    python3 /temporary/${UPDATE_FEATURE_EXTRACTION_CACHE}  \
      --db-path /data/ros1/dataset-calib-imu4_512_16.calib.db3 \
      --step-ids 4 5  \
      --cache-keys e39ca580dbfca6f32ca9f36562cbe27e64e81c9252caf39c0ce0dbe0b61e7d83 28ff78dccc2b56843faed8444a112184501d81febb5a1bac13869571bf4cc2f7; \
    python3 /temporary/${UPDATE_FEATURE_EXTRACTION_CACHE}  \
      --db-path /data/ros2/dataset-calib-imu4_512_16.calib.db3  \
      --step-ids 4 5 \
      --cache-keys 0a8326fd649ccd4588b43e61d26320ebc813e675f690fbf54e94182a9fddbc78 4904e2fb29dd5d77fd5ed142f702e4664dcc280b95504d3fbb5e87354765a22f; \
    python3 /temporary/${UPDATE_FEATURE_EXTRACTION_CACHE}  \
      --db-path /data/video_file/dataset-calib-imu4_512_16.calib.db3  \
      --step-ids 4  \
      --cache-keys 107630aef3e1bd636903eb4893c954dcbc7d53c71fc92b2b1192eb91192d2149

# NOTE(Jack): We remove the imu data table because we can actually load that data from the ROS bags during the test. By
# removing it and then letting the app reload it it removes one additional cache key we need to keep track of and write
# to the database. We do not remove it from the video-file dataset because it is never there in the first place! The
# video file app only does monocular camera calibration.
ARG REMOVE_IMU_TABLE_DATA=building/scripts/remove_imu_table_data.py
RUN --mount=type=bind,source=${REMOVE_IMU_TABLE_DATA},target=/temporary/${REMOVE_IMU_TABLE_DATA} \
    python3 /temporary/${REMOVE_IMU_TABLE_DATA}  \
      /data/ros1/dataset-calib-imu4_512_16.calib.db3; \
    python3 /temporary/${REMOVE_IMU_TABLE_DATA}  \
      /data/ros2/dataset-calib-imu4_512_16.calib.db3


FROM base-stage AS ros1-base-stage

ENV ROS_HOME=/tmp/.ros

# TODO(jack): We put a hard condition in both he ROS1 and ROS2 install scripts that the ubuntu version is either 20.04
# or 24.04 respectively. This is a kind of hack to prevent someone using a non-intended base image (ex. trying to
# install ROS1 on ubuntu 24). If this is a real long term strategy is at this time not 100% clear!
ARG INSTALL_ROS1=building/install_scripts/install_ros1.sh
RUN --mount=type=bind,source=${INSTALL_ROS1},target=/temporary/${INSTALL_ROS1} \
    /temporary/${INSTALL_ROS1}

COPY --from=library-release-build-stage /opt/reprojection /opt/reprojection


FROM base-stage AS ros2-base-stage

ARG INSTALL_ROS2=building/install_scripts/install_ros2.sh
RUN --mount=type=bind,source=${INSTALL_ROS2},target=/temporary/${INSTALL_ROS2} \
    /temporary/${INSTALL_ROS2}

COPY --from=library-release-build-stage /opt/reprojection /opt/reprojection


FROM ros1-base-stage AS ros1-release-build-stage

RUN --mount=type=bind,source=${SOURCE_INSTALL_UTILS},target=/temporary/${SOURCE_INSTALL_UTILS} \
    --mount=type=bind,source=code/resources/cmake_macros/,target=/temporary/code/resources/cmake_macros \
    --mount=type=bind,source=code/application_ros1/,target=/temporary/code/application_ros1 \
        set +u; \
        source /opt/ros/noetic/setup.bash; \
        source /temporary/${SOURCE_INSTALL_UTILS}; \
        cmake_build \
            "/temporary/code/application_ros1" \
            -DBUILD_TESTING=ON \
            -DCMAKE_INSTALL_PREFIX=/opt/reprojection \
            -DREPROJECTION_INSTALL_EXAMPLES=ON; \
        cmake_test \
            "/temporary/code/application_ros1"; \
        cmake_install \
            "/temporary/code/application_ros1"


FROM ros2-base-stage AS ros2-release-build-stage

RUN --mount=type=bind,source=${SOURCE_INSTALL_UTILS},target=/temporary/${SOURCE_INSTALL_UTILS} \
    --mount=type=bind,source=code/resources/cmake_macros/,target=/temporary/code/resources/cmake_macros \
    --mount=type=bind,source=code/application_ros2/,target=/temporary/code/application_ros2 \
        set +u; \
        source /opt/ros/jazzy/setup.bash; \
        source /temporary/${SOURCE_INSTALL_UTILS}; \
        cmake_build \
            "/temporary/code/application_ros2" \
            -DBUILD_TESTING=ON \
            -DCMAKE_INSTALL_PREFIX=/opt/reprojection \
            -DREPROJECTION_INSTALL_EXAMPLES=ON; \
        cmake_test \
            "/temporary/code/application_ros2"; \
        cmake_install \
            "/temporary/code/application_ros2"

FROM ros1-base-stage AS ros1-integration-test-stage

COPY code/test_data/calibration_config.toml /data/calibration_config.toml
COPY --from=test-data-stage /data/ros1 /data
COPY --from=ros1-release-build-stage /opt/reprojection /opt/reprojection

ARG INTEGRATION_TEST=building/scripts/integration_test.sh
RUN --mount=type=bind,source=${INTEGRATION_TEST},target=/temporary/${INTEGRATION_TEST} \
    set +u; \
    source /opt/ros/noetic/setup.bash; \
    export APP="/opt/reprojection/bin/application_ros1.reprojection_app"; \
    export DATA="/data/dataset-calib-imu4_512_16.bag"; \
    /temporary/${INTEGRATION_TEST}


FROM ros2-base-stage AS ros2-integration-test-stage

COPY code/test_data/calibration_config.toml /data/calibration_config.toml
COPY --from=test-data-stage /data/ros2 /data
COPY --from=ros2-release-build-stage /opt/reprojection /opt/reprojection

ARG INTEGRATION_TEST=building/scripts/integration_test.sh
RUN --mount=type=bind,source=${INTEGRATION_TEST},target=/temporary/${INTEGRATION_TEST} \
    set +u; \
    source /opt/ros/jazzy/setup.bash; \
    export APP="/opt/reprojection/bin/application_ros2.reprojection_app"; \
    export DATA="/data/dataset-calib-imu4_512_16/"; \
    /temporary/${INTEGRATION_TEST}

FROM base-stage AS video-file-integration-test-stage

COPY code/test_data/calibration_config.toml /data/calibration_config.toml
COPY --from=test-data-stage /data/video_file /data
COPY --from=release-build-stage /opt/reprojection /opt/reprojection


# As of 01.09.2026 the video-file application only supports monocular camera calibration.
# TODO(Jack): Should we install the extra toml package we need here in one of the venvs and use that?
ARG EXTRACT_MONOCULAR_CONFIG=building/scripts/extract_monocular_config.py
RUN --mount=type=bind,source=${EXTRACT_MONOCULAR_CONFIG},target=/temporary/${EXTRACT_MONOCULAR_CONFIG} \
    pip install tomli-w; \
    python3 /temporary/${EXTRACT_MONOCULAR_CONFIG} /data/calibration_config.toml /data/calibration_config.toml

ARG INTEGRATION_TEST=building/scripts/integration_test.sh
RUN --mount=type=bind,source=${INTEGRATION_TEST},target=/temporary/${INTEGRATION_TEST} \
    export APP="/opt/reprojection/bin/application.calibration"; \
    export DATA="/data/dataset-calib-imu4_512_16.mp4"; \
    /temporary/${INTEGRATION_TEST}


FROM ros1-base-stage AS ros1-app-stage

ENV APP=/opt/reprojection/bin/application_ros1.reprojection_app
ENV APP_FLAVOR=ros1

# TODO(Jack): These four lines are copy and pasted now in all three release stages, is there anyway to simplify that?
COPY --from=python-tooling-stage ${PYENV_ROOT} ${PYENV_ROOT}
COPY --from=python-tooling-stage ${REPROJECTION_VENV} ${REPROJECTION_VENV}
COPY ${REPROJECTION_SQL_DIR} ${REPROJECTION_SQL_PYTHON_DIR}

COPY --from=ros1-release-build-stage /opt/reprojection /opt/reprojection
COPY building/scripts/entrypoint.sh /buildroot/entrypoint.sh

ENTRYPOINT ["/buildroot/entrypoint.sh"]


FROM ros2-base-stage AS ros2-app-stage

ENV APP=/opt/reprojection/bin/application_ros2.reprojection_app
ENV APP_FLAVOR=ros2

COPY --from=python-tooling-stage ${PYENV_ROOT} ${PYENV_ROOT}
COPY --from=python-tooling-stage ${REPROJECTION_VENV} ${REPROJECTION_VENV}
COPY ${REPROJECTION_SQL_DIR} ${REPROJECTION_SQL_PYTHON_DIR}

COPY --from=ros2-release-build-stage /opt/reprojection /opt/reprojection
COPY building/scripts/entrypoint.sh /buildroot/entrypoint.sh

ENTRYPOINT ["/buildroot/entrypoint.sh"]


FROM base-stage AS video-file-app-stage

ENV APP=/opt/reprojection/bin/application.calibration
ENV APP_FLAVOR=video-file

COPY --from=python-tooling-stage ${PYENV_ROOT} ${PYENV_ROOT}
COPY --from=python-tooling-stage ${REPROJECTION_VENV} ${REPROJECTION_VENV}
COPY ${REPROJECTION_SQL_DIR} ${REPROJECTION_SQL_PYTHON_DIR}

COPY --from=release-build-stage /opt/reprojection /opt/reprojection
COPY building/scripts/entrypoint.sh /buildroot/entrypoint.sh

ENTRYPOINT ["/buildroot/entrypoint.sh"]
