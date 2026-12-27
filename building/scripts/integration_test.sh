#!/bin/bash

# NOTE(Jack): We do not enable debug output with -x because it makes the terminal test output impossible to interpret.
set -eou pipefail

case "${APP_FLAVOR}" in
  ros1)
    DATA=/data/dataset-calib-imu4_512_16.bag
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/noetic/setup.bash
    set -u
    ;;
  ros2)
    DATA=/data/dataset-calib-imu4_512_16/
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    set -u
    ;;
  video-file)
    DATA=/data/dataset-calib-imu4_512_16.mp4
    ;;
esac

test_command() {
    local cmd="${1}"
    local expected_exit_code="${2}"
    local expected_output="${3}"

    # NOTE(Jack): Setting -e means that any non-zero exit code kills the program. But we need to be able to test failed
    # executions where the exit code is non-zero. Therefore for the part where we run the app we disable the -e flag and
    # re-enable it right after the app is done.
    set +e
    local output
    output=$($cmd 2>&1)
    local exit_code=${?}
    set -e

    echo "Command under test: ${cmd}"
    local failed=0

    if [[ "${exit_code}" -ne "${expected_exit_code}" ]]; then
        echo "Exit code test:"
        echo "  Expected - ${expected_exit_code}"
        echo "  Actual   - ${exit_code}"
        echo "Failed"
        failed=1
    fi

    if [[ "${output}" != "${expected_output}" ]]; then
        echo "Terminal output test:"
        echo "  Expected - ${expected_output}"
        echo "  Actual   - ${output}"
        echo "Failed"
        failed=1
    fi

    if [[ ${failed} -ne 0 ]]; then
        return 1
    fi

    echo "Test passed with exit code: '${exit_code}' and terminal output: '${output}'"
    return 0
}

# Prevent all non error level messages from polluting the terminal output.
export SPDLOG_LEVEL=error
# Strip all the other logging formatting and only log the main text payload.
export SPDLOG_PATTERN="%v"

test_command "${APP} --config nonexistent.toml" \
    1 \
    '{"msg":"Missing --data flag"}'

test_command "${APP} --data nonexistent.data" \
    1 \
    '{"msg":"Missing --config flag"}'

test_command "${APP} --config nonexistent.toml --data nonexistent.data" \
    1 \
    '{"msg":"Missing --workspace flag"}'

# Running the program with a invalid config file (i.e. nonexistent, incomplete, invalid etc.) is an error.
test_command "${APP} --config nonexistent.toml --data nonexistent.data --workspace nonexistent.workspace" \
    1 \
    '{"msg":"nonexistent.toml:0: File could not be opened for reading"}'

test_command "${APP} --config /data/calibration_config.toml --data nonexistent.data --workspace /tmp" \
    1 \
    '{"data_path":"nonexistent.data","fs::exists":false,"error_code":{"value":0,"message":"Success"}}'

test_command "${APP} --config /data/calibration_config.toml --data ${DATA} --workspace nonexistent.workspace" \
    1 \
    '{"workspace_dir":"nonexistent.workspace","error_code":{"value":2,"message":"No such file or directory"}}'

test_command "${APP} --config /data/calibration_config.toml --data ${DATA} --workspace /data" \
    0 \
    "The future is calibrated!"