#!/bin/bash

set -eou pipefail

APP=${APP:-unset}
APP_FLAVOR=${APP_FLAVOR:-unset}
# TODO(Jack): I am really not sure if this is the right thing to do, but if we do not do this then we get a warning
# message in the terminal when trying to display the feature extraction that this variable was not set and is being
# automatically set. If there was just a way to silence the warning I would prefer that, but I do not know where to
# start looking.
export XDG_RUNTIME_DIR="/tmp/runtime-ubuntu"

# NOTE(Jack): The app checks the arguments, so we just pass them on. We need to clear them here because otherwise the
# sourced ROS setup scripts would see them too.
app_args=("$@")
set --

case "${APP_FLAVOR}" in
  ros1)
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/noetic/setup.bash
    set -u
    "${APP}" "${app_args[@]}"
    ;;
  ros2)
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    set -u
    "${APP}" "${app_args[@]}"
    ;;
  video-file)
    "${APP}" "${app_args[@]}"
    ;;
  *)
    echo "Unknown APP_FLAVOR: ${APP_FLAVOR}" >&2
    exit 1
    ;;
esac
