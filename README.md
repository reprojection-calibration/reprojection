# The future is calibrated!

This is an application for target-based sensor calibration. It is completely dockerized and automatically compatible
with ROS1, ROS2, and OpenCV data formats. Check out the project on YouTube
[@ReprojectionLabs](https://www.youtube.com/@ReprojectionLabs) for useful tutorials.

This application solves the following problems:

1) **Monocular camera calibration**
2) **Stereo camera calibration**
3) **Visual-inertial calibration**

The following features are planned and in progress:

1) Visual-inertial temporal calibration
2) Rolling shutter calibration

Anytime you have a question or comments please feel free to reach out to me
on [GitHub](https://github.com/reprojection-calibration) or per [email](reprojection.calibration@gmail.com).

## Build

> [!IMPORTANT]
> When you clone the repository make sure to specify `--recurse-submodules`

Data can be input as a ROS1 or ROS2 bag file, or in any format supported by the
OpenCV [cv::VideoCapture](https://docs.opencv.org/3.4.20/d8/dfe/classcv_1_1VideoCapture.html) API (ex. an .mp4 video
file or folder of images). The three different application types are:

1) `ros1-app`
2) `ros2-app`
3) `video-file-app` (supports cv::VideoCapture)

An example command to build the video file application is:

    ./building/local/build_image.sh --stage video-file-app

Pass `--memory` to change the RAM allowance, for example `--memory 16` (unit is GB). The build uses one CPU core per
2 GB, so more memory also makes it faster.

The application automatically outputs a PDF report and toml file containing the calibration, but if you want a more
in-depth look into the calibration process you will also want to build the dashboard.

    ./building/local/build_image.sh --stage dashboard

> [!NOTE]
> The `video-file-app` only supports monocular camera calibration. For stereo or visual-inertial calibration you need
> to use the ROS based applications.

## Run

The application accepts four command line arguments:

1) `ros1`/`ros2`/`video-file` - The data input format which should match the application you built before
2) `--config` - The path to the calibration configuration
3) `--data` - The path to the calibration dataset
4) `--workspace` - The path to a directory where output files can be written to

An example command to run the `video-file` application is:

    ./building/local/run_application.sh video-file \
        --config /home/user/data/calibration_config.toml \
        --data /home/user/data/target_capture_1.mp4 \
        --workspace /home/user/data/

> [!TIP]
> If the `--workspace` argument is not provided it will default to the data's directory.

This will output the calibration toml file and a report PDF to the workspace directory. To run the interactive dashboard
run the following command (use your workspace's path where the database is):

    ./building/local/run_dashboard.sh /home/user/data/

Then open the link shown in the terminal.

## Configuration

Please use [calibration_config.toml](code/test_data/calibration_config.toml) as the example to build your configuration
file from. This file is used in all integration and smoke testing which mean it stays up to date. Please adapt this to
your data.

Remove unused sensors from the calibration file. Unused or invalid configuration keys are not permitted.

> [!IMPORTANT]
> For the ROS applications the `sensor_name` must match the topic exactly.

### Configuration Documentation

Please see the
online [config docs](https://reprojection-calibration.github.io/reprojection/structreprojection_1_1config_1_1Config.html)
for an exhaustive list of all parameters and their meaning. The `Config Status` and `Config Note` fields will help you
translate the configuration structure into the TOML config file.

The following items are particularly relevant:

* Supported [camera models](https://reprojection-calibration.github.io/reprojection/enums_8hpp.html#ac17721a449f03b50c739a2bc8e1766cf)
* Supported [target types](https://reprojection-calibration.github.io/feature-extraction/types_8hpp.html#a0c57be14e398df94c0b27953408a293f)

## Aprilgrid3

Reprojection introduced the new and improved Aprilgrid3 target type, and does not support the legacy Kalibr Aprilgrid.
You can find Aprilgrid3 target files here

* [aprilgrid3 4x3](media/targets/aprilgrid3_4x3_v2.png)
* [aprilgrid3 5x4](media/targets/aprilgrid3_5x4_v2.png)
* [aprilgrid3 6x5](media/targets/aprilgrid3_6x5_v2.png)

If you would like to generate other target types (i.e. checkerboard or circle grid)
the [target generator tool](https://calib.io/pages/camera-calibration-pattern-generator)
provided by [calib.io](https://calib.io/) is a great choice.

## Tips, Tricks, and Warnings

### Set the log level

Before running the application execute this command in the terminal:

      export SPDLOG_LEVEL=debug

For a list of all log levels please see the official [spdlog](https://github.com/gabime/spdlog) documentation.

## Developers

Pull the git-lfs manged files - this includes a test database which has already extracted targets (used Kalibr)
from a TUM-VIO calibration sequence.

    git lfs pull

If you compile inside the `development` image, for example with a CLion Docker toolchain, mount a volume for ccache.
Otherwise the compiler cache is lost every time the container is removed. In CLion, add this to the "Container Settings"
of the toolchain:

    -v reprojection-ccache:/ccache

### Releasing

The entire repository has one version, which is set in the `project()` call in
[code/library/CMakeLists.txt](code/library/CMakeLists.txt). The applications and Python packages are not versioned
separately.

To make a release, change that version and merge it to `main`. Once CI passes, it creates the matching git tag and GitHub
release. If the version did not change, no release is created.
