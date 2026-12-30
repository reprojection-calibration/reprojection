<p align="center">
  <a href="https://github.com/reprojection-calibration/reprojection/actions/workflows/ci.yml?query=branch%3Amain"><img src="https://github.com/reprojection-calibration/reprojection/actions/workflows/ci.yml/badge.svg?branch=main" alt="CI"></a>
  <a href="https://reprojection-calibration.github.io/reprojection/"><img src="https://img.shields.io/github/deployments/reprojection-calibration/reprojection/github-pages?label=docs" alt="Docs"></a>
</p>

# Reprojection

Reprojection is an open source library for calibrating cameras and IMUs with a calibration target. It is developed by
[Reprojection Labs](https://www.reprojection-labs.com).

There are two ways to use it:

* **In your browser:** Go to **[reprojection-labs.com](https://www.reprojection-labs.com)**. This is the easiest way to
  calibrate. There is nothing to install and your data stays on your computer.
* **From source:** Build and run it yourself with Docker. The [steps](#build-it-yourself) are below.

|                             | [reprojection-labs.com](https://www.reprojection-labs.com) | From source                            |
|-----------------------------|------------------------------------------------------------|----------------------------------------|
| Setup                       | None                                                       | Linux and Docker                       |
| Input                       | ROS1, ROS2, MCAP, webcam or live robot                     | ROS1, ROS2, video file or image folder |
| Monocular calibration       | Yes                                                        | Yes                                    |
| Stereo calibration          | Yes                                                        | Yes, with ROS data                     |
| Visual-inertial calibration | Not yet                                                    | Yes, with ROS data                     |

Visual-inertial temporal calibration and rolling shutter calibration are planned.

## Build it yourself

You need Linux with a desktop (X11), [Docker](https://docs.docker.com/engine/install/) and a recording of a
[calibration target](#calibration-targets).

### 1. Clone

    git clone --recurse-submodules https://github.com/reprojection-calibration/reprojection.git
    cd reprojection

### 2. Build

Build the application that matches your data:

* `ros1-app`: ROS1 bag
* `ros2-app`: ROS2 bag
* `video-file-app`: Video file, image folder or anything else that OpenCV's
  [cv::VideoCapture](https://docs.opencv.org/3.4.20/d8/dfe/classcv_1_1VideoCapture.html) can open

For example, for a video file:

    ./building/local/build_image.sh --stage video-file-app

The build uses 8 GB of RAM and one CPU core per 2 GB. If you have more RAM, for example `--memory 16` makes it faster.

### 3. Configure

Create a `calibration_config.toml` that describes your cameras and your target:

```toml
[cam0]
sensor_name = "/cam0/image_raw"
camera_model = "double_sphere"

[target]
type = "aprilgrid3"
pattern_size = [5, 4]
```

* For `camera_model`, choose one of the
  [camera models](https://reprojection-calibration.github.io/reprojection/enums_8hpp.html#ac17721a449f03b50c739a2bc8e1766cf).
* For `type`, choose one of the
  [target types](https://reprojection-calibration.github.io/feature-extraction/types_8hpp.html#a0c57be14e398df94c0b27953408a293f).
* For ROS data,
  [`sensor_name`](https://reprojection-calibration.github.io/reprojection/structreprojection_1_1config_1_1Config_1_1Camera.html#a8c155111573210b28a46fbe76e847729)
  must match the topic exactly.
* For stereo calibration, add a
  [`[cam1]`](https://reprojection-calibration.github.io/reprojection/structreprojection_1_1config_1_1Config.html#a06434534718432dd40775bd695a21c55)
  section.
* For visual-inertial calibration, add an
  [`[imu]`](https://reprojection-calibration.github.io/reprojection/structreprojection_1_1config_1_1Config.html#ac2d5c62607afcf8d2aaed2c5fc6f0a75)
  section with its `sensor_name`.
* For stereo and visual-inertial calibration, set
  [`unit_dimension`](https://reprojection-calibration.github.io/reprojection/structreprojection_1_1config_1_1Config_1_1Target.html#a4ad80a2155150aea112819dfd87567d1)
  in `[target]` to the size you measure on your target in meters. Otherwise the scale is wrong. See what to measure on an
  [Aprilgrid3](https://reprojection-calibration.github.io/feature-extraction/types_8hpp.html#a0c57be14e398df94c0b27953408a293fa05b681a3eed651526ab38cca4a291520),
  [checkerboard](https://reprojection-calibration.github.io/feature-extraction/types_8hpp.html#a0c57be14e398df94c0b27953408a293fa6f73d5f4d7f5221408b384c63ac8b886)
  or [circle grid](https://reprojection-calibration.github.io/feature-extraction/types_8hpp.html#a0c57be14e398df94c0b27953408a293fa062c82a0f7bedbe3a374909d1850c71a).
* Unknown keys and sensors that are not in your data are not allowed.

See the [full example](code/test_data/calibration_config.toml) and
[all parameters](https://reprojection-calibration.github.io/reprojection/structreprojection_1_1config_1_1Config.html).

### 4. Run

    ./building/local/run_application.sh video-file \
        --config /home/user/data/calibration_config.toml \
        --data /home/user/data/recording.mp4

For ROS data, replace `video-file` with `ros1` or `ros2`.

This writes two files next to your data. Use `--workspace` to choose another directory.

* `recording.calib.toml`: The calibrated intrinsics and extrinsics
* `recording.calib.db3`: The database with all data and results of the calibration process

To see more log output, run `export SPDLOG_LEVEL=debug` first.

### 5. Validate

Open the `.calib.db3` file at
**[reprojection-labs.com/app/validation](https://www.reprojection-labs.com/app/validation)** to see how good your
calibration is. The validation tool is free and open to everyone, and it will stay that way forever.

## Calibration targets

Open the [target generator](https://www.reprojection-labs.com/target/aprilgrid3-standard) to show a target on a
screen or download it for printing. It has Aprilgrid3, checkerboard and circle grid targets.

We recommend Aprilgrid3. The Kalibr Aprilgrid is not supported.

## Help

Watch the tutorials on [YouTube](https://www.youtube.com/@ReprojectionLabs), open an
[issue](https://github.com/reprojection-calibration/reprojection/issues/new) or write an
[email](mailto:reprojection.calibration@gmail.com).

## Development

The code is documented in the [API docs](https://reprojection-calibration.github.io/reprojection/).

The test database is stored with git-lfs. Pull it before you run the tests:

    git lfs pull

If you compile inside the `development` image, for example with a CLion Docker toolchain, mount a volume for ccache.
Otherwise the compiler cache is lost every time the container is removed. In CLion, add this to the "Container Settings"
of the toolchain:

    -v reprojection-ccache:/ccache

### Releasing

The entire repository has one version, which is set in the `project()` call in
[code/library/CMakeLists.txt](code/library/CMakeLists.txt). The applications are not versioned separately.

To make a release, change that version and merge it to `main`. Once CI passes, it creates the matching git tag and GitHub
release. If the version did not change, no release is created.

## License

Reprojection is licensed under the [AGPL-3.0](LICENSE).
