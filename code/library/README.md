# Reprojection Library

A C++ library for calibrating cameras and IMUs with a calibration target. It supports monocular, stereo and
visual-inertial calibration.

This documentation is for developers who want to use the library in their own code. If you want to calibrate your
sensors, go to [reprojection-labs.com](https://www.reprojection-labs.com) or run one of the
[applications](https://github.com/reprojection-calibration/reprojection#build-it-yourself).

## Configuration

Every calibration needs a [configuration](@ref reprojection::config::Config). It has these parts:

- [Cameras](@ref reprojection::config::Config::Camera) and the supported [camera models](@ref reprojection::CameraModel)
- [IMU](@ref reprojection::config::Config::Imu)
- [Target](@ref reprojection::config::Config::Target) and the supported
  [target types](https://reprojection-calibration.github.io/feature-extraction/types_8hpp.html#a0c57be14e398df94c0b27953408a293f)
- [Application settings](@ref reprojection::config::Config::Application)

## Camera models

The math of each camera model is implemented in its [projection class](@ref projection_classes).
