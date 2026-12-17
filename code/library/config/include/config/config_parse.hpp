#pragma once

#include <algorithm>
#include <array>
#include <string>
#include <thread>

#include <feature_extraction/types.hpp>
#include <toml++/toml.hpp>

#include "types/enums.hpp"

namespace reprojection::config {

// TODO(Jack): Make the actual config datatype independent of the parsing methods. It looks nice to have them together
// like this, but I do not think it is required. One downside of the current setup is that this is found in the config::
// namespace which makes using it more verbose. It also has a dependency on the toml package which is then transiently
// forces on anyone that needs the config, even if they just want the type and not the parsing.

/** \brief Calibration configuration aggregate struct.
 */
struct Config {
    static Config Parse(toml::table const& table);

    /** \brief Configuration of all non-algorithm and non-sensor parameters.
     */
    struct Application {
        static Application Parse(toml::table const& table);

        /** \brief Stereo frame approximate time synchronization threshold.
         *
         * A timestamp within ±`approx_sync_delta_ns` is considered synchronized. The default value of 3ms is chosen to
         * represent about 10% of a 30Hz camera's image interval.
         *
         * This value is only used to synchronize stereo image streams and nothing else. Visual-inertial calibration
         * uses a continuous spline representation and therefore does not require synchronization.
         *
         *  \par Config Status
         *  Optional.
         *
         *  \par Config Note
         *  The actual configuration file parameter should be input in milliseconds and named accordingly.
         *  \code{.toml}
         *  approx_sync_delta_ms = 3.0
         *  \endcode
         */
        uint64_t approx_sync_delta_ns{3'000'000};

        /** \brief Visualize the target extraction step.
         *
         *  \par Config Status
         *  Optional.
         *
         *  \warning A GUI is required to display the visualization. Set to false if running headless.
         */
        bool show_extraction{false};

        /** \brief Number of threads available.
         *
         * Number of threads used to multithread the Ceres Solver calls. The default behavior automatically detects the
         * number of available threads and uses that value minus one.
         *
         * If your system is not compatible with the C++ std::thread API you must manually set this parameter.
         *
         *  \par Config Status
         *  Optional.
         */
        int threads{std::max(1, static_cast<int>(std::thread::hardware_concurrency()) - 1)};
    };

    /** \brief Configuration for each camera sensor.
     */
    struct Camera {
        static Camera Parse(toml::table const& table, int index);

        /** \brief The camera's selected projection model type.
         *
         *  \par Config Status
         *  Required.
         *
         *  \par Config Note
         *  The configuration file parameter should be written in snake_case. See enum \ref reprojection::CameraModel
         *  for the list of supported values and the function \ref reprojection::ToCameraModel for the PascalCase <->
         *  snake_case conversion logic.
         *  \code{.toml}
         *  camera_model = "double_sphere"
         *  \endcode
         */
        CameraModel camera_model;

        /** \brief Estimated focal length (in pixel).
         *
         * Used to initialize the robust intrinsic initialization strategy. The actual focal length should be within one
         * half the provided `focal_length` parameter.
         *
         * The default behavior when no `focal_length` configuration file parameter is passed sets the initial focal
         * length to one half the maximum image dimension. If you believe your focal length is larger than the largest
         * image dimension, you probably want to set this parameter.
         *
         *  \par Config Status
         *  Optional.
         */
        std::optional<double> focal_length{std::nullopt};

        /** \brief Configuration derived unique identifier.
         *
         *  \par Config Status
         *  Automatic.
         *
         *  \par Config Note
         *  This SHOULD NOT be entered as a separate configuration file parameter. It is automatically derived from the
         *  camera table index (ex. `[cam0]` would be index 0).
         */
        int index;

        /** \brief Human readable identifier.
         *
         *  \par Config Status
         *  Required.
         *
         * Used to identify the input data stream from application data sources (ex. ROS topic names) and improve human
         * readability of the diagnostic outputs and dashboard display.
         */
        std::string sensor_name;
    };

    /** \brief Configuration of the imu sensor.
     */
    struct Imu {
        static std::optional<Imu> Parse(toml::table const& table);

        /** \brief Human readable identifier.
         *
         *  \par Config Status
         *  Required.
         *
         * Used to identify the input data stream from application data sources (ex. ROS topic names) and improve human
         * readability of the diagnostic outputs and dashboard display.
         */
        std::string sensor_name;
    };

    // TODO(Jack): This config type and the TargetInfo type are extremely similar, can we refactor to avoid duplication?
    /** \brief Configuration of the calibration target.
     */
    struct Target {
        static Target Parse(toml::table const& table);

        /** \brief Is the `circle_grid` target asymmetric.
         *
         *  \par Config Status
         *  Optional.
         *
         *  \par Config Note
         *  The `circle_grid` target is the only target that supports the `asymmetric` configuration parameter. To
         *  configure this please use the following syntax:
         *  \code{.toml}
         *  [target]
         *  ...
         *  circle_grid.asymmetric = true
         *  \endcode
         */
        bool asymmetric{false};

        // TODO(Jack): We should rename to make consistent "size" across all uses.

        /** \brief The number rows and columns.
         *
         *  \par Config Status
         *  Required.
         *
         *  \par Config Note
         *  Enter as an array named "pattern size" with the order [rows, cols].
         *  \code{.toml}
         *  pattern_size = [5,4]
         *  \endcode
         */
        std::array<int, 2> size;

        /** \brief The target's type. Please see full target type definitions here
         *  https://reprojection-calibration.github.io/feature-extraction/.
         *
         *  \par Config Status
         *  Required.
         *
         *  \par Config Note
         *  The configuration file parameter should be written in snake_case. See enum \ref reprojection::TargetType
         *  for the list of supported values and the function \ref reprojection::ToTargetType for the PascalCase <->
         *  snake_case conversion logic.
         *  \code{.toml}
         *  target_type = "circle_grid"
         *  \endcode
         */
        TargetType target_type;

        /** \brief The target's metric scale parameter.
         *
         *  \par Config Status
         *  Optional.
         *
         *  \par Calibration Scale
         *  For metrically scaled stereo and visual-inertial calibration the unit dimension must be set to the target's
         *  true unit dimension.
         */
        double unit_dimension{1.0};
    };

    /** \brief The calibration application configuration.
     *
     *  \par Config Status
     *  Optional.
     */
    Application application;
    /** \brief The camera sensor calibration configurations.
     *
     * Every calibration workflow requires at least one configured camera, and each calibrated camera must have its own
     * unique configuration. The first camera (i.e. `cam0`) is taken as the reference camera whose coordinate frame
     * defines the calibration rig for stereo and visual-inertial calibration workflows.
     *
     *  \par Config Status
     *  Required.
     *
     *  \par Config Note
     *  The camera configuration requires an "indexed configuration" format. Each camera configuration table must be
     *  named as `[cam<index>]` where `index` starts from zero and increases incrementally by one for each additional
     *  camera.
     *  \code{.toml}
     *  [cam0]
     *  ...
     *
     *  [cam1]
     *  ...
     *  \endcode
     */
    std::vector<Camera> cameras;
    /** \brief The imu sensor calibration configuration.
     *
     * Providing an imu sensor configuration will configure the visual-inertial calibration workflow. Only one imu is
     * supported as of 21.09.2026.
     *
     *  \par Config Status
     *  Optional.
     */
    std::optional<Imu> imu;
    /** \brief The calibration target configuration.
     *
     *  \par Config Status
     *  Required.
     */
    Target target;
};

}  // namespace reprojection::config
