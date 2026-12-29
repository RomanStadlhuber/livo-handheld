/// @file
/// @ingroup config
#pragma once

#ifndef MAPPING_CONFIG_HPP_
#define MAPPING_CONFIG_HPP_

#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <gtsam/geometry/Pose3.h>

#include <config_utilities/config.h>
#include <config_utilities/types/eigen_matrix.h>

namespace mapping
{
    /// @ingroup config
    /// @brief SVD planarity and linearity thresholds for plane fitting
    struct PlanarityCheckConfig
    {
        double planarity = 0.1; // max σ₃/σ₂ ratio (lower = stricter planarity)
        double linearity = 0.5; // min σ₂/σ₁ ratio (higher = stricter non-linearity)
    };

    inline void declare_config(PlanarityCheckConfig &config)
    {
        using namespace config;
        name("PlanarityCheckConfig");
        field(config.planarity, "planarity");
        field(config.linearity, "linearity");
        check(config.planarity, GT, 0.0, "planarity");
        check(config.planarity, LT, 1.0, "planarity");
        check(config.linearity, GT, 0.0, "linearity");
        check(config.linearity, LT, 1.0, "linearity");
    }

    /// @ingroup config
    /// @brief Clustering parameters for point cluster validation
    struct ClusteringConfig
    {
        size_t min_points = 5;
        double max_plane_thickness = 0.1;          // [m]
        double sampling_voxel_size = 2.5;          // [m], voxel size to use when supplementing new clusters
        uint32_t insert_lag = 2;                   // keyframe delay to use when inserting new clusters from keyframes
        double normal_consistency_threshold = 0.9; // [0-1], accepting new points based updated normal consistency
        /// @brief Joint check of the whole cluster at tracking, `0`: off. A new point is accepted only if the plane
        /// fit of all cluster points incl. the new one is valid and their RMS distance is below this value.
        double max_joint_rms = 0.0; // [m]
        /// @brief A cluster is pruned when the marginalization of a keyframe leaves it with fewer points than this.
        size_t min_factor_points = 3;
    };

    inline void declare_config(ClusteringConfig &config)
    {
        using namespace config;
        name("ClusteringConfig");
        field(config.min_points, "min_points");
        field(config.max_plane_thickness, "max_plane_thickness", "m");
        field(config.sampling_voxel_size, "sampling_voxel_size", "m");
        field(config.insert_lag, "insert_lag", "keyframes");
        field(config.normal_consistency_threshold, "normal_consistency_threshold");
        field(config.max_joint_rms, "max_joint_rms", "m");
        field(config.min_factor_points, "min_factor_points");
        check(config.min_points, GT, 0, "min_points");
        check(config.max_plane_thickness, GT, 0.0, "max_plane_thickness");
        check(config.sampling_voxel_size, GT, 0.0, "sampling_voxel_size");
        check(config.insert_lag, GE, 0, "insert_lag");
        check(config.normal_consistency_threshold, GT, 0.0, "normal_consistency_threshold");
        check(config.normal_consistency_threshold, LT, 1.0, "normal_consistency_threshold");
        check(config.max_joint_rms, GE, 0.0, "max_joint_rms");
        check(config.min_factor_points, GE, 3, "min_factor_points"); // a plane fit needs 3 points
    }

    /// @brief Config for the adaptive-gain `voxel_size` PD controller implemented in
    /// ["GenZ-LIO" (Lee et. al. 2026)](https://arxiv.org/abs/2603.16273)
    /// @details Some defaults are used from the paper while others make sense in this project.
    struct AdaptiveVoxelizationConfig
    {
        /// @brief N_min, N_max, in the paper.
        std::size_t min_pts = 1000, max_pts = 4000; // num pts
        /// @brief \tau_{m} in the paper.
        double range_saturation = 40; // [m]
        /// @brief \lambda_{p}, \lambda_{d} in the paper.
        double pts_saturation_p = 0.1, pts_saturation_d = 0.2;
        /// @brief d_{\text{min}}, d_{\text{max}} in the paper.
        double min_voxel_size = 0.025, max_voxel_size = 1.75;
        /// @brief Controller gain boundaries
        double kp_min = 5e-6, kp_max = 5e-5, kd_min = 5e-8, kd_max = 5e-7;
    };

    inline void declare_config(AdaptiveVoxelizationConfig &config)
    {
        using namespace config;
        name("AdaptiveVoxelizationConfig");
        field(config.min_pts, "min_pts");
        field(config.max_pts, "max_pts");
        field(config.range_saturation, "range_saturation");
        field(config.pts_saturation_p, "pts_saturation_p");
        field(config.pts_saturation_d, "pts_saturation_d");
        field(config.min_voxel_size, "min_voxel_size");
        field(config.max_voxel_size, "max_voxel_size");
        field(config.kp_min, "kp_min");
        field(config.kp_max, "kp_max");
        field(config.kd_min, "kd_min");
        field(config.kd_max, "kd_max");
        check(config.pts_saturation_p, GT, 0.0, "pts_saturation_p");
        check(config.pts_saturation_p, LE, 1.0, "pts_saturation_d");
    }

    /// @brief Keyframe creation thresholds
    struct KeyframeConfig
    {
        double thresh_distance = 0.075; // [m]
        double thresh_angle = 0.087;    // [rad], ~5 degrees
        size_t thresh_elapsed_scans = 5;
    };

    inline void declare_config(KeyframeConfig &config)
    {
        using namespace config;
        name("KeyframeConfig");
        field(config.thresh_distance, "thresh_distance", "m");
        field(config.thresh_angle, "thresh_angle", "rad");
        field(config.thresh_elapsed_scans, "thresh_elapsed_scans");
        check(config.thresh_distance, GT, 0.0, "thresh_distance");
        check(config.thresh_angle, GT, 0.0, "thresh_angle");
    }

    /// @brief LiDAR frontend processing parameters
    struct LidarFrontendConfig
    {
        double voxel_size = 2.0; // [m]
        bool undistort = true;   // disable for solid state LiDARs
        // EXPERIMENT (A/B): keyframe cloud from the scan buffer
        // true: the keyframe cloud is the newest scan only, false: accumulate all scans since the last keyframe
        bool last_scan_only = true;
        int knn_neighbors = 5;
        PlanarityCheckConfig planarity_check;
        ClusteringConfig clustering;
        KeyframeConfig keyframe;
        AdaptiveVoxelizationConfig adaptive_voxelization;
    };

    inline void declare_config(LidarFrontendConfig &config)
    {
        using namespace config;
        name("LidarFrontendConfig");
        field(config.voxel_size, "voxel_size", "m");
        field(config.undistort, "undistort");
        field(config.last_scan_only, "last_scan_only");
        field(config.knn_neighbors, "knn_neighbors");
        field(config.planarity_check, "planarity_check");
        field(config.clustering, "clustering");
        field(config.keyframe, "keyframe");
        field(config.adaptive_voxelization, "adaptive_voxelization");
        check(config.voxel_size, GT, 0.0, "voxel_size");
        check(config.knn_neighbors, GT, 0, "knn_neighbors");
    }

    /// @brief Robust kernel types for the LiDAR point-to-plane factors
    enum class LidarKernelType
    {
        None,
        Huber,
        GemanMcClure,
        Cauchy
    };

    /// @brief Parse a kernel name ("none", "huber", "geman_mcclure", "cauchy").
    /// @return The kernel type, or `std::nullopt` for an unknown name.
    inline std::optional<LidarKernelType> parseLidarKernelType(const std::string &name)
    {
        if (name == "none")
            return LidarKernelType::None;
        if (name == "huber")
            return LidarKernelType::Huber;
        if (name == "geman_mcclure")
            return LidarKernelType::GemanMcClure;
        if (name == "cauchy")
            return LidarKernelType::Cauchy;
        return std::nullopt;
    }

    /// @brief Robust kernel of the LiDAR factors. The threshold acts on the norm of the whitened residual.
    struct LidarKernelConfig
    {
        // Default from the exp14 kernel sweep (ticket #7): Huber 1.345 passes APE 1 m latest.
        std::string type = "huber"; // none | huber | geman_mcclure | cauchy
        double threshold = 1.345;   // [whitened units], ignored for "none"
        /// Parsed from `type` in `declare_config` only. Set `type` through a config load, not directly.
        LidarKernelType kernel_type = LidarKernelType::Huber;
    };

    inline void declare_config(LidarKernelConfig &config)
    {
        using namespace config;
        name("LidarKernelConfig");
        field(config.type, "type");
        field(config.threshold, "threshold");
        const auto parsed = parseLidarKernelType(config.type);
        checkCondition(parsed.has_value(),
                       "lidar_kernel.type must be one of: none, huber, geman_mcclure, cauchy (got '" + config.type +
                           "')");
        if (parsed)
        {
            config.kernel_type = *parsed;
            if (*parsed != LidarKernelType::None)
                check(config.threshold, GT, 0.0, "threshold");
        }
    }

    /// @brief Backend optimization parameters
    struct BackendConfig
    {
        LidarKernelConfig lidar_kernel;
        size_t sliding_window_size = 7; // [keyframes]
        double init_time_window = 2.0;  // [sec.]
        size_t solver_iterations = 2;
        double isam2_relinearize_threshold = 0.01; // frobenius norm for relinearization on state variables
        /// @brief Add one prior on the leaving pose per LiDAR cluster at marginalization
        /// (`PointToPlaneFactor::createMarginalizationFactor`).
        bool single_pose_marginalization_factors = true;
        /// @brief Outlier test on the LiDAR factors after the first iSAM2 update of a keyframe, `0`: off. A factor is
        /// removed and its cluster pruned if its squared whitened residual (without the robust kernel) is above this
        /// value. 3.841 is the 95 % quantile of chi-square with 1 degree of freedom.
        double lidar_chi2_threshold = 0.0;
        /// @brief Control for one experiment, not a method. Empty: off. Entry `k` is the number of LiDAR factors to
        /// remove at keyframe index `k`, drawn at random from all live ones. No entry: nothing is removed. With a list,
        /// there is no outlier test, also with `lidar_chi2_threshold > 0`.
        std::vector<size_t> lidar_random_removals;
        /// @brief Seed of the draw for `lidar_random_removals`, the generator starts from it and the keyframe index.
        size_t lidar_random_seed = 0;
    };

    inline void declare_config(BackendConfig &config)
    {
        using namespace config;
        name("BackendConfig");
        field(config.lidar_kernel, "lidar_kernel");
        field(config.sliding_window_size, "sliding_window_size", "keyframes");
        field(config.init_time_window, "init_time_window", "s");
        field(config.solver_iterations, "solver_iterations");
        field(config.isam2_relinearize_threshold, "isam2_relinearize_threshold");
        field(config.single_pose_marginalization_factors, "single_pose_marginalization_factors");
        field(config.lidar_chi2_threshold, "lidar_chi2_threshold");
        field(config.lidar_random_removals, "lidar_random_removals");
        field(config.lidar_random_seed, "lidar_random_seed");
        check(config.sliding_window_size, GT, 0, "sliding_window_size");
        check(config.init_time_window, GT, 0.0, "init_time_window");
        check(config.solver_iterations, GT, 0, "solver_iterations");
        check(config.isam2_relinearize_threshold, GT, 0.0, "isam2_relinearize_threshold");
        check(config.lidar_chi2_threshold, GE, 0.0, "lidar_chi2_threshold");
    }

    /// @brief Zero-velocity update at keyframes where the IMU shows a static platform
    struct ZeroVelocityUpdateConfig
    {
        bool enabled = true;              // detect a static IMU window before each keyframe and add a velocity prior
        bool constrain_pose = false;      // also add an identity between-pose factor on X(k-1), X(k)
        double gyro_std_threshold = 0.01; // [rad/s], all axes
        double acc_std_threshold = 0.1;   // [m/s^2], x/y axes
        double window_duration = 0.5;     // [s], length of the IMU window for the test
    };

    inline void declare_config(ZeroVelocityUpdateConfig &config)
    {
        using namespace config;
        name("ZeroVelocityUpdateConfig");
        field(config.enabled, "enabled");
        field(config.constrain_pose, "constrain_pose");
        field(config.gyro_std_threshold, "gyro_std_threshold", "rad/s");
        field(config.acc_std_threshold, "acc_std_threshold", "m/s^2");
        field(config.window_duration, "window_duration", "s");
        check(config.gyro_std_threshold, GT, 0.0, "gyro_std_threshold");
        check(config.acc_std_threshold, GT, 0.0, "acc_std_threshold");
        check(config.window_duration, GT, 0.0, "window_duration");
    }

    /// @brief IMU noise parameters
    struct ImuFrontendConfig
    {
        /// Lower bound per axis for the continuous-time white noise densities that the static initialization
        /// estimates. Use the sensor datasheet values, as the static estimate lacks vibration and comes after the
        /// sensor's internal filter. Zero disables the floor.
        Eigen::Vector3d accelerometer_noise_density_floor{0, 0, 0}; // [(m/s^2)^2/Hz]
        Eigen::Vector3d gyroscope_noise_density_floor{0, 0, 0};     // [(rad/s)^2/Hz]
        ZeroVelocityUpdateConfig zero_velocity_update;
    };

    inline void declare_config(ImuFrontendConfig &config)
    {
        using namespace config;
        name("ImuFrontendConfig");
        field(config.accelerometer_noise_density_floor, "accelerometer_noise_density_floor", "(m/s^2)^2/Hz");
        field(config.gyroscope_noise_density_floor, "gyroscope_noise_density_floor", "(rad/s)^2/Hz");
        field(config.zero_velocity_update, "zero_velocity_update");
        check(config.accelerometer_noise_density_floor.minCoeff(), GE, 0.0, "accelerometer_noise_density_floor");
        check(config.gyroscope_noise_density_floor.minCoeff(), GE, 0.0, "gyroscope_noise_density_floor");
    }

    /// @brief Point cloud filtering parameters
    struct PointFilterConfig
    {
        double min_distance = 2.5;   // [m]
        double max_distance = 100.0; // [m]
    };

    inline void declare_config(PointFilterConfig &config)
    {
        using namespace config;
        name("PointFilterConfig");
        field(config.min_distance, "min_distance", "m");
        field(config.max_distance, "max_distance", "m");
        check(config.min_distance, GE, 0.0, "min_distance");
        check(config.max_distance, GT, config.min_distance, "max_distance");
    }

    /// @brief Camera frontend processing parameters
    struct CameraFrontendConfig
    {
        std::string color_space = "RGB"; // "RGB" or "BGR"
        bool colorize_scans = true;
        double sync_tolerance = 0.01;  // [s], max. temporal offset for LiDAR-camera sync
        double keepalive_window = 0.6; // [s], how long images are kept before being discarded
    };

    inline void declare_config(CameraFrontendConfig &config)
    {
        using namespace config;
        name("CameraFrontendConfig");
        field(config.color_space, "color_space");
        field(config.colorize_scans, "colorize_scans");
        field(config.sync_tolerance, "sync_tolerance", "s");
        field(config.keepalive_window, "keepalive_window", "s");
        check(config.sync_tolerance, GT, 0.0, "sync_tolerance");
        check(config.keepalive_window, GT, 0.0, "keepalive_window");
    }

    /// @brief IMU-LiDAR extrinsic calibration
    struct ImuLidarTransformConfig
    {
        Eigen::Vector3d translation{-0.011, -0.02329, 0.04412}; // [m]
        Eigen::Vector4d rotation{0, 0, 0, 1};                   // hamilton quaternion (x, y, z, w)

        /// @brief Convert config to gtsam::Pose3
        gtsam::Pose3 toPose3() const
        {
            // eigen quaternion uses (w, x, y, z) constructor order
            Eigen::Quaterniond quat(rotation(3), rotation(0), rotation(1), rotation(2));
            return gtsam::Pose3(gtsam::Rot3(quat.normalized().toRotationMatrix()), gtsam::Point3(translation));
        }
    };

    inline void declare_config(ImuLidarTransformConfig &config)
    {
        using namespace config;
        name("ImuLidarTransformConfig");
        field(config.translation, "translation", "m");
        field(config.rotation, "rotation");
    }

    /// @brief IMU-Camera extrinsic calibration
    struct ImuCameraTransformConfig
    {
        Eigen::Vector3d translation{0, 0, 0}; // [m]
        Eigen::Vector4d rotation{0, 0, 0, 1}; // hamilton quaternion (x, y, z, w)

        /// @brief Convert config to Eigen::Isometry3d
        Eigen::Isometry3d toIsometry3d() const
        {
            Eigen::Quaterniond quat(rotation(3), rotation(0), rotation(1), rotation(2));
            Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
            tf.linear() = quat.normalized().toRotationMatrix();
            tf.translation() = translation;
            return tf;
        }

        /// @brief Convert config to gtsam::Pose3
        gtsam::Pose3 toPose3() const
        {
            Eigen::Quaterniond quat(rotation(3), rotation(0), rotation(1), rotation(2));
            return gtsam::Pose3(gtsam::Rot3(quat.normalized().toRotationMatrix()), gtsam::Point3(translation));
        }
    };

    inline void declare_config(ImuCameraTransformConfig &config)
    {
        using namespace config;
        name("ImuCameraTransformConfig");
        field(config.translation, "translation", "m");
        field(config.rotation, "rotation");
    }

    /// @brief Extrinsic calibration parameters
    struct ExtrinsicsConfig
    {
        bool temporal_calibration_enabled = false;
        bool extrinsic_calibration_enabled = false;
        ImuLidarTransformConfig imu_T_lidar;
        ImuCameraTransformConfig imu_T_camera;
        double imu_t_lidar = 0.0; // initial temporal offset [s]
    };

    inline void declare_config(ExtrinsicsConfig &config)
    {
        using namespace config;
        name("ExtrinsicsConfig");
        field(config.temporal_calibration_enabled, "temporal_calibration_enabled");
        field(config.extrinsic_calibration_enabled, "extrinsic_calibration_enabled");
        field(config.imu_T_lidar, "imu_T_lidar");
        field(config.imu_T_camera, "imu_T_camera");
        field(config.imu_t_lidar, "imu_t_lidar", "s");
    }

    /// @brief Pinhole camera projection parameters
    struct PinholeParameters
    {
        double fx = 0.0; // [px]
        double fy = 0.0; // [px]
        double cx = 0.0; // [px]
        double cy = 0.0; // [px]
    };

    inline void declare_config(PinholeParameters &config)
    {
        using namespace config;
        name("PinholeParameters");
        field(config.fx, "fx", "px");
        field(config.fy, "fy", "px");
        field(config.cx, "cx", "px");
        field(config.cy, "cy", "px");
        check(config.fx, GT, 0.0, "fx");
        check(config.fy, GT, 0.0, "fy");
        check(config.cx, GT, 0.0, "cx");
        check(config.cy, GT, 0.0, "cy");
    }

    /// @brief Camera intrinsic calibration
    /// @note `model` must be "PinholeRadTan" (RadTan distortion) or "PinholeEquidistant" (fisheye, unsupported).
    struct CameraIntrinsicsConfig
    {
        std::string model = "PinholeRadTan";
        PinholeParameters pinhole_parameters;
        std::vector<double> distortion_coefficients;
    };

    inline void declare_config(CameraIntrinsicsConfig &config)
    {
        using namespace config;
        name("CameraIntrinsicsConfig");
        field(config.model, "model");
        field(config.pinhole_parameters, "pinhole_parameters");
        field(config.distortion_coefficients, "distortion_coefficients");
    }

    /// @brief Intrinsic calibration parameters
    struct IntrinsicsConfig
    {
        CameraIntrinsicsConfig camera;
    };

    inline void declare_config(IntrinsicsConfig &config)
    {
        using namespace config;
        name("IntrinsicsConfig");
        field(config.camera, "camera");
    }

    /// @brief Parameters for scan-to-map registration using the frozen global map.
    struct ScanToMapRegistrationConfig
    {
        // [m], inflates the query AABB before submap candidate search, compensates for odometry drift at boundaries
        double aabb_inflation_margin = 0.25;
        size_t max_candidates = 5;      // max frozen submaps returned per search
        double cache_voxel_size = 0.15; // [m], voxel size for the merged reference map
        // voxel sizes per ICP scale, strictly decreasing, last entry may be -1 for original resolution
        std::vector<double> voxel_sizes = {0.4, 0.2, -1.0};
        // max correspondence distance per ICP scale
        std::vector<double> max_correspondence_distances = {1.0, 0.5, 0.2};
        // max ICP iterations per scale
        std::vector<int> max_iterations_per_scale = {30, 15, 10};
        double fitness_threshold = 0.3; // min inlier ratio to accept the registration result
    };

    inline void declare_config(ScanToMapRegistrationConfig &config)
    {
        using namespace config;
        name("ScanToMapRegistrationConfig");
        field(config.aabb_inflation_margin, "aabb_inflation_margin", "m");
        field(config.max_candidates, "max_candidates");
        field(config.cache_voxel_size, "cache_voxel_size", "m");
        field(config.voxel_sizes, "voxel_sizes");
        field(config.max_correspondence_distances, "max_correspondence_distances");
        field(config.max_iterations_per_scale, "max_iterations_per_scale");
        field(config.fitness_threshold, "fitness_threshold");
        check(config.aabb_inflation_margin, GE, 0.0, "aabb_inflation_margin");
        check(config.max_candidates, GT, 0, "max_candidates");
        check(config.cache_voxel_size, GT, 0.0, "cache_voxel_size");
        check(config.fitness_threshold, GT, 0.0, "fitness_threshold");
    }

    /// @brief Bundle adjustment parameters for submap-level pose graph optimization
    struct BundleAdjustmentConfig
    {
        // run the secondary BA thread and scan-to-map registration against its global map,
        // disabled by default (i.e. when the key is absent) so that only the sliding-window odometry runs
        bool enabled = false;
        double submap_min_distance = 5.0; // [m], min travel from last accepted submap before accepting a new one
        double submap_min_angle = 0.785;  // [rad], min rotation (~45 deg) from last accepted submap
        double icp_voxel_correpsondence_factor = 1.5;     // multiplier factor on system voxel size
        int icp_iterations = 50;                          // max iterations for ICP convergence
        double refinement_voxel_size = 0.2;               // [m], voxel size applied to each accepted submap
        double loop_closure_search_radius = 15.0;         // [m], max pose distance for non-sequential loop closure
        double loop_closure_min_fitness = 0.3;            // min ICP inlier ratio to accept a loop closure edge
        double convergence_pose_delta_translation = 0.05; // [m], freeze submap when PGO translation delta is below this
        double convergence_pose_delta_rotation = 0.01;    // [rad], freeze submap when PGO rotation delta is below this
        int max_align_iterations = 5;                     // hard cap on PGO passes before forced freeze
        ScanToMapRegistrationConfig scan_to_map_registration;
    };

    inline void declare_config(BundleAdjustmentConfig &config)
    {
        using namespace config;
        name("BundleAdjustmentConfig");
        field(config.enabled, "enabled");
        field(config.submap_min_distance, "submap_min_distance", "m");
        field(config.submap_min_angle, "submap_min_angle", "rad");
        field(config.icp_voxel_correpsondence_factor, "icp_voxel_correpsondence_factor");
        field(config.icp_iterations, "icp_iterations");
        field(config.refinement_voxel_size, "refinement_voxel_size", "m");
        field(config.loop_closure_search_radius, "loop_closure_search_radius", "m");
        field(config.loop_closure_min_fitness, "loop_closure_min_fitness");
        field(config.convergence_pose_delta_translation, "convergence_pose_delta_translation", "m");
        field(config.convergence_pose_delta_rotation, "convergence_pose_delta_rotation", "rad");
        field(config.max_align_iterations, "max_align_iterations");
        field(config.scan_to_map_registration, "scan_to_map_registration");
        check(config.submap_min_distance, GT, 0.0, "submap_min_distance");
        check(config.submap_min_angle, GT, 0.0, "submap_min_angle");
        check(config.icp_voxel_correpsondence_factor, GT, 0.0, "icp_voxel_correpsondence_factor");
        check(config.icp_iterations, GT, 0, "icp_iterations");
        check(config.refinement_voxel_size, GT, 0.0, "refinement_voxel_size");
        check(config.loop_closure_search_radius, GT, 0.0, "loop_closure_search_radius");
        check(config.loop_closure_min_fitness, GT, 0.0, "loop_closure_min_fitness");
        check(config.convergence_pose_delta_translation, GT, 0.0, "convergence_pose_delta_translation");
        check(config.convergence_pose_delta_rotation, GT, 0.0, "convergence_pose_delta_rotation");
        check(config.max_align_iterations, GT, 0, "max_align_iterations");
    }

    /// @brief Main mapping system configuration
    struct MappingConfig
    {
        BackendConfig backend;
        ImuFrontendConfig imu_frontend;
        LidarFrontendConfig lidar_frontend;
        CameraFrontendConfig camera_frontend;
        PointFilterConfig point_filter;
        ExtrinsicsConfig extrinsics;
        IntrinsicsConfig intrinsics;
        BundleAdjustmentConfig bundle_adjustment;
    };

    inline void declare_config(MappingConfig &config)
    {
        using namespace config;
        name("MappingConfig");
        field(config.backend, "backend");
        field(config.imu_frontend, "imu_frontend");
        field(config.lidar_frontend, "lidar_frontend");
        field(config.camera_frontend, "camera_frontend");
        field(config.point_filter, "point_filter");
        field(config.extrinsics, "extrinsics");
        field(config.intrinsics, "intrinsics");
        field(config.bundle_adjustment, "bundle_adjustment");
    }

} // namespace mapping

#endif // MAPPING_CONFIG_HPP_
