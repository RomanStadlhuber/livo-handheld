/// @file
/// @ingroup buffers
#pragma once

#ifndef MAPPING_BUFFERS_HPP_
#define MAPPING_BUFFERS_HPP_

#include <mapping/types.hpp>
#include <open3d/geometry/PointCloud.h>
#include <memory>
#include <mutex>
#include <list>
#include <map>

namespace mapping
{
    /// @ingroup buffers
    class Buffers
    {
    public:
        Buffers() = default;
        ~Buffers() = default;

        /// @brief Feed an IMU measurement to the system
        /// @param imu_data IMU acceleration and angular velocity
        /// @param timestamp Measurement timestamp
        void feedImu(const std::shared_ptr<ImuData> &imu_data, double timestamp);

        /// @brief Feed a LiDAR scan to the system
        /// @param lidar_data LiDAR points with per-point timestamps
        /// @param timestamp Scan timestamp
        void feedLidar(const std::shared_ptr<LidarData> &lidar_data, double timestamp);

        /// @brief Feed images from the camera to the system.
        /// @param camera_data The camera image.
        /// @param timestamp Image timestamp.
        void feedCamera(const std::shared_ptr<CameraData> &camera_data, double timestamp);

        /// @brief Add a new (undistorted) scan pointcloud to the scan buffer (but don't apply pose transformation)
        /// @details The scan pointcloud is expected to be undistorted already, but all points lie in the scan frame.
        /// Use the scan buffer entries pose data to transform the scan to the desired frame.
        /// @param scanPoseToLastKeyframe Pose of the scan relative to last keyframe
        /// @param pcdScan Voxelized pointcloud of the scan
        /// @param syncedCameraData Temporally synced camera image (nullptr if no association exists)
        void bufferScan(const gtsam::Pose3 &scanPoseToLastKeyframe,
                        std::shared_ptr<open3d::geometry::PointCloud> pcdScan,
                        std::shared_ptr<CameraData> syncedCameraData = nullptr);

        void bufferPreintegrationState(const double &timestamp, const gtsam::NavState &state);

        /// @brief Get mutexes for lock guard or unique lock.
        /// You should always lock the corresponding mutex before accessing the buffers.
        std::mutex &getMtxImuBuffer() { return mtxImuBuffer_; };
        std::mutex &getMtxLidarBuffer() { return mtxLidarBuffer_; };
        std::mutex &getMtxCameraBuffer() { return mtxCameraBuffer_; };
        std::mutex &getMtxPreintegrationBuffer() { return mtxPreintegrationBuffer_; };
        /// @brief Getters for the actual buffer data.
        std::map<double, std::shared_ptr<ImuData>> &getImuBuffer() { return imuBuffer_; };
        std::map<double, std::shared_ptr<LidarData>> &getLidarBuffer() { return lidarBuffer_; };
        std::map<double, std::shared_ptr<CameraData>> &getCameraBuffer() { return cameraBuffer_; };
        std::map<double, std::shared_ptr<gtsam::NavState>> &getPreintegrationBuffer() { return preintegrationBuffer_; };
        std::list<ScanBuffer> &getScanBuffer() { return scanBuffer_; };

        /// @brief Discard all buffered sensor data.
        void reset();

        /// @brief The number of scans that have elapsed since the last keyfarme w
        /// @return
        std::size_t numScansSinceLastKeyframe() const { return scanBuffer_.size(); };

    private:
        // mutexes to lock buffer access
        std::mutex mtxLidarBuffer_, mtxImuBuffer_, mtxPreintegrationBuffer_, mtxCameraBuffer_;
        // Buffers for incoming data
        std::map<double, std::shared_ptr<ImuData>> imuBuffer_;
        std::map<double, std::shared_ptr<LidarData>> lidarBuffer_;
        std::map<double, std::shared_ptr<CameraData>> cameraBuffer_;
        // @brief Full IMU-rate preintegration results (i.e. for every IMU reading).
        // @detail Used to undistort scans using the true per-point pose estimate, rather
        // than doing linear velocity interpolation between keyframe states.
        // NOTE: the buffer should only be filled when preintegrating between KFs and
        // cleared afterwards!
        std::map<double, std::shared_ptr<gtsam::NavState>> preintegrationBuffer_;
        /// @brief Undistorted scans that have not yet been merged into keyframe submaps.
        std::list<ScanBuffer> scanBuffer_;
    };
} // namespace mapping

#endif // MAPPING_BUFFERS_HPP_
