/// @file
/// @ingroup frontend_imu
#include <gtsam/geometry/Pose3.h>
#include <mapping/frontend/ImuFrontend.hpp>
#include <mapping/helpers.hpp> // Scan2PCD

namespace mapping
{
    ImuFrontend::ImuFrontend()
    {
        auto params = gtsam::PreintegratedCombinedMeasurements::Params::MakeSharedU();
        // noise values from:
        // https://github.com/RomanStadlhuber/mid360_docker/blob/main/mid360_runner/config/mapping_mid360.yaml#L13
        constexpr double
            // sensor readout noise
            accelerometerNoise = 0.05,
            gyroscopeNoise = 0.005,
            // bias random walk noise
            accelBiasRandomWalk = 0.0005, gyroBiasRandomWalk = 0.00005;
        // sensor readout noise
        params->accelerometerCovariance = gtsam::I_3x3 * std::pow(accelerometerNoise, 2);
        params->gyroscopeCovariance = gtsam::I_3x3 * std::pow(gyroscopeNoise, 2);
        // bias random walk noise
        params->biasAccCovariance = gtsam::I_3x3 * std::pow(accelBiasRandomWalk, 2);
        params->biasOmegaCovariance = gtsam::I_3x3 * std::pow(gyroBiasRandomWalk, 2);
        // bias value from:
        // https://github.com/hku-mars/FAST_LIO/blob/7cc4175de6f8ba2edf34bab02a42195b141027e9/include/use-ikfom.hpp#L35
        params->integrationCovariance = gtsam::I_3x3 * 1e-8;
        /* GTSAM 4.2 adds biasAccOmegaInt to the acc and gyro covariance in every preintegration step.
         * Its default I_6x6 then adds about dt [rad^2] of rotation variance and hides the sensor noise densities.
         * 1e-8 is hand-picked: it adds per step like a noise density, ~17 % on the BMI085 gyro floor (6e-8).
         */
        params->biasAccOmegaInt = gtsam::I_6x6 * 1e-8;
        const gtsam::Vector6 commonBias{gtsam::Vector6::Ones() * 0.0001};
        gtsam::imuBias::ConstantBias priorImuBias{commonBias};
        preintegrator_ = gtsam::PreintegratedCombinedMeasurements(params, priorImuBias);
    }

    void ImuFrontend::initializeFromStatic(const Eigen::Vector3d &accNoiseDensity,
                                           const Eigen::Vector3d &gyroNoiseDensity,
                                           const gtsam::imuBias::ConstantBias &initialBias)
    {
        if (isInitialized_)
            throw std::runtime_error("::: [ERROR] Tried to initialize (static) IMU frontend twice. :::");
        preintegrator_.params()->accelerometerCovariance = accNoiseDensity.asDiagonal();
        preintegrator_.params()->gyroscopeCovariance = gyroNoiseDensity.asDiagonal();
        preintegrator_.resetIntegrationAndSetBias(initialBias);
        isInitialized_ = true;
    }

    gtsam::NavState ImuFrontend::preintegrateIMU(const States &states, Buffers &buffers)
    {
        if (!isInitialized_)
            throw std::runtime_error(
                "::: [ERROR] Tried to preintegrate IMU measurements without initializing the IMU frontend. :::");
        // Lock the buffers for accessing values
        std::unique_lock<std::mutex> lockImuBuffer(buffers.getMtxImuBuffer());
        std::map<double, std::shared_ptr<ImuData>> &imuBuffer = buffers.getImuBuffer();
        std::map<double, std::shared_ptr<gtsam::NavState>> &preintegrationBuffer = buffers.getPreintegrationBuffer();

        // guard against empty buffer (caused by multi-threaded executor while CPU under load)
        if (imuBuffer.empty())
        {
            lockImuBuffer.unlock();
            return preintegrator_.predict(states.getPreintegrationRefState(), states.getCurrentBias());
        }

        // only need to lock the preintegrator buffer when there's IMU data to process
        // the buffer only needs to exit with function scope, so it's safe to use RAII here
        std::lock_guard<std::mutex> lockPreintegrationBuffer(buffers.getMtxPreintegrationBuffer());

        // Perform preintegration to decide whether a new keyframe is needed
        for (auto imuIt = imuBuffer.begin(); imuIt != imuBuffer.end(); ++imuIt)
        {
            const auto [timestamp, u] = *imuIt;
            const double dt =
                imuIt == imuBuffer.begin() ? timestamp - states.tLastImu_ : timestamp - std::prev(imuIt)->first;
            // Integrate measurement
            preintegrator_.integrateMeasurement(u->acceleration, u->angular_velocity, dt);
            const gtsam::NavState w_X_propagated =
                preintegrator_.predict(states.getPreintegrationRefState(), states.getCurrentBias());
            preintegrationBuffer.insert({timestamp, std::make_shared<gtsam::NavState>(w_X_propagated)});
        }

        // Save last imu timestamp and clear the buffer
        states.setLastImuTime(imuBuffer.rbegin()->first);
        imuBuffer.clear();
        lockImuBuffer.unlock();
        const gtsam::NavState w_X_propagated =
            preintegrator_.predict(states.getPreintegrationRefState(), states.getCurrentBias());
        preintegrationBuffer.insert({states.tLastImu_, std::make_shared<gtsam::NavState>(w_X_propagated)});
        return w_X_propagated;
    }

    void ImuFrontend::resetPreintegrator(const States &states)
    {
        states.setPreintegrationRefState(states.getCurrentState());
        preintegrator_.resetIntegrationAndSetBias(states.getCurrentBias());
    }

    void ImuFrontend::undistortScans(States &states, Buffers &buffers, const MappingConfig &config)
    {
        /**
         * IMPORTANT: all transformations need to be converted to and calculated within
         * the LiDAR frames.
         * By default, preintegrated measurements will be expressing the IMU frame!
         **/
        // both RAII locks exit with function scope
        std::lock_guard<std::mutex> lockLidarBuffer(buffers.getMtxLidarBuffer()),
            lockPreintegrationBuffer(buffers.getMtxPreintegrationBuffer());

        std::map<double, std::shared_ptr<LidarData>> &lidarBuffer = buffers.getLidarBuffer();
        std::map<double, std::shared_ptr<gtsam::NavState>> &preintegrationBuffer = buffers.getPreintegrationBuffer();
        states.setLastScanTime(lidarBuffer.rbegin()->first);

        // LiDAR-IMU extrinsic calibration, used to convert preintegration poses into LiDAR frame
        const gtsam::Pose3 lidar_T_imu = states.getImuToLidarExtrinsic().inverse(),
                           w_T_kf = states.lastKeyframePose().compose(states.getImuToLidarExtrinsic());

        // Undistort between individual scans
        // with last_scan_only, the older scans never reach a keyframe cloud: process only the newest one
        const auto itFirstScan =
            config.lidar_frontend.last_scan_only ? std::prev(lidarBuffer.end()) : lidarBuffer.begin();
        for (auto it = itFirstScan; it != lidarBuffer.end(); ++it)
        {
            const auto [tScan, scan] = *it;
            // find pose of the scan according to preintegration
            // NOTE: this is the state at the scan **start** time!
            const gtsam::NavState w_X_scan =
                TransformNavstate(lidar_T_imu, *(preintegrationBuffer.lower_bound(tScan))->second);
            // undistort scan, if enabled
            if (config.lidar_frontend.undistort)
                for (std::size_t i = 0; i < scan->points.size(); ++i)
                {
                    const Eigen::Vector3d pt = scan->points[i];
                    const double dt = scan->offset_times[i], tPoint = tScan + dt;
                    const gtsam::NavState w_X_point =
                        TransformNavstate(lidar_T_imu, *(preintegrationBuffer.lower_bound(tPoint))->second);
                    const gtsam::Pose3 scan_T_pt{w_X_scan.pose().between(w_X_point.pose())};
                    // Undistort point with inverse to correct motion distortion
                    const Eigen::Vector3d velocity1stOrderOffset =
                                              w_X_point.pose().rotation().inverse() * w_X_point.velocity() * dt,
                                          ptUndistorted = scan_T_pt.transformFrom(pt) + velocity1stOrderOffset;
                    scan->points[i] = ptUndistorted;
                }
            /**
             * Convert scan to pointcloud, voxelize and buffer with relative pose to last keyframe
             * NOTE: the undistorted scan pointcloud is not yet transformed as this
             */
            open3d::geometry::PointCloud pcdScan =
                Scan2PCD(scan, config.point_filter.min_distance, config.point_filter.max_distance);
            std::shared_ptr<open3d::geometry::PointCloud> ptrPcdScanVoxelized =
                pcdScan.VoxelDownSample(states.getVoxelSize());

            // Buffer undistorted scan, carrying the camera association forward
            // NOTE: using pose of the scan w.r.t. the current keyframe we are undistorting into,
            // as this is how scan accumulation has used it historically
            const gtsam::Pose3 kf_T_scan = w_T_kf.between(w_X_scan.pose());
            buffers.bufferScan(kf_T_scan, ptrPcdScanVoxelized, scan->syncedCameraData);
            // update pose and time reference for computing delta between scans in next iteration
        }

        // NOTE: at this point all scans have been undistorted and buffered, so we only need to use the PCD buffer
        // Erase processed raw scan data and release buffer lock
        lidarBuffer.clear();
        preintegrationBuffer.clear();
    }
} // namespace mapping
