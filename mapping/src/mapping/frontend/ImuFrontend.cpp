/// @file
/// @ingroup frontend_imu
#include <gtsam/geometry/Pose3.h>
#include <mapping/frontend/ImuFrontend.hpp>
#include <mapping/helpers.hpp> // Scan2PCD, scanEndTime
#include <mapping/logging.hpp>

#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <algorithm>
#include <cmath>
#include <optional>

SETUP_LOGS(DEBUG, "ImuFrontend");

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
                                           const gtsam::imuBias::ConstantBias &initialBias, double tPreintegrationStart)
    {
        if (isInitialized_)
            throw std::runtime_error("::: [ERROR] Tried to initialize (static) IMU frontend twice. :::");
        preintegrator_.params()->accelerometerCovariance = accNoiseDensity.asDiagonal();
        preintegrator_.params()->gyroscopeCovariance = gyroNoiseDensity.asDiagonal();
        preintegrator_.resetIntegrationAndSetBias(initialBias);
        tPreintegrationStart_ = tPreintegrationStart;
        tSamplesComplete_ = tPreintegrationStart;
        isInitialized_ = true;
    }

    std::optional<gtsam::NavState> ImuFrontend::preintegrateIMU(const States &states, Buffers &buffers,
                                                                const MappingConfig &config)
    {
        if (!isInitialized_)
            throw std::runtime_error(
                "::: [ERROR] Tried to preintegrate IMU measurements without initializing the IMU frontend. :::");
        // Lock the buffers for accessing values
        std::unique_lock<std::mutex> lockImuBuffer(buffers.getMtxImuBuffer());
        std::map<double, std::shared_ptr<ImuData>> &imuBuffer = buffers.getImuBuffer();
        std::optional<double> tKeyframeRef = std::nullopt;
        if (!imuBuffer.empty())
        {
            const double tLastImu = imuBuffer.rbegin()->first;
            std::lock_guard<std::mutex> lockLidarBuffer(buffers.getMtxLidarBuffer());
            std::map<double, std::shared_ptr<LidarData>> &lidarBuffer = buffers.getLidarBuffer();
            // find the newest LiDAR scan that is fully covered by IMU scans
            for (auto itLidar = lidarBuffer.rbegin(); itLidar != lidarBuffer.rend(); itLidar++)
            {
                auto const [tScan, scan] = *itLidar;
                const double tSweepEnd = scanEndTime(tScan, *scan);
                if (tSweepEnd <= tLastImu)
                {
                    tKeyframeRef = imuBuffer.lower_bound(tSweepEnd)->first;
                    break;
                }
            }
        }
        else
            return std::nullopt;

        std::map<double, std::shared_ptr<gtsam::NavState>> &preintegrationBuffer = buffers.getPreintegrationBuffer();
        // RAII lock, exits with function scope
        std::lock_guard<std::mutex> lockPreintegrationBuffer(buffers.getMtxPreintegrationBuffer());
        // Perform preintegration up to and including the keyframe reference time,
        // later IMU samples stay in the buffer for the next call
        if (tKeyframeRef.has_value())
        {
            for (auto imuIt = imuBuffer.begin(); imuIt != imuBuffer.upper_bound(*tKeyframeRef); ++imuIt)
            {
                const auto [timestamp, u] = *imuIt;
                const double dt =
                    imuIt == imuBuffer.begin() ? timestamp - states.tLastImu_ : timestamp - std::prev(imuIt)->first;
                // Integrate measurement
                preintegrator_.integrateMeasurement(u->acceleration, u->angular_velocity, dt);
                // raw samples: a constant bias does not change the std
                zeroVelocitySamples_.push_back({timestamp, u->acceleration, u->angular_velocity});
                const gtsam::NavState w_X_propagated =
                    preintegrator_.predict(states.getPreintegrationRefState(), states.getCurrentBias());
                preintegrationBuffer.insert({timestamp, std::make_shared<gtsam::NavState>(w_X_propagated)});
            }
        }
        // Save last imu timestamp and clear the buffer
        if (tKeyframeRef.has_value())
        {
            // inform the system about the last processed IMU-time
            states.setLastImuTime(*tKeyframeRef);
            // keep the zero-velocity window and the current keyframe interval (for the pose test)
            const double tKeep = std::min(*tKeyframeRef - config.imu_frontend.zero_velocity_update.window_duration,
                                          tPreintegrationStart_);
            while (!zeroVelocitySamples_.empty() && zeroVelocitySamples_.front().t < tKeep)
            {
                tSamplesComplete_ = zeroVelocitySamples_.front().t;
                zeroVelocitySamples_.pop_front();
            }
            // clear processed IMU data from the buffer
            imuBuffer.erase(imuBuffer.begin(), imuBuffer.upper_bound(*tKeyframeRef));
        }
        else
            return std::nullopt;
        lockImuBuffer.unlock();
        const gtsam::NavState w_X_propagated =
            preintegrator_.predict(states.getPreintegrationRefState(), states.getCurrentBias());
        preintegrationBuffer.insert({states.tLastImu_, std::make_shared<gtsam::NavState>(w_X_propagated)});
        return w_X_propagated;
    }

    void ImuFrontend::resetPreintegrator(const States &states, Buffers &buffers)
    {
        states.setPreintegrationRefState(states.getCurrentState());
        preintegrator_.resetIntegrationAndSetBias(states.getCurrentBias());
        tPreintegrationStart_ = states.tLastImu_;
        // predictions in the buffer are from the previous reference state, replace them with the new one
        std::lock_guard<std::mutex> lockPreintegrationBuffer(buffers.getMtxPreintegrationBuffer());
        std::map<double, std::shared_ptr<gtsam::NavState>> &preintegrationBuffer = buffers.getPreintegrationBuffer();
        preintegrationBuffer.clear();
        preintegrationBuffer.insert(
            {states.tLastImu_, std::make_shared<gtsam::NavState>(states.getPreintegrationRefState())});
    }

    bool ImuFrontend::isWindowStatic(double tWindowStart, const ZeroVelocityUpdateConfig &config,
                                     const char *label) const
    {
        if (zeroVelocitySamples_.size() < 2)
        {
            LOG(DEBUG,
                "zero-velocity test (" << label << "): " << zeroVelocitySamples_.size() << " samples, static: 0");
            return false;
        }
        const double tEnd = zeroVelocitySamples_.back().t;
        // the window (tWindowStart, tEnd] needs all samples after its start, a check on the oldest sample time
        // with a tolerance of one IMU period fails on timestamp jitter
        const bool isCovered = tWindowStart >= tSamplesComplete_;
        // first sample in (tWindowStart, tEnd]
        const auto itStart = std::partition_point(zeroVelocitySamples_.begin(), zeroVelocitySamples_.end(),
                                                  [tWindowStart](const ImuSample &s) { return s.t <= tWindowStart; });
        const auto n = std::distance(itStart, zeroVelocitySamples_.end());
        Eigen::Vector3d accStd = Eigen::Vector3d::Zero(), gyroStd = Eigen::Vector3d::Zero();
        if (n >= 2)
        {
            // two-pass: mean first, then the squared deviations (no precision loss on the gravity axis)
            Eigen::Vector3d accMean = Eigen::Vector3d::Zero(), gyroMean = Eigen::Vector3d::Zero();
            for (auto it = itStart; it != zeroVelocitySamples_.end(); ++it)
            {
                accMean += it->acc;
                gyroMean += it->gyro;
            }
            accMean /= static_cast<double>(n);
            gyroMean /= static_cast<double>(n);
            for (auto it = itStart; it != zeroVelocitySamples_.end(); ++it)
            {
                accStd += (it->acc - accMean).cwiseAbs2();
                gyroStd += (it->gyro - gyroMean).cwiseAbs2();
            }
            accStd = (accStd / static_cast<double>(n - 1)).cwiseSqrt();
            gyroStd = (gyroStd / static_cast<double>(n - 1)).cwiseSqrt();
        }
        const bool isStatic = isCovered && n >= 2 && (gyroStd.array() < config.gyro_std_threshold).all() &&
                              accStd.head<2>().maxCoeff() < config.acc_std_threshold;
        LOG(DEBUG, "zero-velocity test (" << label << "): window " << std::fixed << tWindowStart << " to " << tEnd
                                          << std::defaultfloat << " (" << tEnd - tWindowStart << " s), " << n
                                          << " samples, covered: " << isCovered << ", gyro std " << gyroStd.transpose()
                                          << " acc std " << accStd.transpose() << ", static: " << isStatic);
        return isStatic;
    }

    ImuFrontend::ZeroVelocityTest ImuFrontend::detectZeroVelocity(const ZeroVelocityUpdateConfig &config) const
    {
        ZeroVelocityTest result;
        if (zeroVelocitySamples_.empty())
        {
            LOG(DEBUG, "zero-velocity test (velocity): no samples, static: 0");
            return result;
        }
        const double tWindowStart = zeroVelocitySamples_.back().t - config.window_duration;
        result.velocity = isWindowStatic(tWindowStart, config, "velocity");
        // the identity pose factor needs a rest over the full keyframe interval
        if (config.constrain_pose && result.velocity)
            result.pose = isWindowStatic(std::min(tWindowStart, tPreintegrationStart_), config, "pose");
        return result;
    }

    gtsam::NonlinearFactorGraph ImuFrontend::createZeroVelocityFactors(const uint32_t &idxPrevKeyframe,
                                                                       const uint32_t &idxCurrKeyframe,
                                                                       bool addPoseFactor) const
    {
        gtsam::NonlinearFactorGraph graph;
        // same as PA-LVIO (ZERO_VELOCITY_STD)
        const auto velocityNoise = gtsam::noiseModel::Isotropic::Sigma(3, 0.03);
        graph.addPrior<gtsam::Vector3>(V(idxCurrKeyframe), gtsam::Vector3::Zero(), velocityNoise);
        if (addPoseFactor)
        {
            // same as Kimera-VIO (no_motion_rotation_precision 1e4, no_motion_position_precision 1e3)
            // sigma order is [rotation, translation]
            gtsam::Vector6 sigmas;
            sigmas << gtsam::Vector3::Constant(0.01), gtsam::Vector3::Constant(1.0 / std::sqrt(1000.0));
            graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(idxPrevKeyframe), X(idxCurrKeyframe),
                                                                     gtsam::Pose3::Identity(),
                                                                     gtsam::noiseModel::Diagonal::Sigmas(sigmas));
        }
        return graph;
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

        // Pose of the LiDAR in world frame at the predicted keyframe state.
        const gtsam::Pose3 w_T_kf = states.lastKeyframePose();
        // Undistort between individual scans
        // with last_scan_only, the older scans never reach a keyframe cloud: process only the newest one
        const bool lastScanOnly = config.lidar_frontend.last_scan_only;
        const auto itUndistortStart = lastScanOnly ? std::prev(lidarBuffer.end()) : lidarBuffer.begin();
        auto it = itUndistortStart;
        for (size_t i = 0; i < lidarBuffer.size(); ++i) // in theory "while(true)" but it should be bounded!
        {
            const auto [tScan, scan] = *it;
            // When the sweep is over - if the LiDAR does not provide scan point times, sweep end coincides with start
            const double tSweepEnd = scanEndTime(tScan, *scan);
            // find whether this scan can be undistorted (all IMU measurements present)
            // and skip scans that cannot be preintegrated
            if (states.tLastImu_ < tSweepEnd)
            {
                if (lastScanOnly && it == lidarBuffer.begin())
                    break;
                lastScanOnly ? it-- : it++;
                continue;
            }
            // find pose of the scan according to preintegration
            // NOTE: this is the state at the first IMU sample at or after the sweep end,
            // for the newest processed scan this is the keyframe reference time
            auto const &[_, preintegrationAtSweepEnd] = *preintegrationBuffer.lower_bound(tSweepEnd);
            const gtsam::NavState w_X_scan =
                NavStateCompose(*preintegrationAtSweepEnd, states.getImuToLidarExtrinsic());

            // undistort scan into the frame at the sweep end, if enabled and the LiDAR provides point times
            if (config.lidar_frontend.undistort && !scan->offset_times.empty())
                for (std::size_t i = 0; i < scan->points.size(); ++i)
                {
                    const Eigen::Vector3d pt = scan->points[i];
                    const double tPoint = tScan + scan->offset_times[i];
                    const gtsam::NavState w_X_point = NavStateCompose(
                        *(preintegrationBuffer.lower_bound(tPoint))->second, states.getImuToLidarExtrinsic());
                    const gtsam::Pose3 scan_T_pt{w_X_scan.pose().between(w_X_point.pose())};
                    // Undistort point with inverse to correct motion distortion
                    const Eigen::Vector3d ptUndistorted = scan_T_pt.transformFrom(pt);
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
            // erase processed preintegration scans younger than the sweep end
            auto const itPreintegrationAtSweepEnd = preintegrationBuffer.upper_bound(tSweepEnd);
            if (itPreintegrationAtSweepEnd != preintegrationBuffer.end())
                preintegrationBuffer.erase(preintegrationBuffer.begin(), itPreintegrationAtSweepEnd);
            // erase the processed lidar data from the buffer,
            // keeps unprocessed scans for future calls to MappingSystem::update,
            // when IMU data is present
            if (lastScanOnly) // erase everything before latest scan that could be processed
            {
                lidarBuffer.erase(lidarBuffer.begin(), std::next(it));
                break;
            }
            else // when processing all scans, erase just in processing order
                it = lidarBuffer.erase(it);
        }
        // the newest processed scan is undistorted into the frame at the keyframe reference time,
        // which preintegrateIMU stores as the last IMU time
        states.setLastScanTime(states.tLastImu_);
    }
} // namespace mapping
