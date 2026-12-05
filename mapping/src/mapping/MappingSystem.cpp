/// @file
/// @ingroup system
#include <algorithm>
#include <gtsam/linear/NoiseModel.h>
#include <mapping/MappingSystem.hpp>
#include <mapping/helpers.hpp>
#include <mapping/logging.hpp>
#include <mapping/benchmarking/telemetry_macros.hpp>

#include <gtsam/slam/PriorFactor.h>

#include <csignal>
#include <iostream>
#include <optional>
#include <utility>
#include <vector>

SETUP_LOGS(DEBUG, "MappingSystem");

namespace mapping
{
    // [m], voxel size of the odometry-only global map that is published when bundle adjustment is disabled
    constexpr double GLOBAL_MAP_VOXEL_SIZE = 0.05;

    MappingSystem::MappingSystem() : MappingSystem(MappingConfig()) {}

    MappingSystem::MappingSystem(const MappingConfig &config) { setConfig(config); }

    void MappingSystem::setConfig(const MappingConfig &config)
    {
        config_ = config;
        // tear down a previously configured BA (if any) before creating a new one,
        // the scan-to-map frontend holds a raw pointer to it, the BA destructor stops and joins its worker thread
        scanToMapFrontend_ = ScanToMapFrontend{};
        bundleAdjustment_.reset();
        if (config_.bundle_adjustment.enabled)
        {
            bundleAdjustment_ = std::make_unique<BundleAdjustment>(config_, states_);
            bundleAdjustment_->startOptimizationWorker();
            scanToMapFrontend_ = ScanToMapFrontend{*bundleAdjustment_, config_};
        }
        else
            LOG(DEBUG, "bundle adjustment disabled, scan-to-map registration is skipped");
        // marginalized submaps are consumed by BA, or by the global map accumulator when BA is disabled
        globalMap_ = config_.bundle_adjustment.enabled ? nullptr : std::make_shared<open3d::geometry::PointCloud>();
        states_.setCollectMarginalizedSubmaps(true);
        imu_T_lidar_ = config_.extrinsics.imu_T_lidar.toPose3();
        states_.setImuToLidarExtrinsic(imu_T_lidar_);
        states_.setImuToCameraExtrinsic(config_.extrinsics.imu_T_camera.toPose3());
        states_.setTemporalOffset(config_.extrinsics.imu_t_lidar);
        smoother_.reset(config_);
        featureManager_.setLidarKernel(config_.backend.lidar_kernel);
        featureManager_.setCalibrationKeys(
            config_.extrinsics.temporal_calibration_enabled ? boost::optional<gtsam::Key>(T(0)) : boost::none,
            config_.extrinsics.extrinsic_calibration_enabled ? boost::optional<gtsam::Key>(E(0)) : boost::none);
        cameraFrontend_.setColorSpace(config_.camera_frontend.color_space == "RGB" ? CameraColorSpace::RGB
                                                                                   : CameraColorSpace::BGR);
        const auto &intr = config_.intrinsics.camera;
        cameraFrontend_.setCalibration(
            intr.model == "PinholeRadTan" ? CameraCalibrationType::PinholeRadTan
                                          : CameraCalibrationType::PInholeEquidistant,
            static_cast<float>(intr.pinhole_parameters.fx), static_cast<float>(intr.pinhole_parameters.fy),
            static_cast<float>(intr.pinhole_parameters.cx), static_cast<float>(intr.pinhole_parameters.cy),
            std::vector<float>(intr.distortion_coefficients.begin(), intr.distortion_coefficients.end()));
        adaptiveVoxelizer_.reset(config.lidar_frontend.voxel_size);
        states_.setVoxelSize(config.lidar_frontend.voxel_size);
    }

    void MappingSystem::feedImu(const std::shared_ptr<ImuData> &imu_data, double timestamp)
    {
        buffers_.feedImu(imu_data, timestamp);
    }

    void MappingSystem::feedLidar(const std::shared_ptr<LidarData> &lidar_data, double timestamp)
    {
        buffers_.feedLidar(lidar_data, timestamp);
    }

    void MappingSystem::feedCamera(const std::shared_ptr<CameraData> &camera_data, double timestamp)
    {
        buffers_.feedCamera(camera_data, timestamp);
    }

    void MappingSystem::update()
    {
        switch (states_.getLifecycleState())
        {
        case SystemState::Initializing:
        {
            const double maxBufferTime = buffers_.getLidarBuffer().rbegin()->first;
            if (maxBufferTime >= config_.backend.init_time_window)
            {
                initializeSystem();
                LOG(INFO, "Initialization complete. Switching to tracking state.");
                states_.setLifecycleState(SystemState::Tracking);
            }
            break;
        }
        case SystemState::Tracking:
        {
            track();
            break;
        }
        case SystemState::Recovery:
        {
            recoverState();
            states_.setLifecycleState(SystemState::Tracking);
            break;
        }
        }
    }

    void MappingSystem::initializeSystem()
    {
        std::lock_guard<std::mutex> lockImuBuffer(buffers_.getMtxImuBuffer());
        std::lock_guard<std::mutex> lockLidarBuffer(buffers_.getMtxLidarBuffer());

        std::map<double, std::shared_ptr<ImuData>> &imuBuffer = buffers_.getImuBuffer();
        std::map<double, std::shared_ptr<LidarData>> &lidarBuffer = buffers_.getLidarBuffer();

        const double tInit = lidarBuffer.rbegin()->first;
        // upper bound key for all imu samples up to and including tInit
        auto imuBufferEndIt = imuBuffer.upper_bound(tInit);
        auto lidarBufferEndIt = lidarBuffer.upper_bound(tInit);

        // compute mean accelerometer reading for gravity alignment
        const double numImuSamples = static_cast<double>(std::distance(imuBuffer.begin(), imuBufferEndIt));
        Eigen::Vector3d accMean = Eigen::Vector3d::Zero();
        for (auto it = imuBuffer.begin(); it != imuBufferEndIt; ++it)
            accMean += it->second->acceleration;
        accMean /= numImuSamples;
        LOG(DEBUG, "Mean accelerometer measurement during initialization: " << accMean.transpose());

        /* Build gravity-aligned global reference frame (only roll & pitch are observable).
         * The z-axis is aligned with gravity, x and y are obtained by orthogonal projection.
         */
        Eigen::Vector3d zAxis = accMean.normalized();
        Eigen::Vector3d xAxis =
            ((Eigen::Matrix3d::Identity() - zAxis * zAxis.transpose()) * Eigen::Vector3d::UnitX()).normalized();
        Eigen::Vector3d yAxis = zAxis.cross(xAxis);

        Eigen::Matrix3d w_R_i0;
        w_R_i0.col(0) = xAxis;
        w_R_i0.col(1) = yAxis;
        w_R_i0.col(2) = zAxis;
        w_R_i0.transposeInPlace();

        // create initial submap from all buffered lidar scans
        open3d::geometry::PointCloud newSubmap;
        for (auto it = lidarBuffer.begin(); it != lidarBufferEndIt; ++it)
        {
            open3d::geometry::PointCloud pcdScan =
                Scan2PCD(it->second, config_.point_filter.min_distance, config_.point_filter.max_distance);
            std::shared_ptr<open3d::geometry::PointCloud> ptrPcdScan = pcdScan.VoxelDownSample(states_.getVoxelSize());
            newSubmap += *ptrPcdScan;
        }
        std::shared_ptr<open3d::geometry::PointCloud> ptrNewSubmapVoxelized =
            newSubmap.VoxelDownSample(states_.getVoxelSize());

        gtsam::Pose3 w_T_i0{gtsam::Rot3(w_R_i0), gtsam::Point3(0, 0, 0)};
        // modifies states_: stores keyframe submap, pose, timestamp, increments keyframe counter
        const uint32_t idxNewKF = states_.createKeyframeSubmap(w_T_i0, 0.0, ptrNewSubmapVoxelized);
        // modifies featureManager_: creates premature clusters for each point in the keyframe
        featureManager_.createNewClusters(states_, idxNewKF, /*voxelSize=*/0);
        lidarBuffer.clear();

        // compute gyroscope bias estimate and sensor noise variances from static period
        Eigen::Vector3d gyroBiasMean = Eigen::Vector3d::Zero();
        for (auto it = imuBuffer.begin(); it != imuBufferEndIt; ++it)
            gyroBiasMean += it->second->angular_velocity;
        gyroBiasMean /= numImuSamples;

        // per-axis sample variance of the discrete measurements [(m/s^2)^2], [(rad/s)^2]
        Eigen::Vector3d accVariance = Eigen::Vector3d::Zero(), gyroVariance = Eigen::Vector3d::Zero();
        for (auto it = imuBuffer.begin(); it != imuBufferEndIt; ++it)
        {
            accVariance += (it->second->acceleration - accMean).cwiseAbs2();
            gyroVariance += (it->second->angular_velocity - gyroBiasMean).cwiseAbs2();
        }
        accVariance /= (numImuSamples - 1.0);
        gyroVariance /= (numImuSamples - 1.0);

        /* GTSAM expects continuous-time white noise densities and divides them by dt during preintegration.
         * For a sample period dt, the discrete variance relates to the density as sigma_c^2 = sigma_d^2 * dt.
         * Use the median period of the init window, so single gaps or bursts in the timestamps have no effect.
         */
        std::vector<double> samplePeriods;
        samplePeriods.reserve(static_cast<std::size_t>(numImuSamples));
        for (auto it = std::next(imuBuffer.begin()); it != imuBufferEndIt; ++it)
            samplePeriods.push_back(it->first - std::prev(it)->first);
        if (samplePeriods.empty())
            throw std::runtime_error("::: [ERROR] Static initialization needs at least two IMU samples. :::");
        const auto medianIt = samplePeriods.begin() + samplePeriods.size() / 2;
        std::nth_element(samplePeriods.begin(), medianIt, samplePeriods.end());
        const double imuSamplePeriod = *medianIt;
        const Eigen::Vector3d accDensityStatic = accVariance * imuSamplePeriod,
                              gyroDensityStatic = gyroVariance * imuSamplePeriod;
        /* At rest, the measurements have no vibration and come after the sensor's internal low-pass filter,
         * so the static density can be lower than the real one. The configured floor (datasheet) bounds it.
         */
        const Eigen::Vector3d &accDensityFloor = config_.imu_frontend.accelerometer_noise_density_floor,
                              &gyroDensityFloor = config_.imu_frontend.gyroscope_noise_density_floor;
        const Eigen::Vector3d accDensity = accDensityStatic.cwiseMax(accDensityFloor),
                              gyroDensity = gyroDensityStatic.cwiseMax(gyroDensityFloor);
        LOG(INFO, "static init: IMU sample period (median) = " << imuSamplePeriod << " s (" << 1.0 / imuSamplePeriod
                                                               << " Hz)");
        LOG(INFO, "static init: acc noise density [(m/s^2)^2/Hz] static = "
                      << accDensityStatic.transpose() << ", floor = " << accDensityFloor.transpose()
                      << ", used = " << accDensity.transpose());
        LOG(INFO, "static init: gyro noise density [(rad/s)^2/Hz] static = "
                      << gyroDensityStatic.transpose() << ", floor = " << gyroDensityFloor.transpose()
                      << ", used = " << gyroDensity.transpose());

        /* At rest, the accelerometer measures only gravity, so any difference between the measured and the
         * assumed gravity magnitude is accelerometer bias. Only the part along gravity is observable here,
         * the remaining (horizontal) part is absorbed into the initial roll & pitch.
         * Without this, a magnitude error (e.g. |a| = 9.66 on the HILTI 2022 IMU) is integrated as a
         * constant vertical acceleration and the trajectory drifts up or down.
         */
        const double gravityMagnitude = imuFrontend_.getGravityMagnitude();
        const Eigen::Vector3d accBiasMean = accMean - gravityMagnitude * accMean.normalized();
        LOG(INFO, "static init: |acc| = " << accMean.norm() << " m/s^2, assumed gravity = " << gravityMagnitude
                                          << " m/s^2, initial accelerometer bias = " << accBiasMean.transpose());
        gtsam::imuBias::ConstantBias priorImuBias{accBiasMean, gyroBiasMean};
        // modifies imuFrontend_: calibrates preintegrator noise and resets with computed bias
        imuFrontend_.initializeFromStatic(accDensity, gyroDensity, priorImuBias);
        states_.setCurrentBias(priorImuBias);
        gtsam::NavState x0{w_T_i0, gtsam::Vector3::Zero()};
        // build prior factors for the first keyframe
        gtsam::NonlinearFactorGraph priors = constructSystemPriors(idxNewKF, x0, priorImuBias);
        smoother_.setPriors(idxNewKF, priors, x0, priorImuBias);
        smoother_.setCalibrationPriors(config_, imu_T_lidar_);
        // set initial navigation state
        states_.setCurrentState(x0);
        states_.setPreintegrationRefState(x0);

        // store last processed IMU timestamp and clear buffer
        states_.setLastImuTime(std::prev(imuBufferEndIt)->first);
        imuBuffer.clear();
    }

    void MappingSystem::track()
    {
        /* Preintegrate all buffered IMU measurements and propagate the navigation state.
         * Modifies imuFrontend_ (preintegrator), buffers_ (clears IMU buffer),
         * and states_ (updates tLastImu_).
         */
        gtsam::NavState w_X_propagated = imuFrontend_.preintegrateIMU(states_, buffers_);

        // check if motion since last keyframe exceeds thresholds
        // use IMU poses on both sides so the extrinsic rotation does not bias the angle diff
        const gtsam::Pose3 &lastKfImuPose = *states_.getKeyframeImuPoses().rbegin()->second;
        const double positionDiff = (w_X_propagated.pose().translation() - lastKfImuPose.translation()).norm(),
                     angleDiff =
                         (lastKfImuPose.rotation().between(w_X_propagated.pose().rotation())).axisAngle().second;
        states_.setCurrentState(w_X_propagated);

        // temporal synchronization between LiDAR scans and camera images
        // IMPORTANT: syncing uses the raw LiDAR buffer & must happen before undistort,
        // undistort does not clear the scan buffer, since it is needed for LiDAR-cam syncing
        cameraFrontend_.syncCameraToLiDAR(states_, buffers_, config_);
        /* Undistort all scans using constant-velocity motion model and buffer them.
         * Modifies buffers_ (fills scan buffer, clears lidar buffer)
         * and states_ (updates tLastScan_).
         */
        imuFrontend_.undistortScans(states_, buffers_, config_);

        const std::size_t scansSinceLastKeyframe = buffers_.numScansSinceLastKeyframe();
        if (positionDiff < config_.lidar_frontend.keyframe.thresh_distance &&
            angleDiff < config_.lidar_frontend.keyframe.thresh_angle &&
            scansSinceLastKeyframe < config_.lidar_frontend.keyframe.thresh_elapsed_scans)
            return;

        LOG_MULTI_STAMPED(
            DEBUG, states_.tLastScan_, "keyframe selection triggered",
            STREAM("position diff: " << positionDiff << " (thresh " << config_.lidar_frontend.keyframe.thresh_distance
                                     << ")"),
            STREAM("angle diff: " << angleDiff << " (thresh " << config_.lidar_frontend.keyframe.thresh_angle << ")"),
            STREAM("scans elapsed: " << scansSinceLastKeyframe << " (thresh "
                                     << config_.lidar_frontend.keyframe.thresh_elapsed_scans << ")"));
        // merge all buffered scans into a voxelized submap (scan buffer is NOT cleared yet)
        std::shared_ptr<open3d::geometry::PointCloud> ptrNewSubmapVoxelized =
            lidarFrontend_.accumulateUndistortedScans(states_, buffers_, config_);
        // colorize submap using the last synced image in the scan window (scan buffer still populated)
        if (config_.camera_frontend.colorize_scans)
            cameraFrontend_.colorizeSubmapInPlace(states_, buffers_, ptrNewSubmapVoxelized);
        // NOTE: undistorted-scan buffer needs to be cleared manually since it is required for accumulating & coloring
        buffers_.getScanBuffer().clear();

        // snapshot the scan in LiDAR body frame before createKeyframeSubmap transforms it to world frame in-place
        // for registerScanToMap we need the pointcloud to be in the LiDAR frame (only used with BA enabled)
        const auto ptrScanBodyFrame =
            bundleAdjustment_ ? std::make_shared<open3d::geometry::PointCloud>(*ptrNewSubmapVoxelized) : nullptr;

        // modifies states_: stores new keyframe submap, pose, timestamp, increments counter
        const uint32_t idxKeyframe =
            states_.createKeyframeSubmap(states_.getCurrentState().pose(), states_.tLastScan_, ptrNewSubmapVoxelized);
        LOG_STAMPED(INFO, states_.tLastScan_, "identified keyframe, creating submap [" << idxKeyframe << "]");
        BENCH_KEYFRAME_PROBE(idxKeyframe); // benchmark build only: records this keyframe's telemetry on scope exit

        // update the adaptive voxel size controller after the warmup period has expired
        if (idxKeyframe > 5)
            states_.setVoxelSize(adaptiveVoxelizer_.update(idxKeyframe, states_, config_));

        /* Marginalize keyframes outside the sliding window BEFORE tracking,
         * so that the smoother update won't reference dissociated variables.
         * Modifies featureManager_ (creates marginalization factors, removes associations)
         * and states_ (removes marginalized keyframes, optionally archives submaps).
         */
        marginalizeKeyframesOutsideSlidingWindow(idxKeyframe);

        // drain newly marginalized submaps into the BA pipeline
        // NOTE: always drain (empty when collection is disabled) so nothing piles up without BA
        auto newlyMarginalized = states_.getMarginalizedSubmaps();
        if (bundleAdjustment_)
            for (auto &[kfIdx, poseAndCloud] : newlyMarginalized)
                bundleAdjustment_->accumulateSubmap(kfIdx, poseAndCloud.first, poseAndCloud.second);
        else if (globalMap_ && !newlyMarginalized.empty())
        {
            // marginalized clouds are already in world frame (BA undoes the pose to get the body frame)
            for (auto &[kfIdx, poseAndCloud] : newlyMarginalized)
                *globalMap_ += *poseAndCloud.second;
            globalMap_ = globalMap_->VoxelDownSample(GLOBAL_MAP_VOXEL_SIZE);
        }

        // modifies featureManager_: updates cluster states, parameters and point associations via KNN tracking
        const bool isTracking =
            lidarFrontend_.trackScanPointsToClusters(idxKeyframe, states_, featureManager_, config_);

        if (!isTracking)
        {
            LOG_STAMPED(ERROR, states_.tLastScan_, "lost tracking at keyframe " << idxKeyframe);
            states_.setLifecycleState(SystemState::Recovery);
            return;
        }

        /* Build factors and optimize. The feature manager accumulates marginalization factors
         * from the prior marginalization step and combines them with newly created/updated
         * tracking factors. std::exchange is used internally to clear the factor buffers.
         */
        // modifies featureManager_: creates/updates/removes LiDAR factors, clears internal factor buffers
        auto [featureFactors, factorsToRemove] =
            featureManager_.createAndUpdateFactors(states_, smoother_.getFactors());

        // guard pruning to avoid premature removal before sliding window fills up.
        // NOTE: must run after createAndUpdateFactors, which queues the factor removal of Pruned clusters.
        if (idxKeyframe >= static_cast<uint32_t>(config_.backend.sliding_window_size))
            // modifies featureManager_: erases clusters marked as Pruned
            featureManager_.pruneClusters(idxKeyframe);

        // --- build constraints from scan to map registration ---
        const std::optional<ScanToMapStamped> regOut =
            bundleAdjustment_ ? scanToMapFrontend_.registerScanToMap(
                                    *ptrScanBodyFrame, states_.getCurrentState().pose(), states_, states_.tLastScan_)
                              : std::nullopt;
        // TODO: move this to a scan-to-map constraint builder fuction
        if (regOut.has_value()) // add unary registration prior if it has a value
        {
            const auto noiseModel = gtsam::noiseModel::Gaussian::Information(regOut->info);
            gtsam::NoiseModelFactor::shared_ptr unaryPrior{
                boost::make_shared<gtsam::PriorFactor<gtsam::Pose3>>(X(idxKeyframe), regOut->pose, noiseModel)};
            featureFactors.add(unaryPrior);
            /*
            if (states_.lastKeyframeScanToMapStamped_.has_value())
            {
                const gtsam::Pose3 scanToMapBetween{states_.lastKeyframeScanToMapStamped_->pose.between(regOut->pose)};
                const double deltaT = regOut->timestamp - states_.lastKeyframeScanToMapStamped_->timestamp;
                // IMU velocity in world frame
                auto const world_velocity_imu = scanToMapBetween.translation() / deltaT;
                // covariances used to constrain the velocity between the two factors
                const Eigen::Matrix6d cov{regOut->info.inverse()},
                    covLast{states_.lastKeyframeScanToMapStamped_->info.inverse()}, covBetween{cov - covLast},
                    covVel{std::pow(deltaT, 2.0) * (covBetween)};
                const gtsam::BetweenFactor<gtsam::Pose3> scanToMapBetweenPose{
                    X(idxKeyframe - 1), X(idxKeyframe), scanToMapBetween,
                    gtsam::noiseModel::Gaussian::Covariance(covBetween)};
                const gtsam::BetweenFactor<gtsam::Vector3> scanToMapBetweenVelocity{
                    V(idxKeyframe - 1), V(idxKeyframe), world_velocity_imu,
                    gtsam::noiseModel::Gaussian::Covariance(covVel)};
                featureFactors.add(scanToMapBetweenPose);
                featureFactors.add(scanToMapBetweenVelocity);
            };
            */
            states_.lastKeyframeScanToMapStamped_ = regOut;
        }
        else
        {
            states_.lastKeyframeScanToMapStamped_ = std::nullopt;
        }

        gtsam::CombinedImuFactor imuFactor = imuFrontend_.createPreintegrationFactor(idxKeyframe - 1, idxKeyframe);

        /* Run iSAM2 update, extract state estimate, and update all keyframe submap poses.
         * Modifies states_: smootherEstimate, currentState, currentBias,
         * preintegrationRefState, and all keyframe submap pointclouds.
         */
        smoother_.updateAndOptimizeGraph(idxKeyframe, states_, featureManager_, config_, imuFactor, featureFactors,
                                         factorsToRemove);

#ifdef ENABLE_DBG_CMP
        featureManager_.summarizeFactors(smoother_.getFactors());
        // log sigma/thickness distribution to inspect noise-model dynamic range
        featureManager_.summarizeClusters();
#endif

        LOG_STAMPED(DEBUG, states_.tLastScan_, "current IMU bias:" << states_.getCurrentBias().vector().transpose());

        // modifies imuFrontend_: resets preintegrator with updated bias from smoother estimate
        imuFrontend_.resetPreintegrator(states_);

        // insert new clusters from a keyframe htat has been optimized in multiple passes,
        // as the feature positions from those are usually more mature than using e.g. the most recent KF
        if (idxKeyframe > config_.lidar_frontend.clustering.insert_lag)
            featureManager_.createNewClusters(states_, idxKeyframe - config_.lidar_frontend.clustering.insert_lag,
                                              config_.lidar_frontend.clustering.sampling_voxel_size);
    }

    void MappingSystem::recoverState()
    {
        const uint32_t idxKfRecovery = states_.getLatestKeyframeIdx();

        // transform latest keyframe submap from world frame to LiDAR body frame for registration
        const gtsam::Pose3 world_T_lidar = states_.getCurrentState().pose().compose(imu_T_lidar_);
        auto pcdRecovery =
            std::make_shared<open3d::geometry::PointCloud>(*states_.getKeyframeSubmaps().at(idxKfRecovery));
        pcdRecovery->Transform(world_T_lidar.inverse().matrix());

        gtsam::NavState w_X_recovery;
        // scan-to-map recovery needs the BA global map, without BA go straight to the extrapolation fallback
        const std::optional<gtsam::NavState> recoveredState =
            bundleAdjustment_
                ? scanToMapFrontend_.estimateRecoveryState(*pcdRecovery, states_.getCurrentState(), states_)
                : std::nullopt;

        if (recoveredState)
        {
            w_X_recovery = *recoveredState;
        }
        else
        {
            if (bundleAdjustment_)
                LOG(ERROR, "scan-to-map recovery failed, falling back to constant-velocity extrapolation");
            else
                LOG(WARN, "bundle adjustment disabled, recovering with constant-velocity extrapolation");
            const auto &imuPoses = states_.getKeyframeImuPoses();
            const auto &timestamps = states_.getKeyframeTimestamps();
            auto itLatest = imuPoses.rbegin();
            auto itPrev = std::next(itLatest);
            const gtsam::Pose3 &w_T_iLatest = *itLatest->second, &w_T_iPrev = *itPrev->second;
            const double dtInterp = timestamps.at(itLatest->first) - timestamps.at(itPrev->first),
                         dtExtrap = states_.tLastScan_ - timestamps.at(itLatest->first);
            // forward twist: from the older to the more recent keyframe
            const gtsam::Vector6 twist = gtsam::Pose3::Logmap(w_T_iPrev.between(w_T_iLatest)) / dtInterp;
            const gtsam::Pose3 w_T_iRecovery = w_T_iLatest.compose(gtsam::Pose3::Expmap(twist * dtExtrap));
            w_X_recovery = gtsam::NavState{w_T_iRecovery, states_.getCurrentState().v()};
        }

        // reset all components
        featureManager_.reset();
        featureManager_.setCalibrationKeys(
            config_.extrinsics.temporal_calibration_enabled ? boost::optional<gtsam::Key>(T(0)) : boost::none,
            config_.extrinsics.extrinsic_calibration_enabled ? boost::optional<gtsam::Key>(E(0)) : boost::none);
        states_.reset(w_X_recovery);
        buffers_.reset();

        // rebuild smoother with new graph anchored at recovery keyframe
        smoother_.reset(config_);
        gtsam::imuBias::ConstantBias bPrior = states_.getCurrentBias();
        gtsam::NonlinearFactorGraph priors = constructSystemPriors(idxKfRecovery, w_X_recovery, bPrior);
        smoother_.setPriors(idxKfRecovery, priors, w_X_recovery, bPrior);
        smoother_.setCalibrationPriors(config_, states_.getImuToLidarExtrinsic());

        // reset preintegrator with current bias estimate
        imuFrontend_.resetPreintegrator(states_);
        // bootstrap new clusters from recovery keyframe submap
        // NOTE: voxelSize=0 uses all keyframe points (good for initialization)
        featureManager_.createNewClusters(states_, idxKfRecovery, /*voxelSize=*/0);
        // reset adaptive voxel size controller
        adaptiveVoxelizer_.reset(states_.getVoxelSize());
    }

    void MappingSystem::marginalizeKeyframesOutsideSlidingWindow(const uint32_t &idxKeyframe)
    {
        if (idxKeyframe <= static_cast<uint32_t>(config_.backend.sliding_window_size))
            return;

        const uint32_t idxUpperbound = idxKeyframe - static_cast<uint32_t>(config_.backend.sliding_window_size);
        uint32_t idxMarginalize = states_.getKeyframeSubmaps().begin()->first;
        while (idxMarginalize < idxUpperbound)
        {
            if (states_.getKeyframeSubmaps().find(idxMarginalize) != states_.getKeyframeSubmaps().end())
            {
                gtsam::Values markovBlanket = states_.getMarkovBlanketForKeyframe(idxMarginalize, idxKeyframe);
                LOG_STAMPED(INFO, states_.tLastScan_,
                            "marginalizing keyframe " << idxMarginalize << ", outside of sliding window");
                // modifies featureManager_: creates marginalization factors, removes point associations, updates
                // cluster states
                featureManager_.removeKeyframeFromClusters(idxMarginalize, markovBlanket, smoother_.getFactors());
                // modifies states_: removes keyframe data, optionally archives submap
                states_.removeKeyframe(idxMarginalize);
            }
            idxMarginalize++;
        }
    }

    gtsam::NonlinearFactorGraph MappingSystem::constructSystemPriors(const uint32_t &idxKeyframe,
                                                                     const gtsam::NavState &xPrior,
                                                                     const gtsam::imuBias::ConstantBias &bPrior) const
    {
        gtsam::NonlinearFactorGraph priors;
        gtsam::Vector6 priorPoseSigma;
        priorPoseSigma << 0.0175, 0.0175, 0.0873, 0.1, 0.1, 0.1; // rpy xyz
        priors.addPrior(X(idxKeyframe), xPrior.pose(), gtsam::noiseModel::Diagonal::Sigmas(priorPoseSigma));
        priors.addPrior(V(idxKeyframe), xPrior.velocity(), gtsam::noiseModel::Isotropic::Sigma(3, 1e-2));
        /* Bias order is [acc | gyro]. The accelerometer bias is only partly observable during static init
         * (along gravity), so its prior must leave room for the remaining offset (BMI085 zero-g offset is
         * in the order of 0.1-0.2 m/s^2). The gyro bias is well observed at rest, so its prior stays tight.
         */
        constexpr double biasPriorSigmaAcc = 0.05, biasPriorSigmaGyro = 1e-3; // [m/s^2], [rad/s]
        gtsam::Vector6 biasPriorSigma;
        biasPriorSigma << gtsam::Vector3::Constant(biasPriorSigmaAcc), gtsam::Vector3::Constant(biasPriorSigmaGyro);
        const gtsam::noiseModel::Diagonal::shared_ptr biasPriorNoise =
            gtsam::noiseModel::Diagonal::Sigmas(biasPriorSigma);
        priors.addPrior(B(idxKeyframe), bPrior, biasPriorNoise);
        return priors;
    }

    // --- public query methods ---

#ifdef MAPPING_BENCHMARKING
    std::vector<benchmarking::KeyframeTelemetry> MappingSystem::takeTelemetry()
    {
        return std::exchange(telemetryQueue_, {});
    }
#endif

    SlidingWindowStates MappingSystem::getStates() const
    {
        SlidingWindowStates states;
        const gtsam::Values &smootherEstimate = states_.getSmootherEstimate();
        if (smootherEstimate.empty())
            return states;
        LOG_STAMPED(INFO, states_.tLastScan_, "retrieving states for all keyframes");
        for (const auto &[idxKf, _] : states_.getKeyframeSubmaps())
        {
            try
            {
                const gtsam::Pose3 kfPose = smootherEstimate.at(X(idxKf)).cast<gtsam::Pose3>();
                const gtsam::Vector3 kfVel = smootherEstimate.at(V(idxKf)).cast<gtsam::Vector3>();
                states[idxKf] =
                    NavStateStamped{gtsam::NavState{kfPose, kfVel}, states_.getKeyframeTimestamps().at(idxKf)};
            }
            catch (const gtsam::ValuesKeyDoesNotExist &e)
            {
                LOG_STAMPED(WARN, states_.tLastScan_, "keyframe " << idxKf << " not found in smoother estimate");
            }
            catch (const std::out_of_range &e)
            {
                LOG_STAMPED(WARN, states_.tLastScan_, "could not retrieve state for keyframe " << idxKf);
            }
        }
        // inject latest predicted state when no keyframe has been selected yet,
        // this essentially allows upstream to consume poses at the rate of update()/track()/getStates()
        // (states_.tLastImu_ is set after successful preintegration)
        auto const &[idxLatestKF, tLatestKF] = *(states_.getKeyframeTimestamps().rbegin());
        if (states_.tLastImu_ > tLatestKF)
            states[idxLatestKF + 1] = NavStateStamped{states_.getCurrentState(), states_.tLastImu_};

        return states;
    }

    std::shared_ptr<open3d::geometry::PointCloud> MappingSystem::getCurrentSubmap() const
    {
        const std::map<uint32_t, std::shared_ptr<open3d::geometry::PointCloud>> &submaps = states_.getKeyframeSubmaps();
        if (submaps.empty())
        {
            LOG_STAMPED(WARN, states_.tLastScan_, "no keyframe submaps available");
            return nullptr;
        }
        return submaps.rbegin()->second;
    }

    std::map<ClusterId, PointCluster> MappingSystem::getCurrentClusters() const
    {
        std::map<ClusterId, PointCluster> currentClusters;
        for (const auto &[clusterId, clusterPoints] : featureManager_.clusters_)
        {
            if (!featureManager_.isClusterValid(clusterId))
                continue;
            PointCluster clusterRepresentation{featureManager_.clusterCenters_.at(clusterId),
                                               featureManager_.clusterNormals_.at(clusterId)};
            currentClusters.emplace(clusterId, clusterRepresentation);
        }
        return currentClusters;
    }

    uint32_t MappingSystem::getKeyframeCount() const { return states_.getKeyframeCount(); }

    std::vector<std::shared_ptr<const FrozenSubmap>> MappingSystem::getAllFrozenSubmaps() const
    {
        if (!bundleAdjustment_)
            return {};
        return bundleAdjustment_->getAllFrozenSubmaps();
    }

    std::map<uint32_t, ActiveSubmap> MappingSystem::getAllActiveSubmaps() const
    {
        if (!bundleAdjustment_)
            return {};
        return bundleAdjustment_->getAllActiveSubmaps();
    }

    std::shared_ptr<open3d::geometry::PointCloud> MappingSystem::getGlobalMapCloud() const
    {
        if (!globalMap_)
            return nullptr;
        // copy, the sliding-window submaps (world frame, not yet marginalized) are appended to the copy only
        auto map = std::make_shared<open3d::geometry::PointCloud>(*globalMap_);
        for (const auto &[_, submap] : states_.getKeyframeSubmaps())
            if (submap)
                *map += *submap;
        return map;
    }

    void MappingSystem::setCollectMarginalizedSubmaps(bool enable) { states_.setCollectMarginalizedSubmaps(enable); }

} // namespace mapping
