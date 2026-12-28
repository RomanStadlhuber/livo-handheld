/// @file
/// @ingroup frontend_lidar
#include <mapping/frontend/LidarFrontend.hpp>
#include <mapping/helpers.hpp> // planeFitSVD
#include <mapping/logging.hpp>

SETUP_LOGS(DEBUG, "LidarFrontend")

namespace mapping
{
    std::shared_ptr<open3d::geometry::PointCloud>
    LidarFrontend::accumulateUndistortedScans(const States &states, Buffers &buffers, const MappingConfig &config)
    {
        // Merge buffered scans together & create new keyframe submap
        open3d::geometry::PointCloud newSubmap;
        /**
         * NOTE: the scan buffer contains the undistorted scan pointclouds in their own scan origin frame,
         * along with the pose that the scan has w.r.t. the last keyframe.
         * In order to build the new submap at the new keyframe origin, all buffered scans need to be transformed
         * by their pose w.r.t. the new keyframe first.
         *
         * This means inverting the pose of the last scan to the last keyframe, then composing it with each scan's
         * pose to the last keyframe to get the pose of each scan w.r.t. the new keyframe.
         *
         * It is important that the scans in the buffer are not transformed before this.
         */
        const std::list<ScanBuffer> &scanBuffer = buffers.getScanBuffer();
        // only use the last scan, ignore the rest -> we aren't accumulating with bad velocity estimates
        if (config.lidar_frontend.last_scan_only)
            return scanBuffer.rbegin()->pcd->VoxelDownSample(states.getVoxelSize());

        const gtsam::Pose3 newKf_T_lastKf = scanBuffer.rbegin()->kf_T_scan->inverse();
        for (auto reverseIt = scanBuffer.rbegin(); reverseIt != scanBuffer.rend(); ++reverseIt)
        {
            const ScanBuffer &scan = *reverseIt;
            // pose of the scan w.r.t. the new keyframe
            const gtsam::Pose3 newKf_T_scan = newKf_T_lastKf.compose(*(scan.kf_T_scan));
            // move undistorted pcd to the origin of the new keyframe
            scan.pcd->Transform(newKf_T_scan.matrix());
            newSubmap += *(scan.pcd);
        }
        return newSubmap.VoxelDownSample(states.getVoxelSize());
    }

    bool LidarFrontend::trackScanPointsToClusters(const uint32_t &idxKeyframe, const States &states,
                                                  FeatureManager &featureManager, const MappingConfig &config)
    {
        // Search for same-plane point clusters among all keyframes
        std::vector<int> knnIndices(config.lidar_frontend.knn_neighbors);
        knnIndices.reserve(config.lidar_frontend.knn_neighbors);
        std::vector<double> knnDists(config.lidar_frontend.knn_neighbors);
        knnDists.reserve(config.lidar_frontend.knn_neighbors);
        std::size_t validTracks = 0, numValidClusters = 0;

#if defined(ENABLE_DBG_CMP) || defined(MAPPING_BENCHMARKING)
        // per-keyframe counters for debugging cluster-tracking behavior
        struct TrackingStatistics
        {
            std::size_t enteredTotal{0};
            std::size_t enteredPremature{0};
            std::size_t enteredIdle{0};
            std::size_t enteredShiftedIdle{0};
            std::size_t enteredTracked{0};
            std::size_t rejKnnInsufficient{0};
            std::size_t rejPlaneFitInvalid{0};
            std::size_t rejGating{0};
            std::size_t rejConsistency{0};
            std::size_t promotedTracked{0};
        } stats;
#endif
        std::map<uint32_t, std::shared_ptr<open3d::geometry::PointCloud>> &keyframeSubmaps =
            states.getKeyframeSubmaps();
        // KD-Tree of the current submap, used for cluster tracking
        const open3d::geometry::KDTreeFlann kdTree{*keyframeSubmaps[idxKeyframe]};
        // project each cluster point onto the current keyframe and try to find the 5 nearest neighbors
        for (auto const &cluster : featureManager.clusters_)
        {
            auto const &[clusterId, clusterPointIdxs] = cluster;
            const ClusterState clusterState = featureManager.clusterStates_.at(clusterId);
            // a failed track sets the cluster Idle, but keeps ShiftedIdle: createAndUpdateFactors must still rebuild
            // the factor without the marginalized keyframe
            const auto failTrack = [&]
            {
                if (clusterState != ClusterState::ShiftedIdle)
                    featureManager.clusterStates_[clusterId] = ClusterState::Idle;
            };
            // --- ignore pruned clusters ---
            if (clusterState == ClusterState::Pruned)
                continue;
#if defined(ENABLE_DBG_CMP) || defined(MAPPING_BENCHMARKING)
            stats.enteredTotal++;
            switch (clusterState)
            {
            case ClusterState::Premature:
                stats.enteredPremature++;
                break;
            case ClusterState::Idle:
                stats.enteredIdle++;
                break;
            case ClusterState::ShiftedIdle:
                stats.enteredShiftedIdle++;
                break;
            case ClusterState::Tracked:
                stats.enteredTracked++;
                break;
            default:
                break;
            }
#endif
            // --- tracking: KNN search & SVD plane fit ---
            auto const &[idxClusterKF, idxSubmapPt] = *clusterPointIdxs.rbegin(); // use newest cluster pt as KNN query
            const Eigen::Vector3d &world_clusterPt = keyframeSubmaps[idxClusterKF]->points_[idxSubmapPt];
            const int knnFound =
                kdTree.SearchKNN(world_clusterPt, config.lidar_frontend.knn_neighbors, knnIndices, knnDists);
            // skip if not enough neighbors; still update cluster parameters from new poses
            if (knnFound < config.lidar_frontend.knn_neighbors)
            {
#if defined(ENABLE_DBG_CMP) || defined(MAPPING_BENCHMARKING)
                stats.rejKnnInsufficient++;
#endif
                if (clusterState == ClusterState::Premature) // don't update premature clusters
                    continue;
                failTrack();
                featureManager.updateClusterParameters(
                    states, clusterId, false, config); // update cluster, keep thickness (no new KF association)
                continue;
            }
            // collect KNN points and fit a plane
            std::vector<Eigen::Vector3d> knnPoints;
            knnPoints.reserve(knnFound);
            for (int i = 0; i < knnFound; ++i)
                knnPoints.push_back(keyframeSubmaps[idxKeyframe]->points_[knnIndices[i]]);
            const auto [validPlaneTrack, planeTrackNormal, knnCenter, knnPointsMat, planeTrackThickness] =
                planeFitCovariance(knnPoints, config.lidar_frontend.planarity_check.planarity,
                                   config.lidar_frontend.planarity_check.linearity);
            // --- tracking failed (KNN plane fit invalid): update cluster center & normal, keep thickness ---
            if (!validPlaneTrack || planeTrackThickness > config.lidar_frontend.clustering.max_plane_thickness)
            {
#if defined(ENABLE_DBG_CMP) || defined(MAPPING_BENCHMARKING)
                stats.rejPlaneFitInvalid++;
#endif
                if (clusterState == ClusterState::Premature) // don't update premature clusters
                    continue;
                failTrack();
                featureManager.updateClusterParameters(
                    states, clusterId, false, config); // update cluster, keep thickness (no new KF association)
                continue;
            }
            static constexpr size_t IDX_KNN_POINT =
                1; // use second-nearest neighbor for tracking to increase plane stability
            // -- 6-sigma test for new plane point with current cluster center & plane normal ---
            if (clusterState != ClusterState::Premature)
            {
                const Eigen::Vector3d &knnPoint = keyframeSubmaps[idxKeyframe]->points_[knnIndices[IDX_KNN_POINT]];
                const double pointToPlaneDist = std::abs(featureManager.clusterNormals_.at(clusterId)->dot(
                    knnPoint - *featureManager.clusterCenters_.at(clusterId)));
                // NOTE: see paper MSC-LIO, Eq. 19 -> they use this adaptive sigma formulation for the gating test.
                const double adaptiveSigma = std::pow(featureManager.clusterSigmas_.at(clusterId), 0.25);
                if (pointToPlaneDist >= 3.0 * adaptiveSigma)
                {
#if defined(ENABLE_DBG_CMP) || defined(MAPPING_BENCHMARKING)
                    stats.rejGating++;
#endif
                    failTrack();
                    featureManager.updateClusterParameters(
                        states, clusterId, false, config); // update cluster, keep thickness (no new KF association)
                    continue;
                }
            }
            // --- tracking valid: add point to cluster ---
            // associate the second-nearest point with the cluster to increase stability
            featureManager.addPointToCluster(clusterId, {idxKeyframe, knnIndices[IDX_KNN_POINT]}, planeTrackThickness);
            validTracks++;
            knnIndices.clear();
            knnDists.clear();
            const bool clusterTooSmall = clusterPointIdxs.size() < config.lidar_frontend.clustering.min_points;
            // the joint check also covers clusters below `min_points` that are not premature
            const double maxJointRms = config.lidar_frontend.clustering.max_joint_rms;
            if (clusterState == ClusterState::Pruned ||
                (clusterTooSmall && (clusterState == ClusterState::Premature || maxJointRms <= 0.0)))
                continue; // skip
            // collect all points associated with this cluster
            std::vector<Eigen::Vector3d> clusterPoints;
            clusterPoints.reserve(clusterPointIdxs.size());
            for (auto const &pointIdxPair : clusterPointIdxs)
            {
                const auto &[idxSubmap, idxPoint] = pointIdxPair;
                clusterPoints.push_back(keyframeSubmaps[idxSubmap]->points_[idxPoint]);
            }
            const auto [planeValid, planeNormal, clusterCenter, clusterPointsMat, planeThickness] =
                planeFitCovariance(clusterPoints, config.lidar_frontend.planarity_check.planarity,
                                   config.lidar_frontend.planarity_check.linearity);
            // --- joint check of the whole cluster, incl. the new point ---
            if (maxJointRms > 0.0)
            {
                double sumSq = 0.0;
                for (const auto &p : clusterPoints)
                {
                    const double r = planeNormal.dot(p - clusterCenter);
                    sumSq += r * r;
                }
                // an invalid fit reports thickness 0, so check validity as well
                if (!planeValid || !(std::sqrt(sumSq / static_cast<double>(clusterPoints.size())) < maxJointRms))
                {
                    featureManager.removePointFromCluster(clusterId, idxKeyframe);
                    if (clusterState == ClusterState::Premature) // stays premature, tries again at the next keyframe
                        continue;
                    failTrack();
                    featureManager.updateClusterParameters(states, clusterId, false, config);
                    continue;
                }
            }
            if (clusterTooSmall)
                continue; // skip
            // --- new plane normal consistency check ---
            if (clusterState == ClusterState::Premature // for premature clusters, update immediately
                                                        // otherwise perform consistency check
                || (planeValid && std::abs(featureManager.clusterNormals_.at(clusterId)->dot(planeNormal)) >
                                      config.lidar_frontend.clustering.normal_consistency_threshold))
            {
                featureManager.clusterStates_[clusterId] = ClusterState::Tracked;
                // Note: internally uses thickness history to update covariance
                featureManager.updateClusterParameters(states, clusterId, planeNormal, clusterCenter);
                numValidClusters++;
#if defined(ENABLE_DBG_CMP) || defined(MAPPING_BENCHMARKING)
                stats.promotedTracked++;
#endif
            }
            else
            {
#if defined(ENABLE_DBG_CMP) || defined(MAPPING_BENCHMARKING)
                stats.rejConsistency++;
#endif
                // conistency check failed -> mark cluster Idle, remove added pt and recompute parameters from old old
                // associations
                if (clusterState == ClusterState::Premature) // must not go from premature to idle
                    continue;
                failTrack();                                                   // idle - no valid track in newest KF
                featureManager.removePointFromCluster(clusterId, idxKeyframe); // remove latest association
                featureManager.updateClusterParameters(
                    states, clusterId, false,
                    config); // update location, thickness shouldn't change (no new KF association)
                continue;
            }
        }
        if (validTracks == 0) // abort if the latest frame could not be tracked
        {
#ifdef MAPPING_BENCHMARKING
            keyframeNumValidClusters[idxKeyframe] = std::nullopt;
            keyframeTrackingStats[idxKeyframe] = {stats.rejKnnInsufficient, stats.rejPlaneFitInvalid, stats.rejGating,
                                                  validTracks};
#endif
            return false;
        }
#ifdef ENABLE_DBG_CMP

        LOG(INFO, "keyframe " << idxKeyframe << " had " << validTracks << " tracks and " << numValidClusters
                              << " valid clusters");
        LOG_MULTI(DEBUG, STREAM("keyframe " << idxKeyframe << " tracking stats"),
                  STREAM("entered: " << stats.enteredTotal << " (premature: " << stats.enteredPremature
                                     << ", idle: " << stats.enteredIdle << ", shifted: " << stats.enteredShiftedIdle
                                     << ", tracked: " << stats.enteredTracked << ")"),
                  STREAM("rejected: knn=" << stats.rejKnnInsufficient << " planeFit=" << stats.rejPlaneFitInvalid
                                          << " gating=" << stats.rejGating << " consistency=" << stats.rejConsistency),
                  STREAM("promoted to Tracked: " << stats.promotedTracked << ", valid tracks: " << validTracks));
#endif
        const bool isTracking = idxKeyframe < config.lidar_frontend.clustering.min_points ? true : numValidClusters > 0;
#ifdef MAPPING_BENCHMARKING
        keyframeNumValidClusters[idxKeyframe] =
            isTracking ? std::optional<std::size_t>{numValidClusters} : std::nullopt;
        keyframeTrackingStats[idxKeyframe] = {stats.rejKnnInsufficient, stats.rejPlaneFitInvalid, stats.rejGating,
                                              validTracks};
#endif
        return isTracking;
    }

    void AdaptiveVoxelsizeController::reset(const double currentVoxelsize)
    {
        currVoxelsize_ = currentVoxelsize;
        setPointNError_ = 0.0;
        state_ = ControllerState::inactive;
    }

    double AdaptiveVoxelsizeController::update(const uint32_t idxKeyframe, States &states, MappingConfig &config)
    {
        const double voxelizerMedianRangeAvg{states.getMedianRangeAverage()};
        // N_des = N_min + (N_max - N_min) * \rho(m_t)
        const double voxelizerSetpointRangeInterpolation{adaptiveVoxelizerInterpolation(
            voxelizerMedianRangeAvg, config.lidar_frontend.adaptive_voxelization.range_saturation)},
            N_des{config.lidar_frontend.adaptive_voxelization.min_pts +
                  (config.lidar_frontend.adaptive_voxelization.max_pts -
                   config.lidar_frontend.adaptive_voxelization.min_pts) *
                      voxelizerSetpointRangeInterpolation},
            N_temp{static_cast<double>(states.getKeyframeSubmaps()[idxKeyframe]->points_.size())},
            // proportional error term
            errP{N_des - N_temp};

        switch (state_)
        {
        case ControllerState::inactive:
            state_ = ControllerState::warmup;
            return config.lidar_frontend.voxel_size;
        case ControllerState::warmup:
            state_ = ControllerState::active;
            setPointNError_ = errP; // track setpoint error such that the next update gets a flat D-term
            return config.lidar_frontend.voxel_size;
        case ControllerState::active:
            const double dt{states.getKeyframeTimestamps()[idxKeyframe] -
                            states.getKeyframeTimestamps()[idxKeyframe - 1]},
                // derivative error term
                errD{(errP - setPointNError_) / dt},
                voxelizerMedianRangeScaler{
                    std::min(voxelizerMedianRangeAvg, config.lidar_frontend.adaptive_voxelization.range_saturation) /
                    config.lidar_frontend.adaptive_voxelization.range_saturation},
                pSaturatedN_des{config.lidar_frontend.adaptive_voxelization.pts_saturation_p * N_des},
                voxelizerErrorScalerP{std::min(std::abs(errP), pSaturatedN_des) / pSaturatedN_des},
                dSaturatedN_des{config.lidar_frontend.adaptive_voxelization.pts_saturation_d * N_des},
                voxelizerErrorScalerD{std::min(std::abs(errD), dSaturatedN_des / dt) / (dSaturatedN_des / dt)},
                voxelizerGainScalerP{std::sqrt(voxelizerMedianRangeScaler * voxelizerErrorScalerP)},
                voxelizerGainScalerD{std::sqrt(voxelizerMedianRangeScaler * voxelizerErrorScalerD)},
                KPmin{config.lidar_frontend.adaptive_voxelization.kp_min},
                KPmax{config.lidar_frontend.adaptive_voxelization.kp_max},
                KDmin{config.lidar_frontend.adaptive_voxelization.kd_min},
                KDmax{config.lidar_frontend.adaptive_voxelization.kd_max},
                voxelizerGainP{KPmin + (KPmax - KPmin) * voxelizerGainScalerP},
                voxelizerGainD{KDmin + (KDmax - KDmin) * voxelizerGainScalerD},
                deltaVoxelSize{-voxelizerGainP * errP - voxelizerGainD * errD};
            // update (and clamp) target voxel size
            currVoxelsize_ += deltaVoxelSize;
            currVoxelsize_ = std::clamp(currVoxelsize_, config.lidar_frontend.adaptive_voxelization.min_voxel_size,
                                        config.lidar_frontend.adaptive_voxelization.max_voxel_size);
            LOG_MULTI_STAMPED(
                DEBUG, states.tLastScan_,
                STREAM("Averaged median scan range (\\bar{m}_{t}) = " << voxelizerMedianRangeAvg),
                STREAM("Adaptive Voxelizer scaling terms:"),
                STREAM("\t- \\rho(m) = " << voxelizerSetpointRangeInterpolation), STREAM("\t- N_des = " << N_des),
                STREAM("\t- N_temp = " << N_temp), STREAM("\t- \\phi_{m} = " << voxelizerMedianRangeScaler),
                STREAM("\t- \\Phi_{P} = " << voxelizerErrorScalerP),
                STREAM("\t- \\Phi_{D} = " << voxelizerErrorScalerD),
                STREAM("\t- \\Gamma_{P} = " << voxelizerGainScalerP),
                STREAM("\t- \\Gamma_{D} = " << voxelizerGainScalerD),
                STREAM("Adaptive Voxelizer Output:" << currVoxelsize_), STREAM("\t - K_{P} = " << voxelizerGainP),
                STREAM("\t - K_{D} = " << voxelizerGainD), STREAM("\t - \\delta{d} =" << deltaVoxelSize));
            return currVoxelsize_;
        }
        // fix compiler warning:
        return config.lidar_frontend.voxel_size;
    }
} // namespace mapping
