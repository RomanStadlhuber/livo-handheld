/// @file
/// @ingroup global_map
#pragma once

#ifndef MAPPING_BUNDLEADJUSTMENT_HPP_
#define MAPPING_BUNDLEADJUSTMENT_HPP_

#include <mapping/types.hpp>
#include <mapping/Config.hpp>

#include <gtsam/geometry/Pose3.h>
#include <open3d/geometry/PointCloud.h>
#include <open3d/pipelines/registration/Registration.h>
#include <open3d/pipelines/registration/GlobalOptimization.h>
#include <open3d/pipelines/registration/PoseGraph.h>

#include <tbb/task_arena.h>

#include <thread>
#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <map>
#include <vector>
#include <limits>
#include <semaphore.h>
// system state is needed to obtain the current voxel size
#include <mapping/States.hpp>

namespace mapping
{
    /// @ingroup global_map
    /// @brief Single-phase global map optimization over individual submaps.
    /// @details Accepts submaps gated by distance and angle thresholds, maintains a pose
    /// graph of pending (non-frozen) submaps with k-nearest frozen submaps as fixed
    /// references, runs GlobalOptimization each cycle, and freezes submaps that converge
    /// or hit the iteration cap.
    class BundleAdjustment
    {
    public:
        explicit BundleAdjustment(const MappingConfig &config, States &states);
        ~BundleAdjustment();

        void startOptimizationWorker();
        void stopOptimizationWorker();

        /// @brief Offer a newly marginalized submap to the global optimizer.
        /// @details Accepted when travel since the last accepted pose exceeds
        /// submap_min_distance OR rotation exceeds submap_min_angle.
        /// With `synchronous`, an accepted submap also runs one optimization cycle before the call returns.
        void accumulateSubmap(uint32_t keyframeIdx, const std::shared_ptr<gtsam::Pose3> &pose,
                              const std::shared_ptr<open3d::geometry::PointCloud> &cloud);

        /// @brief Return a mutex-guarded copy of all frozen submaps.
        std::vector<std::shared_ptr<const FrozenSubmap>> getAllFrozenSubmaps() const;

        /// @brief Return a snapshot of all submaps currently under optimization.
        /// @details Keyed by keyframe index.
        /// Each entry holds the current world pose and the immutable body-frame cloud.
        /// Apply pose to the cloud to obtain world-frame coordinates for visualization.
        std::map<uint32_t, ActiveSubmap> getAllActiveSubmaps() const;

        size_t getNumFrozenSubmaps() const;
        size_t getNumActiveSubmaps() const;

        /// @brief Query the frozen global map by pose and scan AABB.
        /// @details Transforms the query AABB to world frame, tests overlap against each frozen submap AABB
        /// (inflated by the configured margin), then returns the N nearest overlapping submaps by
        /// center-to-center distance.
        std::vector<std::shared_ptr<const FrozenSubmap>>
        getGlobalMap(const gtsam::Pose3 &pose, const open3d::geometry::AxisAlignedBoundingBox &query_aabb_body,
                     size_t N) const;

    private:
        /// @brief Per-submap state tracked internally during optimization cycles.
        struct PendingSubmap
        {
            uint32_t keyframeIdx;
            gtsam::Pose3 pose;                                 // world pose; updated each PGO cycle
            std::shared_ptr<open3d::geometry::PointCloud> pcd; // body-frame point cloud
            uint32_t alignIterations{0};
            double lastDeltaTranslation{std::numeric_limits<double>::infinity()};
            double lastDeltaRotation{std::numeric_limits<double>::infinity()};
            bool icpAligned{false};
        };

        static void optimizationWorker(BundleAdjustment *self);

        /// @brief Take all incoming submaps and optimize the pending ones once.
        /// @details Called by the worker thread, or by accumulateSubmap with `synchronous`.
        void runOptimizationCycle();

        /// @brief Run one PGO cycle over workingSet against k-nearest frozen references.
        /// @details Partitions workingSet in place: converged/capped submaps are frozen;
        /// the remainder stays in pendingSubmaps_.
        void optimizeGlobalMap(std::vector<PendingSubmap> &workingSet);

        void freezeSubmap(PendingSubmap &submap);

        MappingConfig config_;
        /// @brief State of the MappingSystem, used to obtain the current voxel size.
        /// @details ICP correspondence distance should be a multiple of the currently configured
        /// voxel size such as to be adaptive to the dimensions of the surrounding environment.
        ///
        /// I.e. when the `AdaptiveVoxelizer` changes the states voxel size, the BA system should
        /// keep using a multiple of this dynamic config instead of a static value.
        States &states_;

        std::thread optimizationThread_;
        std::atomic<bool> shutdown_{false};

        SafeQueue<PendingSubmap> incomingQueue_;
        sem_t workSemaphore_;

        std::vector<std::shared_ptr<const FrozenSubmap>> frozenSubmaps_;
        std::vector<PendingSubmap> pendingSubmaps_;
        uint64_t mapVersion_{0};

        /// @brief Visualization snapshot of all currently-pending submaps, keyed by keyframe index.
        /// Protected by mapMutex_; updated in accumulateSubmap, freezeSubmap, and after each PGO cycle.
        std::map<uint32_t, ActiveSubmap> activeSubmapSnapshot_;
        mutable std::mutex mapMutex_;

        /// @brief Pose of the last accepted submap, used for the distance/angle gate.
        std::optional<gtsam::Pose3> lastAcceptedPose_;

        std::unique_ptr<tbb::task_arena> backgroundArena_;

        std::size_t numAcceptedSubmaps{0};
    };
} // namespace mapping

#endif // MAPPING_BUNDLEADJUSTMENT_HPP_
