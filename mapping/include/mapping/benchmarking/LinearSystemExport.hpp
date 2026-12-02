/// @file
/// @ingroup benchmarking
#pragma once

#ifndef MAPPING_BENCHMARKING_LINEARSYSTEMEXPORT_HPP_
#define MAPPING_BENCHMARKING_LINEARSYSTEMEXPORT_HPP_

#include <cstddef>
#include <cstdint>
#include <string>

namespace mapping
{
    class Smoother;
    class States;

    namespace benchmarking
    {
        /// @ingroup benchmarking
        /// @brief Result counters of the linear system export.
        /// @details A keyframe without a smoother update (e.g. lost tracking) is in neither counter.
        struct LinearSystemExportStats
        {
            std::size_t exported = 0;
            std::size_t failed = 0;
        };

        /// @ingroup benchmarking
        /// @brief Linearize the live factors of the smoother and write the system of one keyframe as `.npy` files.
        /// @details Only reads the smoother and the states. Call it after the smoother update of the keyframe.
        ///
        /// All factors are linearized at the iSAM2 linearization point `theta`. Each factor adds its `A^T A` and
        /// `A^T b` to its group:
        /// - 0: LiDAR (`PointToPlaneFactor`)
        /// - 1: IMU (`CombinedImuFactor`)
        /// - 2: all other factors, e.g. priors
        ///
        /// With `K` keyframes in `theta` (sorted by index), the variable order is: all poses, all velocities, all
        /// biases, so `N = 15K`. For the keyframe at position `k`:
        /// - pose (rotation, translation): `6k` to `6k+5`
        /// - velocity: `6K+3k` to `6K+3k+2`
        /// - bias (accelerometer, gyroscope): `9K+6k` to `9K+6k+5`
        ///
        /// Files in `<dir>/<keyframe, 6 digits>/`, in C order, `float64` except `keyframes.npy` (`int64`):
        /// - `H.npy` `(3, N, N)`: information matrix per group
        /// - `eta.npy` `(3, N)`: information vector `A^T b` per group
        /// - `delta.npy` `(N)`: offset of the solver from `theta`
        /// - `theta_pose.npy` `(K, 4, 4)`, `theta_vel.npy` `(K, 3)`: poses and velocities in `theta`
        /// - `estimate_pose.npy` `(K, 4, 4)`: current poses from `States::getSmootherEstimate()`
        /// - `keyframes.npy` `(K)`: keyframe indices
        /// - `timestamps.npy` `(K)`: keyframe times relative to the first bag message `[s]`
        ///
        /// The files are written to `<dir>/<keyframe>.tmp/` first. The folder is renamed when all files are complete.
        /// @param dir Parent folder of all exported systems, created if needed.
        /// @throws std::exception if the window is not the expected one (one pose, velocity and bias per keyframe and
        /// no other variables), a factor cannot be linearized, or a file cannot be written. Nothing is skipped, as the
        /// sums would be wrong. The temporary folder is removed.
        void exportLinearSystem(const std::string &dir, uint32_t idxKeyframe, const States &states,
                                const Smoother &smoother);
    } // namespace benchmarking
} // namespace mapping

#endif // MAPPING_BENCHMARKING_LINEARSYSTEMEXPORT_HPP_
