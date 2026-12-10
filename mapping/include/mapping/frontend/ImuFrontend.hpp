/// @file
/// @ingroup frontend_imu
#pragma once

#ifndef MAPPING_FRONTEND_IMUFRONTEND_HPP_
#define MAPPING_FRONTEND_IMUFRONTEND_HPP_

#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

#include <deque>

#include <mapping/types.hpp>
#include <mapping/Buffers.hpp>
#include <mapping/States.hpp>
#include <mapping/Config.hpp>

namespace mapping
{

    /// @ingroup frontend_imu
    class ImuFrontend
    {
    public:
        ImuFrontend();
        ~ImuFrontend() = default;

        /// @brief Bootstrap the IMU preintegrator with values from static intialization.
        /// @details Values are obtained from the assumption that over the static period,
        /// all non-zero readings represent sensor noise.
        /// @param accNoiseDensity Per-axis continuous-time accelerometer white noise density [(m/s^2)^2/Hz].
        /// @param gyroNoiseDensity Per-axis continuous-time gyroscope white noise density [(rad/s)^2/Hz].
        /// @param initialBias Initial bias estimate from the static period (accelerometer and gyroscope).
        /// @param tPreintegrationStart Time of the last static IMU sample, where the first preintegration starts.
        void initializeFromStatic(const Eigen::Vector3d &accNoiseDensity, const Eigen::Vector3d &gyroNoiseDensity,
                                  const gtsam::imuBias::ConstantBias &initialBias, double tPreintegrationStart);

        /// @brief Gravity magnitude [m/s^2] that the preintegrator assumes in the navigation frame.
        double getGravityMagnitude() const { return preintegrator_.params()->n_gravity.norm(); }

        /// @brief Lock the IMU buffer and preintegrate up to the keyframe reference time.
        /// @details The reference time is the first IMU timestamp at or after the sweep end of the newest LiDAR scan
        /// that the IMU buffer covers. Buffers the predicted state at every integrated IMU timestamp for scan
        /// undistortion and sets the last IMU time to the reference time. Later IMU samples stay in the buffer.
        /// Also appends each integrated raw sample to the zero-velocity sample window.
        /// @param states The current system states, used for preintegrator reset and bias updates.
        /// @param buffers The system buffers, used to access the IMU buffer and clear it
        /// @param config The system config, used for the zero-velocity window duration.
        /// @return The preintegrated state at the reference time, or nullopt if no scan is covered by IMU data yet.
        std::optional<gtsam::NavState> preintegrateIMU(const States &states, Buffers &buffers,
                                                       const MappingConfig &config);

        /// @brief Undistort all scans based on previous motion and store them to the pointcloud buffer.
        ///
        /// NOTE: will internally modify the state timestamps used for undistortion.
        /// @param states The current system states, used to get the last keyframe pose for undistortion.
        /// @param buffers The system buffers, used to access the lidar buffer and
        /// @param config The system config, used to get the undistortion parameters.
        void undistortScans(States &states, Buffers &buffers, const MappingConfig &config);

        /// @brief Reset the preintegrator with updated state (bias) estimate.
        /// @details At this point, the States should have been updated from the smoother estimate already.
        /// Also replaces the preintegration buffer with the new reference state at the last IMU time,
        /// so that no prediction from the previous reference state is used for undistortion.
        /// Stores the last IMU time as the start of the next preintegration. Does not clear the zero-velocity sample
        /// window, which crosses keyframe boundaries on purpose.
        /// @param states The current system states, used for preintegrator reset and bias updates.
        /// @param buffers The system buffers, used to reset the preintegration buffer.
        void resetPreintegrator(const States &states, Buffers &buffers);

        /// @brief Create a CombinedImuFactor between the previous and current keyframe using the preintegrated
        /// measurements.
        gtsam::CombinedImuFactor createPreintegrationFactor(const uint32_t &idxPrevKeyframe,
                                                            const uint32_t &idxCurrKeyframe) const
        {
            return gtsam::CombinedImuFactor(X(idxPrevKeyframe), V(idxPrevKeyframe), X(idxCurrKeyframe),
                                            V(idxCurrKeyframe), B(idxPrevKeyframe), B(idxCurrKeyframe), preintegrator_);
        };

        /// @brief Result of the zero-velocity test at a keyframe.
        struct ZeroVelocityTest
        {
            /// The window (t_k - T, t_k] is static: add the velocity prior on `V(k)`.
            bool velocity{false};
            /// The velocity test passes and the window (min(t_k - T, t_{k-1}), t_k] is static too, so the platform
            /// rested over the full keyframe interval: add the identity between-pose factor. Only tested with
            /// `constrain_pose`.
            bool pose{false};
        };

        /// @brief Decide if the raw IMU samples before the last preintegrated sample t_k show a static platform.
        /// @details A window is static if the gyro std is below the threshold on all axes and the accelerometer std is
        /// below the threshold on x/y (PA-LVIO `detectZeroVelocity`). The test fails if the sample buffer does not
        /// hold all samples after the window start, e.g. right after initialization.
        /// The window length T is `window_duration` and does not depend on the keyframe spacing.
        /// Logs one DEBUG line per tested window. Does not depend on `enabled`.
        ZeroVelocityTest detectZeroVelocity(const ZeroVelocityUpdateConfig &config) const;

        /// @brief Zero-velocity prior on `V(idxCurr)` and, with `addPoseFactor`, an identity between-pose factor on
        /// `X(idxPrev)`, `X(idxCurr)`.
        gtsam::NonlinearFactorGraph createZeroVelocityFactors(const uint32_t &idxPrevKeyframe,
                                                              const uint32_t &idxCurrKeyframe,
                                                              bool addPoseFactor) const;

    private:
        /// @brief Raw IMU sample for the zero-velocity test.
        struct ImuSample
        {
            double t;
            Eigen::Vector3d acc, gyro;
        };

        /// @brief Static test over the samples in (tWindowStart, back().t] of the sample window.
        bool isWindowStatic(double tWindowStart, const ZeroVelocityUpdateConfig &config, const char *label) const;

        /// @brief Raw IMU samples in time order. Covers at least `window_duration` and the current keyframe interval.
        std::deque<ImuSample> zeroVelocitySamples_;
        /// @brief Start time t_{k-1} of the current preintegration (last IMU time at the previous reset).
        double tPreintegrationStart_{0};
        /// @brief The sample buffer holds all integrated samples after this time: the preintegration start at
        /// initialization, then the newest removed sample.
        double tSamplesComplete_{0};
        /// @brief The GTSAM IMU preintegrator (Z-up).
        gtsam::PreintegratedCombinedMeasurements preintegrator_;
        /// @brief Whether the IMU frontend was bootstrapped with values from system initialization yet.
        bool isInitialized_{false};
    };

} // namespace mapping

#endif // MAPPING_FRONTEND_IMUFRONTEND_HPP_
