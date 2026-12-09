/// @file
/// @ingroup frontend_imu
#pragma once

#ifndef MAPPING_FRONTEND_IMUFRONTEND_HPP_
#define MAPPING_FRONTEND_IMUFRONTEND_HPP_

#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/ImuFactor.h>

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
        void initializeFromStatic(const Eigen::Vector3d &accNoiseDensity, const Eigen::Vector3d &gyroNoiseDensity,
                                  const gtsam::imuBias::ConstantBias &initialBias);

        /// @brief Gravity magnitude [m/s^2] that the preintegrator assumes in the navigation frame.
        double getGravityMagnitude() const { return preintegrator_.params()->n_gravity.norm(); }

        /// @brief Lock the IMU buffer and preintegrate up to the keyframe reference time.
        /// @details The reference time is the first IMU timestamp at or after the sweep end of the newest LiDAR scan
        /// that the IMU buffer covers. Buffers the predicted state at every integrated IMU timestamp for scan
        /// undistortion and sets the last IMU time to the reference time. Later IMU samples stay in the buffer.
        /// @param states The current system states, used for preintegrator reset and bias updates.
        /// @param buffers The system buffers, used to access the IMU buffer and clear it
        /// @return The preintegrated state at the reference time, or nullopt if no scan is covered by IMU data yet.
        std::optional<gtsam::NavState> preintegrateIMU(const States &states, Buffers &buffers);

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

    private:
        /// @brief The GTSAM IMU preintegrator (Z-up).
        gtsam::PreintegratedCombinedMeasurements preintegrator_;
        /// @brief Whether the IMU frontend was bootstrapped with values from system initialization yet.
        bool isInitialized_{false};
    };

} // namespace mapping

#endif // MAPPING_FRONTEND_IMUFRONTEND_HPP_
