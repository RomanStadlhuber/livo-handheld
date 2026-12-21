/// @file
/// @ingroup factors
#include <mapping/factors/PointToPlaneFactor.hpp>

#include <gtsam/base/Matrix.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>

namespace mapping
{

    gtsam::KeyVector PointToPlaneFactor::buildFullKeys(const gtsam::KeyVector &poseKeys,
                                                       boost::optional<gtsam::Key> dtKey,
                                                       boost::optional<gtsam::Key> extrinsicKey)
    {
        gtsam::KeyVector allKeys = poseKeys;
        if (dtKey)
            allKeys.push_back(*dtKey);
        if (extrinsicKey)
            allKeys.push_back(*extrinsicKey);
        return allKeys;
    }

    PointToPlaneFactor::PointToPlaneFactor(const gtsam::KeyVector &keys, const gtsam::Pose3 &imu_T_lidar,
                                           const std::map<gtsam::Key, Eigen::Vector3d> &lidar_points,
                                           const gtsam::SharedNoiseModel &noiseModel, const uint32_t &clusterId)
        : NoiseModelFactor(noiseModel, keys), imu_T_lidar_(imu_T_lidar), lidar_points_(lidar_points),
          adaptiveNoiseModel_(noiseModel), clusterId_(clusterId), numPoseKeys_(keys.size()), dtKey_(boost::none),
          extrinsicKey_(boost::none)
    {
    }

    PointToPlaneFactor::PointToPlaneFactor(
        const gtsam::KeyVector &poseKeys, const gtsam::Pose3 &imu_T_lidar,
        const std::map<gtsam::Key, Eigen::Vector3d> &lidar_points, const gtsam::SharedNoiseModel &noiseModel,
        const uint32_t &clusterId, boost::optional<gtsam::Key> dtKey, boost::optional<gtsam::Key> extrinsicKey,
        const std::map<gtsam::Key, std::pair<Eigen::Vector3d, Eigen::Vector3d>> &keyframeTwists)
        : NoiseModelFactor(noiseModel, buildFullKeys(poseKeys, dtKey, extrinsicKey)), imu_T_lidar_(imu_T_lidar),
          lidar_points_(lidar_points), adaptiveNoiseModel_(noiseModel), clusterId_(clusterId),
          numPoseKeys_(poseKeys.size()), dtKey_(dtKey), extrinsicKey_(extrinsicKey), keyframeTwists_(keyframeTwists)
    {
    }

    void PointToPlaneFactor::add(const gtsam::Key &key, const Eigen::Vector3d &lidar_point,
                                 const gtsam::SharedNoiseModel &noiseModel)
    {
        // Insert pose key before calibration keys
        this->keys_.insert(this->keys_.begin() + numPoseKeys_, key);
        numPoseKeys_++;
        lidar_points_[key] = lidar_point;
        adaptiveNoiseModel_ = noiseModel;
    }

    void PointToPlaneFactor::add(const gtsam::Key &key, const Eigen::Vector3d &lidar_point,
                                 const gtsam::SharedNoiseModel &noiseModel,
                                 const std::pair<Eigen::Vector3d, Eigen::Vector3d> &twist)
    {
        add(key, lidar_point, noiseModel);
        keyframeTwists_[key] = twist;
    }

    void PointToPlaneFactor::remove(const gtsam::Key &key, const gtsam::SharedNoiseModel &noiseModel)
    {
        // erase variable key connection (only search among pose keys)
        auto beginIt = keys().begin();
        auto endIt = keys().begin() + numPoseKeys_;
        auto it = std::find(beginIt, endIt, key);
        if (it != endIt)
        {
            keys().erase(it);
            numPoseKeys_--;
        }
        // erase twist for this key if present
        keyframeTwists_.erase(key);
        // erase lidar points associated with this key
        auto it_map = lidar_points_.find(key);
        if (it_map != lidar_points_.end())
            lidar_points_.erase(it_map);
        adaptiveNoiseModel_ = noiseModel;
    }

    gtsam::Vector PointToPlaneFactor::unwhitenedError(const gtsam::Values &x,
                                                      boost::optional<std::vector<gtsam::Matrix> &> H) const
    {
        // reference x and H to silence compiler warnings (usused variables)
        x.size();
        H.has_value();
        throw std::runtime_error(
            "PointToPlaneFactor::unwhitenedError should not be called directly! Use linearize() instead.");
    }

    boost::shared_ptr<gtsam::GaussianFactor> PointToPlaneFactor::linearize(const gtsam::Values &x) const
    {
        if (isInvalid_)
        {
            throw std::runtime_error("Attempting to linearize an invalid PointToPlaneFactor.");
        }
        auto [errorVec, Hs] = computeErrorAndJacobians(x);
        gtsam::Vector b = -errorVec;
        adaptiveNoiseModel_->WhitenSystem(Hs, b);
        std::vector<std::pair<gtsam::Key, gtsam::Matrix>> terms;
        for (size_t i = 0; i < keys().size(); ++i)
        {
            terms.emplace_back(keys()[i], Hs[i]);
        }
        return boost::make_shared<gtsam::JacobianFactor>(terms, b);
    }

    std::pair<gtsam::Vector, std::vector<gtsam::Matrix>>
    PointToPlaneFactor::computeErrorAndJacobians(const gtsam::Values &values) const
    {
        const double meanFactor = 1.0 / static_cast<double>(lidar_points_.size());
        std::vector<gtsam::Matrix> Hs;
        // the number of jacobians required based on the keys associated with this factor
        // needs to be extended i.e. when using system calibration
        std::size_t numJacobians = keys().size();
        /**
         * NOTE: jacobians need to be inserted respecting the order of the key associations!!
         * See buildFullKeys(), where the associations are put together based on available variables
         * this ordering needs to be respected!!
         */
        if (dtKey_)
            numJacobians++;
        if (extrinsicKey_)
            numJacobians++;
        Hs.reserve(numJacobians);
        // the returned error is a scalar
        gtsam::Vector errorVec = gtsam::Vector::Zero(1);

        // --- Read calibration values once (before pose loop) ---
        const gtsam::Pose3 imu_T_lidar =
            extrinsicKey_ && values.exists(*extrinsicKey_) ? values.at<gtsam::Pose3>(*extrinsicKey_) : imu_T_lidar_;
        const double dt = dtKey_ && values.exists(*dtKey_) ? values.at<gtsam::Vector1>(*dtKey_)(0) : 0.0;

        // accumulators for calibration Jacobians (summed across all keyframes)
        gtsam::Matrix H_dt_accum = gtsam::Matrix::Zero(1, 1);
        gtsam::Matrix H_ext_accum = gtsam::Matrix::Zero(1, 6);

        // World pose of the IMU per key at the current values, with the temporal extrapolation applied.
        // Keys without a value (marginalization: the value was removed but the key is still present) are skipped.
        std::map<gtsam::Key, gtsam::Pose3> w_T_imu_ext_map;
        for (size_t i = 0; i < numPoseKeys_; ++i)
        {
            const gtsam::Key &key = keys()[i];
            if (!values.exists(key))
                continue;
            gtsam::Pose3 w_T_imu_ext = values.at<gtsam::Pose3>(key);
            if (dtKey_ && keyframeTwists_.count(key))
            {
                const auto &[omega_k, v_k] = keyframeTwists_.at(key);
                w_T_imu_ext = w_T_imu_ext * gtsam::Pose3(gtsam::Rot3::Expmap(omega_k * dt), v_k * dt);
            }
            w_T_imu_ext_map.emplace(key, w_T_imu_ext);
        }

        // Refit the plane (center, normal) from the world points at the current values.
        // Same definition as planeFitCovariance: unweighted centroid and covariance, the normal is the
        // eigenvector of the smallest eigenvalue. The sign of the normal does not matter, as r_i enters
        // the error squared and the Jacobian as r_i * n^T.
        Eigen::Vector3d center = Eigen::Vector3d::Zero(), normal = Eigen::Vector3d::Zero();
        const bool planeValid = w_T_imu_ext_map.size() >= 3; // NOTE: 3 points as the minimum to fit a plane
        if (planeValid)
        {
            std::vector<Eigen::Vector3d> worldPoints;
            worldPoints.reserve(w_T_imu_ext_map.size());
            for (const auto &[key, w_T_imu_ext] : w_T_imu_ext_map)
                worldPoints.push_back(
                    w_T_imu_ext.compose(imu_T_lidar).transformFrom(gtsam::Point3(lidar_points_.at(key))));
            for (const auto &p : worldPoints)
                center += p;
            center /= static_cast<double>(worldPoints.size());
            Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
            for (const auto &p : worldPoints)
                cov += (p - center) * (p - center).transpose();
            cov /= static_cast<double>(worldPoints.size());
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
            normal = eig.eigenvectors().col(0).normalized();
        }

        // --- pose loop: iterate only over pose keys [0, numPoseKeys_) ---
        for (size_t i = 0; i < numPoseKeys_; ++i)
        {
            const gtsam::Key &key = keys()[i];
            const auto itPose = w_T_imu_ext_map.find(key);
            if (itPose == w_T_imu_ext_map.end() || !planeValid)
            {
                // no value, or too few points to define a plane: no constraint from this key
                Hs.push_back(gtsam::Matrix16::Zero());
                continue;
            }
            const gtsam::Pose3 &w_T_imu_ext = itPose->second;
            // the plane cluster point associated with this key
            const Eigen::Vector3d &lidar_point = lidar_points_.at(key);

            // accumulator for Jacobian terms
            gtsam::Matrix16 Hx = gtsam::Matrix16::Zero();
            // Compute error and Jacobian for this keyframes point.
            // Transform point from lidar frame to world frame
            const gtsam::Point3 l_p(lidar_point), w_p = w_T_imu_ext.compose(imu_T_lidar).transformFrom(l_p);
            // Point-to-plane distance (signed)
            const double r_i = normal.dot(w_p - center);
            errorVec(0) += std::pow(r_i, 2);
            const Eigen::Matrix<double, 1, 3> nT = normal.transpose();
            const Eigen::Matrix3d i_R_l = imu_T_lidar.rotation().matrix(), w_R_i = w_T_imu_ext.rotation().matrix();
            const gtsam::Point3 i_t_l = imu_T_lidar.translation();
            Hx.head<3>() = 2 * meanFactor * r_i * -nT * w_R_i * gtsam::skewSymmetric(i_R_l * l_p + i_t_l);
            Hx.tail<3>() = 2 * meanFactor * r_i * nT * w_R_i;
            Hs.push_back(Hx);
            // LiDAR-to-IMU temporal calibration jacobian
            if (dtKey_ && keyframeTwists_.count(key))
            {
                const auto &[omega_k, v_k] = keyframeTwists_.at(key);
                const Eigen::Matrix3d omega_skew_k = gtsam::skewSymmetric(omega_k),
                                      // short-hand expression for body rate in world frame
                                      // d(w_R_i)d(t) = w_R_i * omega_skew
                                      // this should be in the jacobian derivation docs
                    ohm = w_R_i * omega_skew_k;
                // velocity of the LiDAR point in the world frame from temporal extrapolation
                // this should b e in the jacobian derivation docs
                const Eigen::Vector3d phi = ohm * i_R_l * l_p + ohm * i_t_l + w_R_i * v_k;
                H_dt_accum += 2 * meanFactor * r_i * nT * phi;
            }
            // IMU-to-LiDAR extrinsic calibration jacobian
            if (extrinsicKey_)
            {
                const Eigen::Matrix3d w_R_l = w_R_i * i_R_l;
                H_ext_accum.block<1, 3>(0, 0) -= 2 * meanFactor * r_i * nT * w_R_l * gtsam::skewSymmetric(l_p);
                H_ext_accum.block<1, 3>(0, 3) += 2 * meanFactor * r_i * nT * w_R_l;
            }
        }
        errorVec *= meanFactor;

        // --- Append calibration Jacobians after pose loop ---
        if (dtKey_)
            Hs.push_back(H_dt_accum);
        if (extrinsicKey_)
            Hs.push_back(H_ext_accum);

        return {errorVec, Hs};
    }

    PointToPlaneFactor::ErrorDiagnostic PointToPlaneFactor::evaluateErrorDiagnostic(const gtsam::Values &values) const
    {
        if (isInvalid_)
        {
            throw std::runtime_error("Attempting to evaluate an invalid PointToPlaneFactor.");
        }
        const gtsam::Vector errorVec = computeErrorAndJacobians(values).first;
        if (const auto robust = boost::dynamic_pointer_cast<gtsam::noiseModel::Robust>(adaptiveNoiseModel_))
        {
            const double squaredDist = robust->noise()->squaredMahalanobisDistance(errorVec);
            // same weight as Robust::WhitenSystem in linearize(): the kernel at the norm of the whitened residual
            return {0.5 * squaredDist, robust->robust()->weight(std::sqrt(squaredDist))};
        }
        return {0.5 * adaptiveNoiseModel_->squaredMahalanobisDistance(errorVec), 1.0};
    }

    gtsam::NonlinearFactor::shared_ptr PointToPlaneFactor::clone() const
    {
        return boost::make_shared<PointToPlaneFactor>(gtsam::KeyVector(keys().begin(), keys().begin() + numPoseKeys_),
                                                      imu_T_lidar_, lidar_points_, noiseModel(), clusterId_, dtKey_,
                                                      extrinsicKey_, keyframeTwists_);
    }

    void PointToPlaneFactor::print(const std::string &s, const gtsam::KeyFormatter &keyFormatter) const
    {
        std::cout << s << "PointToPlaneFactor (cluster id: " << clusterId_ << ") connecting keys: ";
        for (const auto &key : keys())
        {
            std::cout << keyFormatter(key) << " ";
        }
        std::cout << "\n\tCluster Id: " << clusterId_ << "\n"
                  << "\tTotal points: " << lidar_points_.size() << "\n"
                  << "\tNoise model: ";
        adaptiveNoiseModel_->print("");
    }

    gtsam::LinearContainerFactor::shared_ptr
    PointToPlaneFactor::createMarginalizationFactor(const gtsam::Values &values,
                                                    const gtsam::Key &keyToMarginalize) const
    {
        // NOTE: keyToMarginalize is always a pose key X(k). Calibration Jacobian
        // entries (for T(0)/E(0)) in Hs are simply ignored here — only the
        // Jacobian for the marginalized pose key is extracted.
        auto [r, Hs] = computeErrorAndJacobians(values);
        // need to flip the same way as in linearize() to build the system
        // H * dx = -r
        gtsam::Vector b = -r;
        adaptiveNoiseModel_->WhitenSystem(Hs, b);
        gtsam::Matrix H = gtsam::Matrix16::Zero();
        for (size_t i = 0; i < Hs.size(); ++i)
            if (keys()[i] == keyToMarginalize)
            {
                H = Hs[i];
                break;
            }
        gtsam::JacobianFactor::shared_ptr J = boost::make_shared<gtsam::JacobianFactor>(keyToMarginalize, H, b);
        return boost::make_shared<gtsam::LinearContainerFactor>(J, values);
    }

} // namespace mapping
