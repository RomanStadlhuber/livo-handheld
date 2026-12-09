/// @file
/// @ingroup helpers
#pragma once

#ifndef MAPPING_HELPERS_HPP_
#define MAPPING_HELPERS_HPP_

#include <mapping/types.hpp>

#include <gtsam/navigation/NavState.h>
#include <open3d/geometry/PointCloud.h>
#include <Eigen/Dense>

#include <algorithm>

namespace mapping
{
    /// @brief IOFormat for printing Eigen matrices row-by-row with bracket-wrapped rows.
    inline const Eigen::IOFormat MTX_FMT{Eigen::StreamPrecision, 0, "  ", "\n    ", "[", "]"};

    /// @ingroup helpers
    /// @brief Perform `gtsam::compose` on a `gtsam::NavState` object, essentially only composing
    /// the transforms while velocities remain unchanged.
    /// This is a convenience wrapper to keep instances of states `const`.
    inline gtsam::NavState NavStateCompose(gtsam::NavState navState, gtsam::Pose3 transform)
    {
        return gtsam::NavState{/*pose=*/navState.pose().compose(transform),
                               // NOTE: body-velocity in the world frame is unaffected by in-body frame change!
                               /*v=*/navState.velocity()};
    };

    /// @ingroup helpers
    /// @brief Convert LidarData to Open3D PointCloud (no undistortion).
    /// @param lidar_data The raw LiDAR scan, potentially undistorted.
    /// @param minPointDist Minimum point distance to include
    /// @param maxPointDist Maximum point distance to include
    /// @return an Open3D PointCloud, with scan timestamp info removed.
    inline open3d::geometry::PointCloud Scan2PCD(const std::shared_ptr<LidarData> &lidar_data, double minPointDist,
                                                 double maxPointDist)
    {
        open3d::geometry::PointCloud pcd;
        size_t point_num = lidar_data->points.size();
        pcd.points_.reserve(point_num);
        for (size_t i = 0; i < point_num; ++i)
        {
            const Eigen::Vector3d &pt = lidar_data->points[i];
            const double dist = pt.norm();
            if (dist < minPointDist || dist > maxPointDist)
                continue;
            pcd.points_.push_back(lidar_data->points[i]);
        }
        return pcd;
    }

    /// @ingroup helpers
    /// @brief Time of the last point in a LiDAR scan (sweep end).
    /// @param tScan The scan timestamp, i.e. the sweep start.
    /// @param scan The raw LiDAR scan with per-point time offsets relative to `tScan`.
    /// @return The sweep end time, or `tScan` if the LiDAR provides no point times.
    inline double scanEndTime(const double tScan, const LidarData &scan)
    {
        if (scan.offset_times.empty())
            return tScan;
        return tScan + *std::max_element(scan.offset_times.begin(), scan.offset_times.end());
    }

    /// @ingroup helpers
    /// @brief Fit a plane to a set of 3D points using SVD
    /// @param points Input points to fit the plane to
    /// @param planarityThreshold Maximum ratio σ₃/σ₂ for valid plane
    /// @param linearityThreshold Minimum ratio σ₂/σ₁ to reject collinear points
    /// @return Tuple of (isValid, planeNormal, planeCenter, planePoints) where:
    ///         - isValid: true if plane passes planarity and non-linearity checks
    ///         - planeNormal: fitted plane normal vector
    ///         - planeCenter: centroid of input points
    ///         - planePoints: Nx3 matrix of centered points (w_p - w_planeCenter)
    ///         - planeThickness: mean squared point-to-plane distance (lower is better)
    inline std::tuple<bool, Eigen::Vector3d, Eigen::Vector3d, Eigen::MatrixXd, double>
    planeFitSVD(const std::vector<Eigen::Vector3d> &points, double planarityThreshold = 0.1,
                double linearityThreshold = 0.5)
    {
        const size_t numPoints = points.size();

        // Compute centroid
        Eigen::Vector3d planeCenter = Eigen::Vector3d::Zero();
        for (const auto &pt : points)
            planeCenter += pt;
        planeCenter /= static_cast<double>(numPoints);

        // Build centered points matrix (Nx3)
        Eigen::MatrixXd planePoints(numPoints, 3);
        for (size_t i = 0; i < numPoints; ++i)
            planePoints.row(i) = (points[i] - planeCenter).transpose();

        // SVD to find plane normal (smallest singular vector)
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(planePoints, Eigen::ComputeThinV);
        Eigen::Vector3d planeNormal = svd.matrixV().col(2).normalized();

        // Get singular values: s1 >= s2 >= s3
        const Eigen::VectorXd singularValues = svd.singularValues();
        const double sigma1 = singularValues(0);
        const double sigma2 = singularValues(1);
        const double sigma3 = singularValues(2);

        // Check validity:
        // 1. Planarity: s3 / s2 <= threshold (points are flat, not a blob)
        // 2. Non-linearity: s2 / s1 >= threshold (points have 2D spread, not a line)
        const bool isPlanar = (sigma2 > 1e-10) && (sigma3 / sigma2) <= planarityThreshold;
        const bool notLinear = (sigma1 > 1e-10) && (sigma2 / sigma1) >= linearityThreshold;
        const bool isValid = isPlanar && notLinear;

        double planeThickness = 0.0;
        if (isValid)
        {
            // Compute plane thickness as mean squared point-to-plane distance
            for (size_t i = 0; i < numPoints; ++i)
            {
                const double pointToPlaneDist = std::abs(planeNormal.dot(planePoints.row(i)));
                planeThickness += std::pow(pointToPlaneDist, 2.0);
            }
            planeThickness /= static_cast<double>(numPoints);
        }

        return {isValid, planeNormal, planeCenter, planePoints, planeThickness};
    }

    /// @brief Fit a plane to a set of 3D points using eigen-decomposition of the covariance matrix
    /// @param points Input points to fit the plane to
    /// @param planarityThreshold Maximum ratio σ₃/σ₂ for valid plane
    /// @param linearityThreshold Minimum ratio σ₂/σ₁ to reject collinear points
    /// @return Tuple of (isValid, planeNormal, planeCenter, planePoints, planeThickness) where:
    ///         - isValid: true if plane passes planarity and non-linearity checks
    ///         - planeNormal: fitted plane normal vector
    ///         - planeCenter: centroid of input points
    ///         - planePoints: Nx3 matrix of centered points (w_p - w_planeCenter)
    ///         - planeThickness: mean squared point-to-plane distance (lower is better)
    inline std::tuple<bool, Eigen::Vector3d, Eigen::Vector3d, Eigen::MatrixXd, double>
    planeFitCovariance(const std::vector<Eigen::Vector3d> &points, double planarityThreshold = 0.1,
                       double linearityThreshold = 0.5)
    {
        const size_t n = points.size();

        // Centroid
        Eigen::Vector3d planeCenter = Eigen::Vector3d::Zero();
        for (const auto &pt : points)
            planeCenter += pt;
        planeCenter /= static_cast<double>(n);

        // Build 3x3 covariance matrix directly
        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        Eigen::MatrixXd planePoints(n, 3);
        for (size_t i = 0; i < n; ++i)
        {
            Eigen::Vector3d p = points[i] - planeCenter;
            planePoints.row(i) = p.transpose();
            cov += p * p.transpose();
        }
        cov /= static_cast<double>(n);

        // Symmetric eigen-decomposition (sorted ascending by default)
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
        // eigenvalues: e0 <= e1 <= e2  →  normal is eigenvector of smallest eigenvalue
        Eigen::Vector3d planeNormal = eig.eigenvectors().col(0).normalized();

        // Eigenvalues ≈ (σ_i / sqrt(n))²  — use sqrt for same ratio semantics
        const double s1 = std::sqrt(std::max(0.0, eig.eigenvalues()(2)));
        const double s2 = std::sqrt(std::max(0.0, eig.eigenvalues()(1)));
        const double s3 = std::sqrt(std::max(0.0, eig.eigenvalues()(0)));

        const bool isPlanar = (s2 > 1e-10) && (s3 / s2) <= planarityThreshold;
        const bool notLinear = (s1 > 1e-10) && (s2 / s1) >= linearityThreshold;
        const bool isValid = isPlanar && notLinear;

        double planeThickness = 0.0;
        if (isValid)
        {
            for (size_t i = 0; i < n; ++i)
            {
                double d = std::abs(planeNormal.dot(planePoints.row(i)));
                planeThickness += d * d;
            }
            planeThickness /= static_cast<double>(n);
        }

        return {isValid, planeNormal, planeCenter, planePoints, planeThickness};
    }

    /// @brief In-place modification to remove all points without color.
    /// @note Points where `colors_[i] == NO_COLOR` are removed, along with their position entry.
    /// If the pointcloud has no colors at all, all points are removed.
    /// @param ptrPcd
    inline void removeUncoloredPoints(std::shared_ptr<open3d::geometry::PointCloud> ptrPcd)
    {
        if (!ptrPcd->HasColors())
        {
            ptrPcd->points_.clear();
            return;
        }

        size_t writeIdx = 0;
        for (size_t i = 0; i < ptrPcd->colors_.size(); ++i)
        {
            if (ptrPcd->colors_[i] != NO_COLOR)
            {
                ptrPcd->points_[writeIdx] = ptrPcd->points_[i];
                ptrPcd->colors_[writeIdx] = ptrPcd->colors_[i];
                ++writeIdx;
            }
        }
        ptrPcd->points_.resize(writeIdx);
        ptrPcd->colors_.resize(writeIdx);
    }

    /// ---------------  Adaptive Voxelization PD Controller ---------------------

    /// @brief Eq. (2) in [Lee et. al, 2026](https://arxiv.org/html/2603.16273)
    inline double adaptiveVoxelizerInterpolation(const double &medianRangeAverage, const double &rangeSaturation,
                                                 const double &pow = 2)
    {
        return 1.0 - std::pow(1 - std::min(medianRangeAverage, rangeSaturation) / rangeSaturation, pow);
    }

} // namespace mapping

#endif // MAPPING_HELPERS_HPP_
