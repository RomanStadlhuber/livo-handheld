/// @file
/// @ingroup benchmarking
#include <mapping/States.hpp>
#include <mapping/backend/Smoother.hpp>
#include <mapping/benchmarking/LinearSystemExport.hpp>
#include <mapping/factors/PointToPlaneFactor.hpp>

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianFactor.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/navigation/CombinedImuFactor.h>

#include <npy.hpp>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>
#include <system_error>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace mapping
{
    namespace benchmarking
    {
        namespace
        {
            using RowMajorMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
            using RowMajorMatrix4 = Eigen::Matrix<double, 4, 4, Eigen::RowMajor>;

            /// @brief Group of a factor, also its index in the first axis of `H.npy` and `eta.npy`.
            /// @details Add a new group before `Count`. The analysis script reads the groups by index.
            enum class FactorGroup : std::size_t
            {
                Lidar = 0, ///< `PointToPlaneFactor`
                Imu = 1,   ///< `CombinedImuFactor`
                Other = 2, ///< all other factors, e.g. priors
                Count      ///< number of groups
            };

            constexpr std::size_t kNumGroups = static_cast<std::size_t>(FactorGroup::Count);

            /// @brief Group of a factor: LiDAR, IMU, prior/other.
            FactorGroup groupOf(const gtsam::NonlinearFactor &factor)
            {
                if (dynamic_cast<const PointToPlaneFactor *>(&factor))
                    return FactorGroup::Lidar;
                if (dynamic_cast<const gtsam::CombinedImuFactor *>(&factor))
                    return FactorGroup::Imu;
                return FactorGroup::Other;
            }

            /// @brief Position of one variable in the stacked system.
            struct Block
            {
                Eigen::Index start;
                Eigen::Index dim;
            };

            /// @brief The keyframes of the window and the layout of their variables.
            struct Layout
            {
                std::vector<int64_t> keyframes;
                std::map<gtsam::Key, Block> blocks;
                Eigen::Index size = 0;
            };

            /// @brief Read the keyframes from `theta`, throws if the window has other variables.
            Layout buildLayout(const gtsam::Values &theta)
            {
                std::set<uint64_t> poses, velocities, biases;
                for (const gtsam::Key key : theta.keys())
                {
                    const gtsam::Symbol symbol(key);
                    if (key == X(symbol.index()))
                        poses.insert(symbol.index());
                    else if (key == V(symbol.index()))
                        velocities.insert(symbol.index());
                    else if (key == B(symbol.index()))
                        biases.insert(symbol.index());
                    else
                        throw std::runtime_error("unexpected variable " + gtsam::DefaultKeyFormatter(key));
                }
                if (poses.empty() || poses != velocities || poses != biases)
                    throw std::runtime_error("poses, velocities and biases do not cover the same keyframes");

                Layout layout;
                const Eigen::Index K = static_cast<Eigen::Index>(poses.size());
                layout.size = 15 * K;
                for (const uint64_t idx : poses) // sorted by index
                {
                    const Eigen::Index k = static_cast<Eigen::Index>(layout.keyframes.size());
                    layout.blocks[X(idx)] = {6 * k, 6};
                    layout.blocks[V(idx)] = {6 * K + 3 * k, 3};
                    layout.blocks[B(idx)] = {9 * K + 6 * k, 6};
                    layout.keyframes.push_back(static_cast<int64_t>(idx));
                }
                return layout;
            }

            /// @brief Add the information matrix and vector of a linearized factor to the blocks of its variables.
            void addFactor(const gtsam::GaussianFactor &factor, const Layout &layout, Eigen::Ref<RowMajorMatrix> H,
                           Eigen::Ref<Eigen::VectorXd> eta)
            {
                // one entry per key of the factor: start in the factor and the block in the stacked system
                std::vector<std::pair<Eigen::Index, Block>> terms;
                Eigen::Index dimFactor = 0;
                for (auto it = factor.begin(); it != factor.end(); ++it)
                {
                    const auto block = layout.blocks.find(*it);
                    if (block == layout.blocks.end())
                        throw std::runtime_error("factor uses unknown variable " + gtsam::DefaultKeyFormatter(*it));
                    if (factor.getDim(it) != block->second.dim)
                        throw std::runtime_error("unexpected dimension of " + gtsam::DefaultKeyFormatter(*it));
                    terms.emplace_back(dimFactor, block->second);
                    dimFactor += block->second.dim;
                }
                // [A^T A, A^T b; b^T A, b^T b]
                const gtsam::Matrix information = factor.augmentedInformation();
                if (information.rows() != dimFactor + 1 || information.cols() != dimFactor + 1)
                    throw std::runtime_error("unexpected size of the augmented information matrix");
                for (const auto &[row, blockRow] : terms)
                {
                    eta.segment(blockRow.start, blockRow.dim) += information.block(row, dimFactor, blockRow.dim, 1);
                    for (const auto &[col, blockCol] : terms)
                        H.block(blockRow.start, blockCol.start, blockRow.dim, blockCol.dim) +=
                            information.block(row, col, blockRow.dim, blockCol.dim);
                }
            }

            /// @brief Write an array in C order, throws if the file is not complete.
            template <typename Scalar>
            void writeArray(const fs::path &path, const std::vector<Scalar> &data, const npy::shape_t &shape)
            {
                std::size_t size = 1;
                for (const auto dim : shape)
                    size *= static_cast<std::size_t>(dim);
                if (size != data.size())
                    throw std::runtime_error("shape does not match the data of '" + path.string() + "'");
                std::ofstream file(path, std::ios::binary);
                if (!file)
                    throw std::runtime_error("failed to open '" + path.string() + "'");
                npy::write_npy(file, npy::npy_data_ptr<Scalar>{data.data(), shape, /*fortran_order=*/false});
                if (!file)
                    throw std::runtime_error("failed to write '" + path.string() + "'");
                file.close();
                if (!file)
                    throw std::runtime_error("failed to close '" + path.string() + "'");
            }

            /// @brief Append the 4x4 matrix of a pose in row order.
            void appendPose(std::vector<double> &out, const gtsam::Pose3 &pose)
            {
                const RowMajorMatrix4 matrix = pose.matrix();
                out.insert(out.end(), matrix.data(), matrix.data() + matrix.size());
            }
        } // namespace

        void exportLinearSystem(const std::string &dir, uint32_t idxKeyframe, const States &states,
                                const Smoother &smoother)
        {
            const gtsam::Values &theta = smoother.getLinearizationPoint();
            const gtsam::Values &estimate = states.getSmootherEstimate();
            const gtsam::VectorValues &delta = smoother.getDelta();
            const Layout layout = buildLayout(theta);
            const std::size_t K = layout.keyframes.size(), N = static_cast<std::size_t>(layout.size);

            // sum the linearized factors per group
            std::vector<double> dataH(kNumGroups * N * N, 0.0), dataEta(kNumGroups * N, 0.0);
            for (const gtsam::NonlinearFactor::shared_ptr &factor : smoother.getFactors())
            {
                if (!factor)
                    continue; // empty slot of a removed factor
                const gtsam::GaussianFactor::shared_ptr linearized = factor->linearize(theta);
                if (!linearized)
                    throw std::runtime_error("a factor has no linearization");
                const auto group = static_cast<std::size_t>(groupOf(*factor));
                addFactor(*linearized, layout,
                          Eigen::Map<RowMajorMatrix>(dataH.data() + group * N * N, layout.size, layout.size),
                          Eigen::Map<Eigen::VectorXd>(dataEta.data() + group * N, layout.size));
            }

            std::vector<double> dataDelta(N, 0.0);
            for (const auto &[key, block] : layout.blocks)
            {
                const gtsam::Vector &value = delta.at(key);
                if (value.size() != block.dim)
                    throw std::runtime_error("unexpected delta dimension of " + gtsam::DefaultKeyFormatter(key));
                Eigen::Map<Eigen::VectorXd>(dataDelta.data() + block.start, block.dim) = value;
            }

            std::vector<double> thetaPose, thetaVel, estimatePose, timestamps;
            for (const int64_t idx : layout.keyframes)
            {
                appendPose(thetaPose, theta.at<gtsam::Pose3>(X(idx)));
                appendPose(estimatePose, estimate.at<gtsam::Pose3>(X(idx)));
                const gtsam::Vector3 velocity = theta.at<gtsam::Vector3>(V(idx));
                thetaVel.insert(thetaVel.end(), velocity.data(), velocity.data() + velocity.size());
                timestamps.push_back(states.getKeyframeTimestamps().at(static_cast<uint32_t>(idx)));
            }

            char name[16];
            std::snprintf(name, sizeof(name), "%06u", static_cast<unsigned int>(idxKeyframe));
            const fs::path target = fs::path(dir) / name, tmp = fs::path(dir) / (std::string(name) + ".tmp");
            try
            {
                fs::create_directories(tmp);
                writeArray(tmp / "H.npy", dataH, {kNumGroups, N, N});
                writeArray(tmp / "eta.npy", dataEta, {kNumGroups, N});
                writeArray(tmp / "delta.npy", dataDelta, {N});
                writeArray(tmp / "theta_pose.npy", thetaPose, {K, 4, 4});
                writeArray(tmp / "theta_vel.npy", thetaVel, {K, 3});
                writeArray(tmp / "estimate_pose.npy", estimatePose, {K, 4, 4});
                writeArray(tmp / "keyframes.npy", layout.keyframes, {K});
                writeArray(tmp / "timestamps.npy", timestamps, {K});
                fs::rename(tmp, target);
            }
            catch (...)
            {
                std::error_code ec;
                fs::remove_all(tmp, ec);
                throw;
            }
        }
    } // namespace benchmarking
} // namespace mapping
