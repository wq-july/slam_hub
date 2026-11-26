#include "modules/map/plane_refinement.hpp"

#include <ceres/ceres.h>
#include <ceres/normal_prior.h>
#include <ceres/rotation.h>
#include <glog/logging.h>
#include <pcl/common/transforms.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>

#include "modules/map/display_map.hpp"

namespace SLAM::Localization {
namespace {
using Voxel = std::array<int64_t, 3>;
using Correction = Eigen::Matrix<double, 6, 1>;
// 布尔值标记回环配对，相邻配对提供局部一致性约束。
using PosePairs = std::map<std::pair<size_t, size_t>, bool>;
using Cloud = PointCloud::PclCloud;

struct Scan {
  Eigen::Isometry3d pose;
  std::shared_ptr<const Cloud> cloud;
};

struct Patch {
  Eigen::Vector3d center, normal;
  Eigen::Matrix3d spread;
};

using Grid = std::map<Voxel, Patch>;

struct Match {
  size_t a, b;
  Patch first, second;
  bool loop, held_out;
  double weight;
  double voxel_size;
};

bool HeldOut(const Eigen::Vector3d& point) {
  // 一个留出块覆盖多个粗层体素，细层仍按原始世界坐标排除其点。
  const int64_t x = std::floor(point.x() / 4.);
  const int64_t y = std::floor(point.y() / 4.);
  return (x + 3 * y) % 5 == 0;
}

double NormalMatchDistance(double size) { return std::min(.36 * size, .72); }

Grid ExtractPlanes(const Scan& scan, double size, const Scan* reference) {
  if (!scan.cloud) return {};
  struct Moments {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d outer = Eigen::Matrix3d::Zero();
    int count = 0;
  };
  std::map<Voxel, Moments> cells;
  for (const auto& point : *scan.cloud) {
    const Eigen::Vector3d xyz = point.getVector3fMap().cast<double>();
    const Eigen::Vector3d local = scan.pose.linear() * xyz;
    const Eigen::Array3d index =
        ((local + scan.pose.translation()).array() / size).floor();
    if (!index.isFinite().all() || (index.abs() >= 1e12).any()) continue;
    if (reference && HeldOut(reference->pose * xyz)) continue;
    auto& cell =
        cells[{int64_t(index.x()), int64_t(index.y()), int64_t(index.z())}];
    cell.sum += local;
    cell.outer.noalias() += local * local.transpose();
    ++cell.count;
  }
  Grid planes;
  for (const auto& [key, cell] : cells) {
    if (cell.count < 7) continue;
    const Eigen::Vector3d center = cell.sum / cell.count;
    const Eigen::Matrix3d covariance =
        cell.outer / cell.count - center * center.transpose();
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance);
    if (eig.info() != Eigen::Success ||
        eig.eigenvalues()[1] < .012 * size * size ||
        eig.eigenvalues()[0] > .12 * eig.eigenvalues()[1])
      continue;
    planes.emplace(
        key, Patch{center, eig.eigenvectors().col(0),
                   eig.eigenvectors() *
                       eig.eigenvalues().cwiseMax(0).cwiseSqrt().asDiagonal()});
  }
  return planes;
}

Grid::const_iterator FindPlane(const Grid& target, const Voxel& key,
                               const Patch& patch,
                               const Eigen::Vector3d& offset, double size) {
  auto best = target.end();
  double best_score = std::numeric_limits<double>::infinity();
  for (int x = -1; x <= 1; ++x)
    for (int y = -1; y <= 1; ++y)
      for (int z = -1; z <= 1; ++z) {
        auto it = target.find({key[0] + x, key[1] + y, key[2] + z});
        if (it == target.end() ||
            std::abs(patch.normal.dot(it->second.normal)) < .95)
          continue;
        const Eigen::Vector3d delta = offset + it->second.center - patch.center;
        if (delta.squaredNorm() > size * size) continue;
        const double separation =
            std::max(std::abs(patch.normal.dot(delta)),
                     std::abs(it->second.normal.dot(delta)));
        if (separation > NormalMatchDistance(size)) continue;
        const double score = delta.squaredNorm() + 4 * separation * separation;
        if (score >= best_score) continue;
        best = it;
        best_score = score;
      }
  return best;
}

std::vector<Match> MatchPlanes(const std::vector<Scan>& scans,
                               const PosePairs& pairs, double size,
                               bool keyframes,
                               const std::vector<Scan>* reference = nullptr) {
  std::vector<Match> matches;
  std::vector<std::optional<Grid>> grids(scans.size());
  for (const auto& [pair, loop] : pairs) {
    const auto [a, b] = pair;
    if (!grids[a])
      grids[a] =
          ExtractPlanes(scans[a], size, reference ? &(*reference)[a] : nullptr);
    if (!grids[b])
      grids[b] =
          ExtractPlanes(scans[b], size, reference ? &(*reference)[b] : nullptr);
    const auto& first = *grids[a];
    const auto& second = *grids[b];
    const Eigen::Vector3d offset =
        scans[b].pose.translation() - scans[a].pose.translation();
    const auto start = matches.size();
    size_t training = 0, validation = 0;
    for (const auto& [key, patch] : first) {
      const auto other = FindPlane(second, key, patch, offset, size);
      if (other == second.end()) continue;
      const auto reverse =
          FindPlane(first, other->first, other->second, -offset, size);
      if (reverse == first.end() || reverse->first != key) continue;
      // 粗层体素和留出块的边界对齐。跨留出边界的配对也不用于训练。
      const bool held_out =
          !reference && HeldOut(patch.center + scans[a].pose.translation());
      if (!reference && held_out != HeldOut(other->second.center +
                                            scans[b].pose.translation()))
        continue;
      if (held_out)
        ++validation;
      else
        ++training;
      matches.push_back({a, b, patch, other->second, loop, held_out, 0., size});
    }
    if (training < (keyframes ? 5 : 8) ||
        (!reference && validation < (keyframes ? 1 : 3))) {
      matches.resize(start);
      continue;
    }
    // 同一对子图的观测相关，限制它们的总权重。
    const double weight = (loop ? 2.5 : .9) / std::sqrt(double(training));
    for (size_t i = start; i < matches.size(); ++i) matches[i].weight = weight;
  }
  return matches;
}

struct PlaneResidual {
  Patch patch;
  Eigen::Vector3d origin, normal, tangent, bitangent;
  double weight;

  template <typename T>
  bool operator()(const T* pose, const T* plane, T* out) const {
    const Eigen::Matrix<T, 3, 1> n =
        (normal.cast<T>() + plane[0] * tangent.cast<T>() +
         plane[1] * bitangent.cast<T>())
            .normalized();
    const auto rotated = [pose](const Eigen::Vector3d& v) {
      const Eigen::Matrix<T, 3, 1> point = v.cast<T>();
      Eigen::Matrix<T, 3, 1> result;
      ceres::AngleAxisRotatePoint(pose + 3, point.data(), result.data());
      return result;
    };
    out[0] =
        T(weight) * (n.dot(rotated(patch.center) + origin.cast<T>() +
                           Eigen::Map<const Eigen::Matrix<T, 3, 1>>(pose)) -
                     plane[2]);
    for (int i = 0; i < 3; ++i)
      out[i + 1] = T(weight) * n.dot(rotated(patch.spread.col(i)));
    return true;
  }
};

struct SmoothCorrection {
  Eigen::Vector3d baseline;
  template <typename T>
  bool operator()(const T* a, const T* b, T* residual) const {
    const Eigen::Matrix<T, 3, 1> previous = baseline.cast<T>();
    Eigen::Matrix<T, 3, 1> rotated;
    ceres::AngleAxisRotatePoint(a + 3, previous.data(), rotated.data());
    for (int i = 0; i < 3; ++i) {
      residual[i] = (b[i] - a[i] + previous[i] - rotated[i]) / T(.3);
      residual[i + 3] = (b[i + 3] - a[i + 3]) / T(.035);
    }
    return true;
  }
};

Eigen::Matrix3d Rotation(const Correction& delta) {
  const double angle = delta.tail<3>().norm();
  if (angle == 0.) return Eigen::Matrix3d::Identity();
  return Eigen::AngleAxisd(angle, delta.tail<3>() / angle).toRotationMatrix();
}

struct PlaneScore {
  double squared = 0.;
  size_t count = 0, covered = 0;
  double Rms() const { return count ? std::sqrt(squared / count) : 0.; }
  double Coverage() const { return count ? double(covered) / count : 0.; }
};

std::array<PlaneScore, 2> Score(const std::vector<Scan>& original,
                                const std::vector<Scan>& refined,
                                const std::vector<Match>& matches) {
  std::array<PlaneScore, 2> score;
  for (const auto& match : matches) {
    if (!match.held_out) continue;
    const Eigen::Matrix3d a = refined[match.a].pose.linear() *
                              original[match.a].pose.linear().transpose();
    const Eigen::Matrix3d b = refined[match.b].pose.linear() *
                              original[match.b].pose.linear().transpose();
    const Eigen::Vector3d delta =
        refined[match.a].pose.translation() + a * match.first.center -
        refined[match.b].pose.translation() - b * match.second.center;
    const Eigen::Matrix3d spread_a = a * match.first.spread,
                          spread_b = b * match.second.spread;
    const Eigen::Matrix3d covariance = .5 * (spread_a * spread_a.transpose() +
                                             spread_b * spread_b.transpose()) +
                                       .25 * delta * delta.transpose();
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance);
    if (eig.info() != Eigen::Success) continue;
    auto& result = score[match.loop];
    result.squared += std::max(0., eig.eigenvalues().x());
    result.covered += std::abs(eig.eigenvectors().col(0).dot(delta)) <=
                          NormalMatchDistance(match.voxel_size) &&
                      delta.norm() <= match.voxel_size;
    ++result.count;
  }
  return score;
}

bool SolvePlanes(std::vector<Scan>& scans, const PosePairs& pairs,
                 const std::vector<Match>& matches) {
  std::vector<Correction> corrections(scans.size(), Correction::Zero());
  std::vector<std::array<double, 3>> planes(matches.size());
  ceres::Problem problem;
  auto order = std::make_shared<ceres::ParameterBlockOrdering>();
  Correction prior;
  prior << 1. / .32, 1. / .32, 1. / .32, 1. / .025, 1. / .025, 1. / .035;
  const Eigen::Matrix<double, 6, 6> prior_matrix = prior.asDiagonal();
  for (auto& delta : corrections) {
    problem.AddResidualBlock(
        new ceres::NormalPrior(prior_matrix, Correction::Zero()), nullptr,
        delta.data());
    order->AddElementToGroup(delta.data(), 1);
    for (int i = 0; i < 6; ++i) {
      const double limit = i < 3 ? .55 : (i == 5 ? .07 : .04);
      problem.SetParameterLowerBound(delta.data(), i, -limit);
      problem.SetParameterUpperBound(delta.data(), i, limit);
    }
  }
  for (const auto& [pair, loop] : pairs) {
    if (loop || pair.second != pair.first + 1) continue;
    const auto [a, b] = pair;
    problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<SmoothCorrection, 6, 6, 6>(
            new SmoothCorrection{scans[b].pose.translation() -
                                 scans[a].pose.translation()}),
        nullptr, corrections[a].data(), corrections[b].data());
  }
  size_t constraints = 0;
  for (size_t i = 0; i < matches.size(); ++i) {
    const auto& m = matches[i];
    if (m.held_out) continue;
    const auto& a = scans[m.a].pose.translation();
    const auto& b = scans[m.b].pose.translation();
    const Eigen::Vector3d origin =
        .5 * (a + m.first.center + b + m.second.center);
    const double sign = m.first.normal.dot(m.second.normal) < 0. ? -1. : 1.;
    const Eigen::Vector3d normal =
        (m.first.normal + sign * m.second.normal).normalized();
    const Eigen::Vector3d tangent = normal.unitOrthogonal();
    const Eigen::Vector3d bitangent = normal.cross(tangent);
    auto add = [&](size_t scan, const Patch& patch, const Eigen::Vector3d& t) {
      using Cost = ceres::AutoDiffCostFunction<PlaneResidual, 4, 6, 3>;
      const double weight = m.weight / .12;
      problem.AddResidualBlock(
          new Cost(new PlaneResidual{patch, t - origin, normal, tangent,
                                     bitangent, weight}),
          new ceres::HuberLoss(.15 * weight), corrections[scan].data(),
          planes[i].data());
    };
    add(m.a, m.first, a);
    add(m.b, m.second, b);
    order->AddElementToGroup(planes[i].data(), 0);
    ++constraints;
  }
  if (!constraints) return false;
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::SPARSE_SCHUR;
  options.sparse_linear_algebra_library_type = ceres::EIGEN_SPARSE;
  options.linear_solver_ordering = std::move(order);
  options.max_num_iterations = 12;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  if (!summary.IsSolutionUsable() ||
      summary.final_cost >= summary.initial_cost ||
      !std::isfinite(summary.final_cost))
    return false;
  for (size_t i = 0; i < scans.size(); ++i) {
    if (!corrections[i].allFinite()) return false;
    scans[i].pose.translation() += corrections[i].head<3>();
    scans[i].pose.linear() = Rotation(corrections[i]) * scans[i].pose.linear();
  }
  return true;
}

bool RefineScans(std::vector<Scan>& scans, const PosePairs& pairs,
                 bool keyframes) {
  const auto original = scans;
  double coarse_size = 2.;
  auto coarse = MatchPlanes(original, pairs, coarse_size, keyframes);
  auto before = Score(original, original, coarse);
  if (keyframes && before[1].count < 8) {
    // 单帧点云较稀疏时扩大体素，留出空间块仍与粗体素对齐。
    coarse_size = 4.;
    coarse = MatchPlanes(original, pairs, coarse_size, keyframes);
    before = Score(original, original, coarse);
  }
  const char* stage = keyframes ? "keyframes" : "submaps";
  if (before[1].count < 8) {
    LOG(INFO) << "离线平面优化跳过: stage=" << stage
              << " loop_held_out=" << before[1].count;
    return false;
  }
  auto candidate = original;
  if (!SolvePlanes(candidate, pairs, coarse)) return false;
  const auto acceptable = [&before](const auto& score) {
    return score[0].count == before[0].count &&
           score[1].count == before[1].count &&
           score[1].Rms() + .0005 < before[1].Rms() &&
           score[1].Coverage() >= before[1].Coverage() - .02 &&
           score[0].Coverage() >= before[0].Coverage() - .02 &&
           score[0].Rms() <= before[0].Rms() * 1.08 + .003;
  };
  auto after = Score(original, candidate, coarse);
  const double fine_size = coarse_size > 2. ? 2. : 1.15;
  const auto fine =
      MatchPlanes(candidate, pairs, fine_size, keyframes, &original);
  auto fine_candidate = candidate;
  if (SolvePlanes(fine_candidate, pairs, fine)) {
    const auto score = Score(original, fine_candidate, coarse);
    if (acceptable(score) &&
        (!acceptable(after) || score[1].Rms() < after[1].Rms())) {
      candidate = std::move(fine_candidate);
      after = score;
    }
  }
  const bool accepted = acceptable(after);
  LOG(INFO) << "离线平面优化: stage=" << stage << " poses=" << scans.size()
            << " loop_held_out=" << before[1].count
            << " loop_rms_m=" << before[1].Rms() << " -> " << after[1].Rms()
            << " loop_coverage=" << before[1].Coverage() << " -> "
            << after[1].Coverage() << " adjacent_rms_m=" << before[0].Rms()
            << " -> " << after[0].Rms() << " accepted=" << accepted;
  if (accepted) scans = std::move(candidate);
  return accepted;
}

bool RefineKeyframes(SubmapGraph& graph, double voxel_size) {
  if (graph.keyframe_clouds.empty()) return false;
  std::vector<bool> revisited(graph.nodes.size());
  for (const auto& edge : graph.edges)
    revisited[edge.history] = revisited[edge.current] = true;
  std::vector<std::pair<size_t, size_t>> ranges(graph.nodes.size());
  std::vector<Scan> scans;
  PosePairs pairs;
  for (size_t i = 0; i < graph.nodes.size(); ++i) {
    const auto& node = graph.nodes[i];
    if (!revisited[i] || !node.keyframes || node.keyframes->empty() ||
        !std::all_of(node.keyframes->begin(), node.keyframes->end(),
                     [&](const auto& frame) {
                       return graph.keyframe_clouds.count(frame.timestamp) != 0;
                     }))
      continue;
    const size_t first = scans.size();
    for (const auto& frame : *node.keyframes) {
      for (size_t before =
               std::max(first, scans.size() > 2 ? scans.size() - 2 : 0);
           before < scans.size(); ++before)
        pairs[{before, scans.size()}] = false;
      scans.push_back({node.anchor * (Eigen::Translation3d(frame.position) *
                                      frame.orientation),
                       graph.keyframe_clouds.at(frame.timestamp)});
    }
    ranges[i] = {first, scans.size()};
    if (i > 0 && ranges[i - 1].first < ranges[i - 1].second)
      pairs[{ranges[i - 1].second - 1, first}] = false;
  }
  for (const auto& edge : graph.edges) {
    const auto [a0, a1] = ranges[edge.history];
    const auto [b0, b1] = ranges[edge.current];
    for (size_t a = a0; a < a1; ++a) {
      std::vector<std::pair<double, size_t>> nearby;
      for (size_t b = b0; b < b1; ++b) {
        const double distance =
            (scans[a].pose.translation() - scans[b].pose.translation()).norm();
        if (distance < 30.) nearby.emplace_back(distance, b);
      }
      std::sort(nearby.begin(), nearby.end());
      for (size_t j = 0; j < std::min<size_t>(3, nearby.size()); ++j)
        pairs[{a, nearby[j].second}] = true;
    }
  }
  const auto original = scans;
  if (!RefineScans(scans, pairs, true)) return false;
  size_t rebuilt = 0;
  for (size_t i = 0; i < ranges.size(); ++i) {
    const auto [begin, end] = ranges[i];
    if (begin == end) continue;
    auto& node = graph.nodes[i];
    if (std::equal(scans.begin() + begin, scans.begin() + end,
                   original.begin() + begin, [](const Scan& a, const Scan& b) {
                     return a.pose.isApprox(b.pose, 1e-9);
                   }))
      continue;
    auto poses = std::make_shared<std::vector<DisplayPose>>(*node.keyframes);
    DisplayMap local_map(voxel_size);
    const auto local_from_enu = node.anchor.inverse();
    for (size_t j = begin; j < end; ++j) {
      auto& frame = (*poses)[j - begin];
      const Eigen::Isometry3d local = local_from_enu * scans[j].pose;
      frame.position = local.translation();
      frame.orientation = Eigen::Quaterniond(local.linear()).normalized();
      Cloud transformed;
      pcl::transformPointCloud(*scans[j].cloud, transformed,
                               local.matrix().cast<float>().eval());
      local_map.SetFrame(frame.timestamp, transformed);
      local_map.CommitBefore(frame.timestamp + 1);
    }
    auto points = std::make_shared<const Cloud>(local_map.Snapshot());
    if (points->empty()) continue;
    node.points = std::move(points);
    node.keyframes = std::move(poses);
    ++rebuilt;
  }
  LOG(INFO) << "离线关键帧平面优化重建子图: count=" << rebuilt;
  return rebuilt != 0;
}
}  // namespace

bool RefineMapPlanes(SubmapGraph& graph, double submap_voxel_size) {
  if (graph.edges.empty()) return false;
  std::vector<Scan> scans;
  PosePairs pairs;
  for (const auto& node : graph.nodes) {
    if (!scans.empty()) pairs[{scans.size() - 1, scans.size()}] = false;
    scans.push_back({node.anchor, node.points});
  }
  for (const auto& edge : graph.edges)
    pairs[{edge.history, edge.current}] = true;
  const bool refined = RefineScans(scans, pairs, false);
  if (refined)
    for (size_t i = 0; i < scans.size(); ++i)
      graph.nodes[i].anchor = scans[i].pose;
  return RefineKeyframes(graph, submap_voxel_size) || refined;
}
}  // namespace SLAM::Localization
