#include "modules/loop_closure/loop_closure.hpp"

#include <ceres/ceres.h>
#include <ceres/normal_prior.h>
#include <glog/logging.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

namespace SLAM::Localization {
namespace {
using Cloud = PointCloud::PclCloud;
using Point = PointCloud::PointType;
using V4 = Eigen::Vector4d;

Eigen::Isometry3d Shift(const Eigen::Isometry3d& pose, const double* p) {
  auto out = pose;
  out.translation() += Eigen::Map<const Eigen::Vector3d>(p);
  out.linear() =
      Eigen::AngleAxisd(p[3], Eigen::Vector3d::UnitZ()).toRotationMatrix() *
      pose.linear();
  return out;
}

struct Relative {
  Eigen::Isometry3d a, b, measurement;
  Eigen::Matrix4d sqrt_information;
  bool operator()(const double* x, const double* y, double* out) const {
    const Eigen::Isometry3d delta = Shift(a, x).inverse() * Shift(b, y);
    const Eigen::Matrix3d rotation =
        measurement.linear().transpose() * delta.linear();
    V4 error;
    error << delta.translation() - measurement.translation(),
        std::atan2(rotation(1, 0), rotation(0, 0));
    Eigen::Map<V4> residual(out);
    residual = sqrt_information * error;
    return residual.allFinite();
  }
};

struct Absolute {
  Eigen::Isometry3d seed;
  Eigen::Vector3d point, measurement, sigma;
  bool operator()(const double* x, double* out) const {
    Eigen::Map<Eigen::Vector3d> residual(out);
    residual = (Shift(seed, x) * point - measurement).cwiseQuotient(sigma);
    return residual.allFinite();
  }
};

Cloud::Ptr Sample(const Cloud::ConstPtr& cloud, float leaf,
                  std::size_t max_points = 3500) {
  auto sampled = std::make_shared<Cloud>();
  pcl::VoxelGrid<Point> filter;
  filter.setLeafSize(leaf, leaf, leaf);
  filter.setInputCloud(cloud);
  filter.filter(*sampled);
  if (sampled->size() <= max_points) return sampled;
  auto bounded = std::make_shared<Cloud>();
  bounded->reserve(max_points);
  for (std::size_t i = 0; i < max_points; ++i)
    bounded->push_back((*sampled)[i * sampled->size() / max_points]);
  return bounded;
}

std::optional<Eigen::Isometry3d> Register(
    const Cloud::ConstPtr& source, const Cloud::ConstPtr& target,
    const Eigen::Isometry3d& seed, double max_distance, int iterations) {
  if (source->size() < 60 || target->size() < 60) return {};
  pcl::GeneralizedIterativeClosestPoint<Point, Point> registration;
  registration.setInputSource(source);
  registration.setInputTarget(target);
  registration.setMaximumIterations(iterations);
  registration.setMaxCorrespondenceDistance(max_distance);
  registration.setTransformationEpsilon(1e-5);
  Cloud aligned;
  registration.align(aligned, seed.matrix().cast<float>());
  const Eigen::Matrix4d transform = registration.getFinalTransformation().cast<double>();
  if (!registration.hasConverged() || !transform.allFinite()) return {};
  Eigen::Isometry3d relative = Eigen::Isometry3d::Identity();
  relative.linear() = Eigen::Quaterniond(transform.topLeftCorner<3, 3>())
                          .normalized().toRotationMatrix();
  relative.translation() = transform.topRightCorner<3, 1>();
  return relative;
}

// 点到平面信息用于验收几何退化，并保留不同方向上的约束强弱。
std::optional<Eigen::Matrix4d> RegistrationInformation(
    const Cloud::ConstPtr& source, const Cloud::Ptr& target,
    const Eigen::Isometry3d& relative, const Eigen::Vector3d& up,
    const MappingConfig& config, double& overlap, double& rms, bool adjacent = false) {
  auto aligned = std::make_shared<Cloud>();
  pcl::transformPointCloud(*source, *aligned, relative.matrix().cast<float>().eval());
  pcl::KdTreeFLANN<Point> target_index, source_index;
  target_index.setInputCloud(target);
  source_index.setInputCloud(aligned);
  const float max_distance = std::max(.6, 2 * config.submap_voxel_size_m);
  const float max_distance_sq = max_distance * max_distance;
  std::vector<int> indices;
  std::vector<float> distances;
  std::size_t matched = 0, planes = 0, reverse = 0;
  double squared_error = 0;
  Eigen::Matrix4d information = Eigen::Matrix4d::Zero();
  for (const auto& point : *aligned) {
    const int found = target_index.nearestKSearch(point, 8, indices, distances);
    if (!found || distances[0] > max_distance_sq) continue;
    ++matched;
    squared_error += distances[0];
    if (found < 8 || distances[7] > 9 * max_distance_sq) continue;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (int index : indices) mean += (*target)[index].getVector3fMap().cast<double>();
    mean /= found;
    Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
    for (int index : indices) {
      const Eigen::Vector3d offset =
          (*target)[index].getVector3fMap().cast<double>() - mean;
      scatter.noalias() += offset * offset.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(scatter);
    if (eig.info() != Eigen::Success || eig.eigenvalues()[1] < 1e-6 ||
        eig.eigenvalues()[0] > .2 * eig.eigenvalues()[1])
      continue;
    const Eigen::Vector3d normal = eig.eigenvectors().col(0);
    const Eigen::Vector3d offset =
        point.getVector3fMap().cast<double>() - relative.translation();
    V4 j;
    j << normal, normal.dot(up.cross(offset));
    information.noalias() += j * j.transpose();
    ++planes;
  }
  for (const auto& point : *target)
    if (source_index.nearestKSearch(point, 1, indices, distances) &&
        distances[0] <= max_distance_sq)
      ++reverse;
  overlap = std::min(double(matched) / aligned->size(), double(reverse) / target->size());
  rms = matched ? std::sqrt(squared_error / matched)
                : std::numeric_limits<double>::infinity();
  if (overlap < .30 || rms > .75 * max_distance || planes < 40) return {};

  const V4 scale(1, 1, 1, .2);  // 以 5 m 的旋转力臂比较各方向可观性。
  const Eigen::Matrix4d scaled =
      scale.asDiagonal() * information * scale.asDiagonal();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eig(scaled);
  if (eig.info() != Eigen::Success ||
      eig.eigenvalues()[0] < .002 * eig.eigenvalues()[3])
    return {};
  // 相邻子图配准替代里程计边，按有效支持提高权重，并限制相关点带来的置信度。
  const double support = adjacent ? std::min(16., planes / 20.) : 1.;
  const double error = std::max(.1, rms);
  Eigen::Matrix4d covariance =
      information.ldlt().solve(Eigen::Matrix4d::Identity()) * planes * error * error;
  covariance.diagonal().head<3>().array() += std::pow(config.relative_position_std_m, 2);
  covariance(3, 3) += std::pow(config.relative_yaw_std_rad, 2);
  covariance /= support;
  const Eigen::LLT<Eigen::Matrix4d> factor(covariance);
  if (factor.info() != Eigen::Success) return {};
  return factor.matrixL().solve(Eigen::Matrix4d::Identity()).eval();
}

std::optional<SubmapGraph::Edge> RefineRegistration(
    const SubmapGraph& graph, std::size_t history, std::size_t current,
    const Eigen::Isometry3d& seed, const MappingConfig& config, bool adjacent) {
  const auto& source = graph.nodes[current];
  const auto& target = graph.nodes[history];
  if (!source.points || !target.points || source.points->empty() || target.points->empty())
    return {};
  const double fine_leaf = config.submap_voxel_size_m;
  const double coarse_leaf = std::max(.5, fine_leaf);
  const double gate = std::max(.6, 2 * fine_leaf);
  const auto coarse = Register(Sample(source.points, coarse_leaf),
                               Sample(target.points, coarse_leaf), seed,
                               std::max(2 * gate, 1.5), 40);
  const auto fine_source = Sample(source.points, fine_leaf, 8000);
  const auto fine_target = Sample(target.points, fine_leaf, 8000);
  auto fine = Register(fine_source, fine_target, coarse.value_or(seed), gate, 50);
  if (!fine) return {};
  const Eigen::Vector3d up = target.anchor.linear().transpose() * Eigen::Vector3d::UnitZ();
  const Eigen::Matrix3d correction = fine->linear() * seed.linear().transpose();
  constexpr double kMaxTiltChange = .0872;  // 约 5 度。
  if ((fine->translation() - seed.translation()).norm() > 2 * gate ||
      (correction * up - up).norm() > kMaxTiltChange)
    return {};
  if (adjacent) {
    // 全局图只估计 yaw，验收时也保持两张子图原有的 roll 和 pitch。
    const Eigen::Matrix3d rotation = target.anchor.linear().transpose() * source.anchor.linear();
    const Eigen::Quaterniond q(fine->linear() * rotation.transpose());
    const double vertical = q.vec().dot(up);
    const double yaw = std::atan2(2 * q.w() * vertical, q.w() * q.w() - vertical * vertical);
    fine->linear() = Eigen::AngleAxisd(yaw, up) * rotation;
    if (Eigen::AngleAxisd(fine->linear() * seed.linear().transpose()).angle() > kMaxTiltChange)
      return {};
  }
  double old_overlap = 0, new_overlap = 0, old_rms = 0, new_rms = 0;
  RegistrationInformation(fine_source, fine_target, seed, up, config, old_overlap, old_rms);
  const auto information = RegistrationInformation(fine_source, fine_target,
      *fine, up, config, new_overlap, new_rms, adjacent);
  // 同一密度和距离门限下比较，并惩罚重叠减少。
  const auto score = [gate](double overlap, double rms) {
    return (1. - overlap) * gate * gate + (overlap > 0. ? overlap * rms * rms : 0.);
  };
  const double score_change = score(new_overlap, new_rms) - score(old_overlap, old_rms);
  const bool replace = information && score_change <= (adjacent ? 1e-6 : -1e-6);
  LOG(INFO) << (adjacent ? "最终相邻子图配准" : "最终回环配准")
            << " current=" << current + 1 << " history=" << history + 1
            << " overlap_before=" << old_overlap << " overlap_after=" << new_overlap
            << " rms_before_m=" << old_rms << " rms_after_m=" << new_rms
            << " replaced=" << replace;
  if (!replace) return {};
  return SubmapGraph::Edge{history, current, *fine, *information};
}
}  // namespace

LoopClosure::LoopClosure(const MappingConfig& config, Publish publish)
    : config_(config), publish_(std::move(publish)), thread_(&LoopClosure::Run, this) {}

LoopClosure::~LoopClosure() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  changed_.notify_one();
  thread_.join();
}

void LoopClosure::Request(SubmapGraph graph) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_ = std::move(graph);
  }
  changed_.notify_one();
}

void LoopClosure::Flush() {
  std::unique_lock<std::mutex> lock(mutex_);
  idle_.wait(lock, [this] { return !pending_ && !busy_; });
}

std::vector<SubmapGraph::Edge> LoopClosure::Edges(uint64_t generation) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (busy_ || pending_ || generation != generation_) return {};
  return edges_;
}

void LoopClosure::Run() {
  for (;;) {
    SubmapGraph graph;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      changed_.wait(lock, [this] { return stopping_ || pending_; });
      if (stopping_) return;
      graph = std::move(*pending_);
      pending_.reset();
      busy_ = true;
    }
    try {
      if (generation_ != graph.generation) {
        generation_ = graph.generation;
        next_sealed_ = 0;
        edges_.clear();
      }
      if (config_.loop_closure_enabled) Detect(graph);
      if (auto result = Optimize(graph, edges_, config_)) publish_(std::move(*result));
    } catch (const std::exception& error) {
      LOG(ERROR) << "子图后端任务失败: " << error.what();
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      busy_ = false;
    }
    idle_.notify_all();
  }
}

void LoopClosure::Detect(const SubmapGraph& graph) {
  const auto& nodes = graph.nodes;
  const auto radius = config_.loop_search_radius_m;
  // 最后一张子图仍在写入，回环只读取已封存的点云。
  while (next_sealed_ + 1 < nodes.size()) {
    const auto current = next_sealed_++;
    const auto& source = nodes[current];
    if (!source.points || source.loop_fixes.empty()) continue;
    std::vector<std::pair<double, std::size_t>> candidates;
    for (std::size_t history = 0; history + 1 < current && history < graph.first_active;
         ++history) {
      const auto& target = nodes[history];
      if (!target.points) continue;
      double best = std::numeric_limits<double>::infinity();
      for (const auto& now : source.loop_fixes) {
        for (const auto& old : target.loop_fixes) {
          if (now.time <= old.time || (now.time - old.time) * 1e-9 < config_.loop_min_time_s)
            continue;
          const Eigen::Vector3d delta = now.measurement - old.measurement;
          const Eigen::Vector3d variance =
              now.sigma.array().square() + old.sigma.array().square();
          if (delta.head<2>().norm() > radius ||
              std::abs(delta.z()) > std::min(4., .5 + 2.5 * std::sqrt(variance.z())))
            continue;
          const double score =
              (delta.head<2>().array().square() / (variance.head<2>().array() + 1.)).sum();
          if (score >= best || score > 9.) continue;
          const bool left = std::any_of(nodes.begin() + history + 1,
                                        nodes.begin() + current,
              [&](const auto& middle) {
                return std::any_of(middle.loop_fixes.begin(), middle.loop_fixes.end(),
                    [&](const auto& fix) {
                      return (fix.measurement - old.measurement).template head<2>().norm() >
                             2 * radius;
                    });
              });
          if (left) best = score;
        }
      }
      if (std::isfinite(best)) candidates.emplace_back(best, history);
    }
    if (candidates.empty()) continue;
    std::sort(candidates.begin(), candidates.end());
    const float leaf = std::max(.35, config_.submap_voxel_size_m);
    const auto sampled_source = Sample(source.points, leaf);
    if (sampled_source->size() < 60) continue;
    for (std::size_t i = 0; i < std::min<std::size_t>(candidates.size(), 3); ++i) {
      const auto history = candidates[i].second;
      const auto& target = nodes[history];
      const auto sampled_target = Sample(target.points, leaf);
      if (sampled_target->size() < 60) continue;
      const Eigen::Isometry3d seed = target.anchor.inverse() * source.anchor;
      const auto relative =
          Register(sampled_source, sampled_target, seed, std::min(4., radius), 30);
      const Eigen::Vector3d up = target.anchor.linear().transpose() * Eigen::Vector3d::UnitZ();
      double overlap = 0, rms = std::numeric_limits<double>::quiet_NaN();
      std::optional<Eigen::Matrix4d> information;
      if (relative && (relative->translation() - seed.translation()).norm() <= radius &&
          (relative->linear() * seed.linear().transpose() * up - up).norm() <= .0872)
        information = RegistrationInformation(sampled_source, sampled_target, *relative,
                                               up, config_, overlap, rms);
      LOG(INFO) << "子图回环配准 current=" << current + 1 << " history=" << history + 1
                << " overlap=" << overlap << " rms_m=" << rms
                << " accepted=" << bool(information);
      if (!information) continue;
      edges_.push_back({history, current, *relative, *information});
      break;
    }
  }
}

bool LoopClosure::Refine(SubmapGraph& graph, const MappingConfig& config) {
  if (graph.nodes.empty()) return false;
  std::size_t refined_loops = 0;
  for (auto& edge : graph.edges) {
    if (edge.history >= edge.current || edge.current >= graph.nodes.size())
      return false;
    if (auto fit = RefineRegistration(graph, edge.history, edge.current,
                                      edge.relative, config, false)) {
      edge = *fit;
      ++refined_loops;
    }
  }
  std::vector<std::optional<SubmapGraph::Edge>> adjacent(graph.nodes.size());
  std::size_t replaced_odometry = 0;
  for (std::size_t i = 1; i < graph.nodes.size(); ++i) {
    adjacent[i] = RefineRegistration(graph, i - 1, i, graph.nodes[i].from_previous,
                                     config, true);
    replaced_odometry += adjacent[i].has_value();
  }
  const auto result = Optimize(graph, graph.edges, config, adjacent);
  if (!result) return false;
  for (const auto& anchor : result->anchors) graph.nodes[anchor.index].anchor = anchor.after;
  LOG(INFO) << "最终全局优化: nodes=" << graph.nodes.size()
            << " loop_edges=" << graph.edges.size() << " refined_edges=" << refined_loops
            << " replaced_odometry_edges=" << replaced_odometry
            << " fallback_odometry_edges=" << graph.nodes.size() - 1 - replaced_odometry
            << " updated=" << result->anchors.size();
  return true;
}

std::optional<SubmapGraphResult> LoopClosure::Optimize(
    const SubmapGraph& graph, const std::vector<SubmapGraph::Edge>& edges,
    const MappingConfig& config,
    const std::vector<std::optional<SubmapGraph::Edge>>& adjacent) {
  const bool global = !adjacent.empty();
  const auto& nodes = graph.nodes;
  const auto free_count = global ? nodes.size() : graph.first_active;
  if (!free_count || (!global && free_count >= nodes.size())) return {};
  const auto start = std::chrono::steady_clock::now();
  std::vector<V4> parameters(nodes.size(), V4::Zero());
  ceres::Problem problem;
  for (auto& value : parameters) problem.AddParameterBlock(value.data(), 4);
  for (std::size_t i = free_count; i < parameters.size(); ++i)
    problem.SetParameterBlockConstant(parameters[i].data());
  if (global) {
    // 用软先验保留 ENU 基准，所有锚点都允许参与调整。
    const V4 weight(.5, .5, .3333333333333333, 1. / .17453292519943295);
    problem.AddResidualBlock(new ceres::NormalPrior(weight.asDiagonal().toDenseMatrix(),
                                                    V4::Zero()),
                             nullptr, parameters.front().data());
  }
  const auto add_relative = [&](std::size_t a, std::size_t b,
                                const Eigen::Isometry3d& measurement,
                                const Eigen::Matrix4d& sqrt_information) {
    problem.AddResidualBlock(
        new ceres::NumericDiffCostFunction<Relative, ceres::CENTRAL, 4, 4, 4>(
            new Relative{nodes[a].anchor, nodes[b].anchor, measurement, sqrt_information}),
        new ceres::HuberLoss(3), parameters[a].data(), parameters[b].data());
  };
  const V4 sigma(config.relative_position_std_m, config.relative_position_std_m,
                 config.relative_position_std_m, config.relative_yaw_std_rad);
  const Eigen::Matrix4d odometry_information = sigma.cwiseInverse().asDiagonal();
  for (std::size_t i = 1; i < nodes.size() && i <= free_count; ++i) {
    if (global && adjacent[i])
      add_relative(i - 1, i, adjacent[i]->relative, adjacent[i]->sqrt_information);
    else
      add_relative(i - 1, i, nodes[i].from_previous, odometry_information);
  }
  for (const auto& edge : edges)
    add_relative(edge.history, edge.current, edge.relative, edge.sqrt_information);
  for (std::size_t i = 0; i < free_count; ++i)
    for (const auto& fix : nodes[i].fixes)
      problem.AddResidualBlock(
          new ceres::NumericDiffCostFunction<Absolute, ceres::CENTRAL, 3, 4>(
              new Absolute{nodes[i].anchor, fix.local, fix.measurement, fix.sigma}),
          new ceres::HuberLoss(3), parameters[i].data());
  ceres::Solver::Options options;
  options.max_num_iterations = global ? 60 : 15;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  options.sparse_linear_algebra_library_type = ceres::EIGEN_SPARSE;
  options.num_threads = 1;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  if (!summary.IsSolutionUsable() || !std::isfinite(summary.final_cost) ||
      summary.final_cost > summary.initial_cost)
    return {};
  SubmapGraphResult result;
  result.generation = graph.generation;
  result.first_active = graph.first_active;
  result.loop_edges = edges.size();
  if (!global) {
    result.boundary = nodes[free_count].anchor;
    for (const auto& edge : edges)
      if (edge.current > free_count)
        result.fixed_loop_nodes.emplace_back(edge.current, nodes[edge.current].anchor);
  }
  for (std::size_t i = 0; i < free_count; ++i) {
    if (!parameters[i].allFinite()) return {};
    if (parameters[i].norm() < 1e-5) continue;
    result.anchors.push_back({i, nodes[i].anchor, Shift(nodes[i].anchor, parameters[i].data())});
  }
  if (!global && result.anchors.empty()) return {};
  LOG(INFO) << (global ? "最终子图图优化 nodes=" : "子图图优化 nodes=")
            << nodes.size() << " loop_edges=" << edges.size()
            << " updated=" << result.anchors.size() << " solve_ms="
            << std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now() - start).count();
  return result;
}
}  // namespace SLAM::Localization
