#include "modules/lidar/lidar_processor.hpp"

#include <pcl/filters/voxel_grid.h>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <map>

#include "modules/imu/preintegration.hpp"
namespace SLAM::Localization {
Eigen::Matrix3d GicpSqrtInformation(const Eigen::Matrix3d& a,
                                    const Eigen::Matrix3d& b, double sigma) {
  // 方向矩阵无物理单位：切向尺度取 0.5 m，另加独立测量噪声下限。
  Eigen::Matrix3d c = (a + b) * .25;
  c.diagonal().array() += sigma * sigma;
  Eigen::LLT<Eigen::Matrix3d> l(c);
  return l.matrixL().solve(Eigen::Matrix3d::Identity());
}
LidarProcessor::LidarProcessor(const LocalizationConfig& c)
    : config_(c), map_([&] {
        VoxelMapOptions options;
        options.max_points_per_voxel = c.mapping.max_points_per_voxel;
        options.max_points_per_leaf = c.mapping.max_points_per_leaf;
        return options;
      }()) {}
std::optional<LidarFrame> LidarProcessor::Prepare(
    std::shared_ptr<const PointCloud> raw, const std::vector<Imu>& imus,
    const SensorState& end) const {
  if (!raw || !raw->IsValid() || !raw->has_point_time ||
      end.timestamp_ != raw->meas_ts_ns)
    return {};
  uint64_t begin = end.timestamp_;
  std::vector<uint64_t> times;
  times.reserve(raw->cloud.size());
  for (double offset : raw->point_time_offsets_s) {
    long double t = static_cast<long double>(raw->meas_ts_ns) + offset * 1e9L;
    if (t < 0 || t > end.timestamp_ || t > INT64_MAX) return {};
    uint64_t ns = std::llround(t);
    times.push_back(ns);
    begin = std::min(begin, ns);
  }
  auto samples = SliceImu(imus, begin, end.timestamp_);
  if (samples.empty()) return {};
  PreintegratedImu integrated;
  if (!integrated.Integrate(
          samples, end.nominal_state_.bg(), end.nominal_state_.ba(),
          config_.lio.gyro_noise_floor, config_.lio.accel_noise_floor))
    return {};
  // 以帧末状态为锚，反求区间起始状态；用同一零偏重新生成整段轨迹。
  NominalState start = end.nominal_state_;
  const Eigen::Vector3d gravity = end.gravity_;
  auto q = start.q() * integrated.rotation.conjugate();
  start.set_q(q);
  start.set_v(end.nominal_state_.v() - gravity * integrated.dt -
              q * integrated.velocity);
  start.set_p(end.nominal_state_.p() - start.v() * integrated.dt -
              .5 * gravity * integrated.dt * integrated.dt -
              q * integrated.position);
  std::vector<NominalState> states{start};
  states.reserve(samples.size());
  for (size_t i = 1; i < samples.size(); ++i) {
    auto previous = states.back();
    double dt = (samples[i].meas_ts_ns - samples[i - 1].meas_ts_ns) * 1e-9;
    Eigen::Vector3d w = .5 * (samples[i - 1].gyr + samples[i].gyr) - start.bg();
    Eigen::Vector3d a = .5 * (samples[i - 1].acc + samples[i].acc) - start.ba();
    Eigen::Vector3d aw = (previous.q() * RotationExp(w * dt / 2)) * a + gravity;
    auto next = previous;
    next.set_p(previous.p() + previous.v() * dt + .5 * aw * dt * dt);
    next.set_v(previous.v() + aw * dt);
    next.set_q(previous.q() * RotationExp(w * dt));
    states.push_back(next);
  }
  PointCloud::PclCloud compensated;
  compensated.reserve(raw->cloud.size());
  const auto inv = end.nominal_state_.q().conjugate();
  for (size_t i = 0; i < times.size(); ++i) {
    auto right = std::lower_bound(
        samples.begin(), samples.end(), times[i],
        [](const Imu& i, uint64_t t) { return i.meas_ts_ns < t; });
    size_t j = right - samples.begin();
    NominalState s = states[j];
    if (right->meas_ts_ns != times[i] && j > 0) {
      double f = double(times[i] - samples[j - 1].meas_ts_ns) /
                 (samples[j].meas_ts_ns - samples[j - 1].meas_ts_ns);
      s.set_p(states[j - 1].p() + f * (states[j].p() - states[j - 1].p()));
      s.set_q(states[j - 1].q().slerp(f, states[j].q()));
    }
    Eigen::Vector3d p =
        inv * (s.q() * (config_.lidar_to_imu *
                        Eigen::Vector3d(raw->cloud[i].x, raw->cloud[i].y,
                                        raw->cloud[i].z)) +
               s.p() - end.nominal_state_.p());
    compensated.push_back(
        pcl::PointXYZI(p.x(), p.y(), p.z(), raw->cloud[i].intensity));
  }
  auto frame = BuildFrame(std::move(raw), compensated);
  if (frame) {
    frame->scan_begin = begin;
    frame->structural_gravity = StructuralGravity(config_.lio).Estimate(
        frame->points, end.nominal_state_.q().conjugate() * Eigen::Vector3d::UnitZ());
  }
  return frame;
}
std::optional<LidarFrame> LidarProcessor::PrepareStatic(
    std::shared_ptr<const PointCloud> raw, bool preserve_points) const {
  if (!raw || !raw->IsValid()) return {};
  PointCloud::PclCloud body_points;
  body_points.reserve(raw->cloud.size());
  for (const auto& point : raw->cloud) {
    const Eigen::Vector3d p =
        config_.lidar_to_imu * Eigen::Vector3d(point.x, point.y, point.z);
    if (!p.allFinite() || !std::isfinite(point.intensity)) continue;
    body_points.emplace_back(p.x(), p.y(), p.z(), point.intensity);
  }
  auto frame = BuildFrame(std::move(raw), body_points);
  if (frame && preserve_points)
    frame->full_reference =
        std::make_shared<const PointCloud::PclCloud>(std::move(body_points));
  return frame;
}
std::optional<LidarFrame> LidarProcessor::BuildFrame(
    std::shared_ptr<const PointCloud> raw,
    const PointCloud::PclCloud& body_points) const {
  pcl::VoxelGrid<PointCloud::PointType> grid;
  grid.setLeafSize(config_.lio.voxel_size_m, config_.lio.voxel_size_m,
                   config_.lio.voxel_size_m);
  grid.setInputCloud(body_points.makeShared());
  PointCloud::PclCloud filtered;
  grid.filter(filtered);
  VoxelMap local;
  local.Insert(filtered);
  LidarFrame frame;
  frame.timestamp = raw->meas_ts_ns;
  frame.scan_begin = frame.timestamp;
  frame.raw = std::move(raw);
  size_t stride =
      std::max<size_t>(1, (filtered.size() + config_.lio.max_points - 1) /
                              config_.lio.max_points);
  for (size_t i = 0; i < filtered.size(); i += stride) {
    auto c = local.EstimateCovariance(i + 1);
    if (c)
      frame.points.push_back(
          {Eigen::Vector3d(filtered[i].x, filtered[i].y, filtered[i].z),
           c->gicp_covariance, filtered[i].intensity});
  }
  if (frame.points.size() < config_.lio.min_matches) return {};
  return frame;
}
std::vector<GicpMatch> LidarProcessor::Match(const LidarFrame& f,
                                             const NominalState& s) const {
  std::vector<GicpMatch> out;
  const auto map_from_enu = enu_from_map_.inverse();
  const auto rotation = enu_from_map_.linear();
  for (const auto& p : f.points) {
    auto n = map_.NearestK(map_from_enu * (s.q() * p.position + s.p()), 1,
                           config_.lio.correspondence_distance_m);
    if (n.empty()) continue;
    auto c = map_.EstimateCovariance(n[0].point.id);
    if (c)
      out.push_back({p,
                     {enu_from_map_ * n[0].point.position,
                      rotation * c->gicp_covariance * rotation.transpose(),
                      n[0].point.intensity}});
  }
  return out;
}
std::vector<GicpMatch> LidarProcessor::MatchFrames(
    const LidarFrame& f, const NominalState& a, const LidarFrame& t,
    const NominalState& b) const {
  VoxelMap target;
  PointCloud::PclCloud points;
  for (const auto& p : t.points) {
    Eigen::Vector3d w = b.q() * p.position + b.p();
    points.push_back(pcl::PointXYZI(w.x(), w.y(), w.z(), p.intensity));
  }
  target.Insert(points);
  std::vector<GicpMatch> out;
  for (const auto& p : f.points) {
    auto n = target.NearestK(a.q() * p.position + a.p(), 1,
                             config_.lio.correspondence_distance_m);
    if (n.empty()) continue;
    size_t j = n[0].point.id - 1;
    out.push_back({p, t.points[j]});
  }
  return out;
}
bool LidarProcessor::Align(const LidarFrame& f, NominalState& s) const {
  for (int iteration = 0; iteration < 6; ++iteration) {
    auto matches = Match(f, s);
    if (matches.size() < config_.lio.min_matches) return false;
    Eigen::Matrix<double, 6, 6> h = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
    auto r = s.q().toRotationMatrix();
    for (const auto& m : matches) {
      auto w = GicpSqrtInformation(r * m.source.covariance * r.transpose(),
                                   m.target.covariance,
                                   config_.lio.geometry_sigma_m);
      Eigen::Vector3d error =
          w * (s.q() * m.source.position + s.p() - m.target.position);
      double weight =
          std::min(1., config_.lio.huber / std::max(error.norm(), 1e-12));
      Eigen::Matrix<double, 3, 6> j;
      j.leftCols<3>() = w;
      j.rightCols<3>() = -w * r * SkewMatrix(m.source.position);
      h.noalias() += weight * j.transpose() * j;
      b.noalias() -= weight * j.transpose() * error;
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es(h);
    if (es.info() != Eigen::Success ||
        es.eigenvalues()[0] < 1e-8 * es.eigenvalues()[5])
      return false;
    auto delta = h.ldlt().solve(b).eval();
    if (!delta.allFinite() || delta.head<3>().norm() > 2 ||
        delta.tail<3>().norm() > .5)
      return false;
    s.set_p(s.p() + delta.head<3>());
    s.set_q(s.q() * RotationExp(delta.tail<3>()));
    if (delta.norm() < 1e-4) break;
  }
  return true;
}
void LidarProcessor::Insert(const LidarFrame& f, const NominalState& s) {
  PointCloud::PclCloud cloud;
  const auto map_from_enu = enu_from_map_.inverse();
  auto insert = [&](const Eigen::Vector3d& position, float intensity) {
    const Eigen::Vector3d w = map_from_enu * (s.q() * position + s.p());
    // 地图容器保留全部输入；建图层抑制重复观测的密集插入，防止静止时无限增长。
    if (!map_.Empty() &&
        !map_.NearestK(w, 1, config_.lio.voxel_size_m * .5).empty()) return;
    cloud.emplace_back(w.x(), w.y(), w.z(), intensity);
  };
  if (f.full_reference) {
    cloud.reserve(f.full_reference->size());
    for (const auto& p : *f.full_reference)
      insert(Eigen::Vector3d(p.x, p.y, p.z), p.intensity);
  } else {
    cloud.reserve(f.points.size());
    for (const auto& p : f.points) insert(p.position, p.intensity);
  }
  map_.Insert(cloud);
  const Eigen::Vector3d p = map_from_enu * s.p();
  map_.Crop(
      p - Eigen::Vector3d(config_.lio.map_radius_m, config_.lio.map_radius_m,
                          config_.lio.map_height_m),
      p + Eigen::Vector3d(config_.lio.map_radius_m, config_.lio.map_radius_m,
                          config_.lio.map_height_m));
}
void LidarProcessor::Reset() {
  map_.Clear();
  enu_from_map_.setIdentity();
  ++pose_revision_;
}
void LidarProcessor::ApplyWorldCorrection(const Eigen::Isometry3d& correction) {
  if (!correction.matrix().allFinite() ||
      (correction.matrix() - Eigen::Matrix4d::Identity()).norm() < 1e-9)
    return;
  enu_from_map_ = correction * enu_from_map_;
  ++pose_revision_;
}
PointCloud::PclCloud LidarProcessor::MapSnapshot() const {
  auto cloud = map_.Snapshot();
  for (auto& p : cloud) {
    const Eigen::Vector3d world =
        enu_from_map_ * Eigen::Vector3d(p.x, p.y, p.z);
    p.x = world.x();
    p.y = world.y();
    p.z = world.z();
  }
  cloud.header.frame_id = "enu";
  return cloud;
}
Observation LidarProcessor::MakeObservation(const LidarFrame& f,
                                            const NominalState& s,
                                            const LocalMapView* view,
                                            double position_std_floor,
                                            double rotation_std_floor) const {
  Observation o;
  o.timestamp_ = f.timestamp;
  o.type_ = ObservationType::kLidar;
  struct Candidates {
    LidarSample source;
    std::vector<LidarSample> targets;
  };
  std::vector<Candidates> candidates;
  candidates.reserve(f.points.size());
  std::map<std::pair<uint64_t, uint64_t>, std::optional<LidarSample>> cached;
  const auto map_from_enu = enu_from_map_.inverse();
  const auto rotation = enu_from_map_.linear();
  for (const auto& source : f.points) {
    Candidates c{source, {}};
    // 捕获观测时刻的邻域，迭代/历史回放时重新选择对应点，禁止读取未来地图。
    const Eigen::Vector3d predicted = s.q() * source.position + s.p();
    if (view) {
      for (const auto& candidate :
           view->NearestK(predicted, 4, config_.lio.correspondence_distance_m)) {
        const auto& point = candidate.neighbor.point;
        auto [it, inserted] = cached.try_emplace(
            {candidate.submap_id, point.id});
        if (inserted)
          if (auto covariance = view->EstimateCovariance(point.position))
            it->second = LidarSample{point.position, covariance->gicp_covariance,
                                     point.intensity};
        if (it->second) c.targets.push_back(*it->second);
      }
    } else {
      for (const auto& n : map_.NearestK(map_from_enu * predicted, 4,
                                       config_.lio.correspondence_distance_m)) {
        auto [it, inserted] = cached.try_emplace({0, n.point.id});
        if (inserted)
          if (auto covariance = map_.EstimateCovariance(n.point.id))
            it->second = LidarSample{
                enu_from_map_ * n.point.position,
                rotation * covariance->gicp_covariance * rotation.transpose(),
                n.point.intensity};
        if (it->second) c.targets.push_back(*it->second);
      }
    }
    if (!c.targets.empty()) candidates.push_back(std::move(c));
  }
  if (candidates.size() < config_.lio.min_matches) return o;
  auto options = config_.lio;
  options.registration_position_std_m = std::max(
      options.registration_position_std_m, position_std_floor);
  options.registration_rotation_std_rad = std::max(
      options.registration_rotation_std_rad, rotation_std_floor);
  o.information_model_ =
      [candidates = std::move(candidates), options](
          const NominalState& s, Observation::Information& info) {
        auto r = s.q().toRotationMatrix();
        for (const auto& c : candidates) {
          const Eigen::Vector3d predicted = s.q() * c.source.position + s.p();
          const LidarSample* target = nullptr;
          double best = options.correspondence_distance_m *
                        options.correspondence_distance_m;
          for (const auto& t : c.targets) {
            const double distance = (predicted - t.position).squaredNorm();
            if (distance <= best) {
              best = distance;
              target = &t;
            }
          }
          if (!target) continue;
          auto w =
              GicpSqrtInformation(r * c.source.covariance * r.transpose(),
                                  target->covariance, options.geometry_sigma_m);
          Eigen::Vector3d error = w * (predicted - target->position);
          double weight =
              std::min(1., options.huber / std::max(error.norm(), 1e-12));
          Eigen::Matrix<double, 3, StateLayout::ErrorStateDim> j =
              Eigen::Matrix<double, 3, StateLayout::ErrorStateDim>::Zero();
          j.block<3, 3>(0, 0) = w;
          j.block<3, 3>(0, 6) = -w * r * SkewMatrix(c.source.position);
          info.matrix.noalias() += weight * j.transpose() * j;
          info.vector.noalias() -= weight * j.transpose() * error;
          info.cost += weight * error.squaredNorm();
          info.rows += 3;
        }
        if (info.rows < 3 * options.min_matches || !info.matrix.allFinite() ||
            !info.vector.allFinite())
          return false;
        // 消去所有点共享的帧级位姿扰动：I_eff = I - I(C^-1+I)^-1 I。
        // 不把同一幅地图产生的几千个残差误当作完全独立的绝对位姿观测。
        constexpr int indices[] = {0, 1, 2, 6, 7, 8};
        Eigen::Matrix<double, 6, 6> h;
        Eigen::Matrix<double, 6, 1> b, sigma;
        sigma.head<3>().setConstant(options.registration_position_std_m);
        sigma.tail<3>().setConstant(options.registration_rotation_std_rad);
        for (int i = 0; i < 6; ++i) {
          b[i] = info.vector[indices[i]];
          for (int j = 0; j < 6; ++j)
            h(i, j) = info.matrix(indices[i], indices[j]);
        }
        const Eigen::Matrix<double, 6, 6> hs = h * sigma.asDiagonal();
        Eigen::Matrix<double, 6, 6> normal = sigma.asDiagonal() * hs;
        normal.diagonal().array() += 1;
        Eigen::LLT<Eigen::Matrix<double, 6, 6>> factor(normal);
        if (factor.info() != Eigen::Success) return false;
        const auto weighted_b =
            factor.solve((sigma.asDiagonal() * b).eval()).eval();
        const Eigen::Matrix<double, 6, 1> effective_b = b - hs * weighted_b;
        Eigen::Matrix<double, 6, 6> effective_h =
            h - hs * factor.solve(hs.transpose());
        effective_h = (.5 * effective_h + .5 * effective_h.transpose()).eval();
        info.cost =
            std::max(0., info.cost - (sigma.asDiagonal() * b).dot(weighted_b));
        for (int i = 0; i < 6; ++i) {
          info.vector[indices[i]] = effective_b[i];
          for (int j = 0; j < 6; ++j)
            info.matrix(indices[i], indices[j]) = effective_h(i, j);
        }
        return info.matrix.allFinite() && info.vector.allFinite();
      };
  return o;
}

void RebaseLidarObservation(Observation& observation,
                            const Eigen::Isometry3d& current_from_source) {
  if (!observation.information_model_ ||
      (current_from_source.matrix() - Eigen::Matrix4d::Identity()).norm() <
          1e-9)
    return;
  const Eigen::Isometry3d source_from_current = current_from_source.inverse();
  Covariance jacobian = Covariance::Identity();
  jacobian.block<3, 3>(StateLayout::ErrorPosition, StateLayout::ErrorPosition) =
      source_from_current.linear();
  jacobian.block<3, 3>(StateLayout::ErrorVelocity, StateLayout::ErrorVelocity) =
      source_from_current.linear();
  observation.information_model_ =
      [model = std::move(observation.information_model_), source_from_current,
       jacobian](const NominalState& current, Observation::Information& info) {
        NominalState source = current;
        source.set_p(source_from_current * current.p());
        source.set_v(source_from_current.linear() * current.v());
        source.set_q(Eigen::Quaterniond(source_from_current.linear()) *
                     current.q());
        if (!model(source, info)) return false;
        info.matrix = (jacobian.transpose() * info.matrix * jacobian).eval();
        info.vector = (jacobian.transpose() * info.vector).eval();
        return true;
      };
}
}  // namespace SLAM::Localization
