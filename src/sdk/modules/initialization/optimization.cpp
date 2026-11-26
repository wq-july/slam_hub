#include "modules/initialization/optimization.hpp"

#include <ceres/ceres.h>
#include <ceres/covariance.h>
#include <glog/logging.h>

#include <algorithm>
#include <chrono>
#include <optional>
#include <utility>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include "modules/imu/preintegration.hpp"
namespace SLAM::Localization {
namespace {
// 窗口图尚无轮速因子，不增加无观测自由度；轮速参数交给滤波器估计。
static_assert(StateLayout::InertialErrorDim == 15);
using V15 = Eigen::Matrix<double, StateLayout::InertialErrorDim, 1>;
using P15 = Eigen::Matrix<double, StateLayout::InertialErrorDim,
                          StateLayout::InertialErrorDim>;
NominalState Decode(const NominalState& seed, const double* delta) {
  NominalState s = seed;
  ErrorState::ErrorVector error = ErrorState::ErrorVector::Zero();
  error.head<StateLayout::InertialErrorDim>() = Eigen::Map<const V15>(delta);
  s.InjectError(ErrorState(error));
  return s;
}
struct InertialResidual {
  NominalState a, b;
  PreintegratedImu pre;
  Eigen::Matrix<double, 9, 9> white;
  double gyro_walk, accel_walk;
  Eigen::Vector3d gravity;
  bool operator()(const double* x, const double* y, double* out) const {
    auto sa = Decode(a, x), sb = Decode(b, y);
    Eigen::Matrix<double, 6, 1> bias;
    bias << sa.bg() - pre.bg, sa.ba() - pre.ba;
    auto correction = (pre.bias_jacobian * bias).eval();
    Eigen::Matrix<double, 9, 1> e;
    const auto& g = gravity;
    auto inv = sa.q().conjugate();
    e << inv * (sb.p() - sa.p() - sa.v() * pre.dt - .5 * g * pre.dt * pre.dt) -
             pre.position - correction.head<3>(),
        inv * (sb.v() - sa.v() - g * pre.dt) - pre.velocity -
            correction.segment<3>(3),
        RotationLog(
            (pre.rotation * RotationExp(correction.tail<3>())).conjugate() *
            inv * sb.q());
    Eigen::Map<Eigen::Matrix<double, 15, 1>> r(out);
    r.head<9>() = white * e;
    r.segment<3>(9) = (sb.bg() - sa.bg()) / (gyro_walk * std::sqrt(pre.dt));
    r.tail<3>() = (sb.ba() - sa.ba()) / (accel_walk * std::sqrt(pre.dt));
    return r.allFinite();
  }
};
struct VelocitySeedResidual {
  NominalState base, seed;
  double std;
  bool operator()(const double* x, double* out) const {
    Eigen::Map<Eigen::Vector3d> residual(out);
    residual = (Decode(base, x).v() - seed.v()) / std;
    return residual.allFinite();
  }
};
struct StaticImuResidual {
  NominalState base;
  NominalState prior;
  Eigen::Matrix<double, 3, 2> tangent;
  Eigen::Matrix<double, 8, 8> white;
  bool operator()(const double* x, double* out) const {
    const auto state = Decode(base, x);
    Eigen::Matrix<double, 8, 1> error;
    // 只比较机体系重力方向，任意 ENU yaw 都不会改变这个残差。
    error.head<2>() = tangent.transpose() *
                      (state.q().conjugate() * Eigen::Vector3d::UnitZ() -
                       prior.q().conjugate() * Eigen::Vector3d::UnitZ());
    error.segment<3>(2) = state.bg() - prior.bg();
    error.tail<3>() = state.ba() - prior.ba();
    Eigen::Map<Eigen::Matrix<double, 8, 1>> residual(out);
    residual = white * error;
    return residual.allFinite();
  }
};
std::optional<StaticImuResidual> MakeStaticResidual(
    const NominalState& base,
    const SensorState& stationary) {
  const auto& prior = stationary.nominal_state_;
  const auto covariance_block = stationary.covariance_.block<9, 9>(
      StateLayout::ErrorRotation, StateLayout::ErrorRotation);
  if (!prior.q().coeffs().allFinite() ||
      std::abs(prior.q().norm() - 1) > 1e-9 || !prior.bg().allFinite() ||
      !prior.ba().allFinite() || !covariance_block.allFinite())
    return {};
  StaticImuResidual model;
  model.base = base;
  model.prior = prior;
  const Eigen::Vector3d up =
      prior.q().conjugate() * Eigen::Vector3d::UnitZ();
  model.tangent.col(0) = up.unitOrthogonal();
  model.tangent.col(1) = up.cross(model.tangent.col(0));
  Eigen::Matrix<double, 8, 9> projection = Eigen::Matrix<double, 8, 9>::Zero();
  projection.topLeftCorner<2, 3>() = model.tangent.transpose() * SkewMatrix(up);
  projection.block<3, 3>(2, 3).setIdentity();
  projection.bottomRightCorner<3, 3>().setIdentity();
  const Eigen::Matrix<double, 8, 8> covariance =
      projection * covariance_block * projection.transpose();
  Eigen::LLT<Eigen::Matrix<double, 8, 8>> factor(covariance);
  if (factor.info() != Eigen::Success) return {};
  model.white = factor.matrixL().solve(Eigen::Matrix<double, 8, 8>::Identity());
  return model;
}
struct GnssResidual {
  NominalState seed;
  Eigen::Vector3d lever, measurement, sigma;
  bool operator()(const double* x, double* out) const {
    auto s = Decode(seed, x);
    const Eigen::Vector3d prediction = s.p() + s.q() * lever;
    Eigen::Map<Eigen::Vector3d> r(out);
    r = (prediction - measurement).cwiseQuotient(sigma);
    return r.allFinite();
  }
};
struct StructuralGravityResidual {
  NominalState seed;
  StructuralGravityMeasurement measurement;
  Eigen::Matrix2d white;
  bool operator()(const double* x, double* out) const {
    const auto state = Decode(seed, x);
    const Eigen::Vector3d prediction =
        state.q().conjugate() * Eigen::Vector3d::UnitZ();
    Eigen::Map<Eigen::Vector2d> residual(out);
    residual = white * measurement.Tangent().transpose() *
               (prediction - measurement.up);
    return residual.allFinite();
  }
};
struct GnssVelocityResidual {
  NominalState seed;
  Eigen::Vector3d lever, gyro;
  Eigen::Vector3d velocity, sigma;
  bool operator()(const double* x, double* out) const {
    const auto state = Decode(seed, x);
    const Eigen::Vector3d prediction =
        state.v() + state.q() * (gyro - state.bg()).cross(lever);
    Eigen::Map<Eigen::Vector3d> residual(out);
    residual = (prediction - velocity).cwiseQuotient(sigma);
    return residual.allFinite();
  }
};

struct GeometryResidual : ceres::SizedCostFunction<3, 15, 15, 6> {
  NominalState a, b;
  GicpMatch pair;
  Eigen::Matrix3d white;
  GeometryResidual(const NominalState& aa, const NominalState& bb,
                   const GicpMatch& p, const Eigen::Matrix3d& w)
      : a(aa), b(bb), pair(p), white(w) {}
  bool Evaluate(double const* const* parameters, double* out,
                double** jacobians) const override {
    auto sa = Decode(a, parameters[0]), sb = Decode(b, parameters[1]);
    const Eigen::Map<const Eigen::Matrix<double, 6, 1>> shared(parameters[2]);
    const auto correction = RotationExp(shared.tail<3>());
    const Eigen::Vector3d corrected_source = correction * pair.source.position;
    Eigen::Map<Eigen::Vector3d> residual(out);
    residual = white * (sa.q() * corrected_source + sa.p() + shared.head<3>() -
                        sb.q() * pair.target.position - sb.p());
    if (jacobians)
      for (int i = 0; i < 2; ++i)
        if (jacobians[i]) {
          Eigen::Map<Eigen::Matrix<double, 3, 15, Eigen::RowMajor>> j(
              jacobians[i]);
          j.setZero();
          const double sign = i == 0 ? 1 : -1;
          const auto& state = i == 0 ? sa : sb;
          const auto& point = i == 0 ? corrected_source : pair.target.position;
          j.block<3, 3>(0, 0) = sign * white;
          j.block<3, 3>(0, 6) =
              -sign * white * state.q().toRotationMatrix() * SkewMatrix(point) *
              RotationRightJacobian(
                  Eigen::Map<const V15>(parameters[i]).segment<3>(6));
        }
    if (jacobians && jacobians[2]) {
      Eigen::Map<Eigen::Matrix<double, 3, 6, Eigen::RowMajor>> j(jacobians[2]);
      j.leftCols<3>() = white;
      j.rightCols<3>() = -white * sa.q().toRotationMatrix() *
                         correction.toRotationMatrix() *
                         SkewMatrix(pair.source.position) *
                         RotationRightJacobian(shared.tail<3>());
    }
    return residual.allFinite();
  }
};
// 同一对扫描的点共享一个位姿误差，避免成千上万的点把配准误差平均为零。
struct RegistrationPrior : ceres::SizedCostFunction<6, 6> {
  Eigen::Matrix<double, 6, 1> sigma;
  RegistrationPrior(double position, double angle) {
    sigma.head<3>().setConstant(position);
    sigma.tail<3>().setConstant(angle);
  }
  bool Evaluate(double const* const* x, double* out,
                double** jacobians) const override {
    Eigen::Map<Eigen::Matrix<double, 6, 1>> residual(out);
    residual =
        Eigen::Map<const Eigen::Matrix<double, 6, 1>>(x[0]).cwiseQuotient(
            sigma);
    if (jacobians && jacobians[0]) {
      Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> j(jacobians[0]);
      j = sigma.cwiseInverse().asDiagonal();
    }
    return residual.allFinite();
  }
};

template <class F, int Rows>
ceres::CostFunction* Unary(F* f) {
  return new ceres::NumericDiffCostFunction<F, ceres::CENTRAL, Rows, 15>(f);
}
template <class F, int Rows>
ceres::CostFunction* Binary(F* f) {
  return new ceres::NumericDiffCostFunction<F, ceres::CENTRAL, Rows, 15, 15>(f);
}
}  // namespace
bool Optimization::HasSufficientExcitation(
    const std::vector<SensorState>& states,
    const std::multimap<uint64_t, Observation>& observations,
    const std::vector<Imu>& imus) const {
  if (!config_.lio.require_motion_excitation) return true;
  if (states.size() < 3) return false;
  const auto begin = states.front().timestamp_;
  const auto end = states.back().timestamp_;
  std::vector<Eigen::Vector2d> positions, sigmas;
  for (auto it = observations.lower_bound(begin); it != observations.end() &&
       it->first <= end; ++it) {
    const auto& observation = it->second;
    if (observation.type_ != ObservationType::kGnss ||
        observation.measurement_.size() != 3 ||
        observation.noise_covariance_.rows() != 3 ||
        !observation.IsMeasurementValid())
      continue;
    positions.push_back(observation.measurement_.head<2>());
    sigmas.push_back(observation.noise_covariance_.diagonal().head<2>().cwiseSqrt());
  }
  if (positions.size() < config_.gnss_initialization.min_good_samples)
    return false;
  Eigen::Vector2d center = Eigen::Vector2d::Zero();
  for (const auto& p : positions) center += p;
  center /= positions.size();
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
  for (const auto& p : positions)
    covariance.noalias() += (p - center) * (p - center).transpose();
  covariance /= positions.size();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(covariance);
  if (solver.info() != Eigen::Success) return false;
  const auto direction = solver.eigenvectors().col(0).eval();
  double noise = 0;
  for (const auto& sigma : sigmas)
    noise += direction.cwiseProduct(sigma).squaredNorm();
  noise = std::sqrt(noise / positions.size());
  const double lateral = std::sqrt(std::max(0., solver.eigenvalues()[0]));
  const double required =
      std::max(config_.lio.initialization_lateral_std_m,
               config_.lio.initialization_lateral_sigma * noise);
  const auto samples = SliceImu(imus, begin, end);
  if (samples.size() < 2) return false;
  const auto& first = states.front().nominal_state_;
  const Eigen::Vector3d bg = first.bg();
  auto rotation = first.q();
  Eigen::Vector3d forward = rotation * config_.wheel_speed_axis;
  double previous = std::atan2(forward.y(), forward.x());
  double angle = 0, low = 0, high = 0;
  for (size_t i = 1; i < samples.size(); ++i) {
    const double dt = (samples[i].meas_ts_ns - samples[i - 1].meas_ts_ns) * 1e-9;
    rotation = (rotation *
                RotationExp((.5 * (samples[i - 1].gyr + samples[i].gyr) - bg) * dt))
                   .normalized();
    forward = rotation * config_.wheel_speed_axis;
    const double yaw = std::atan2(forward.y(), forward.x());
    angle += std::remainder(yaw - previous, 2 * std::acos(-1.));
    low = std::min(low, angle);
    high = std::max(high, angle);
    previous = yaw;
  }
  const double turn = high - low;
  if (turn < config_.lio.initialization_min_turn_rad || lateral < required) {
    LOG_EVERY_T(INFO, 5) << "联合初始化等待可靠运动激励：turn_deg="
                         << turn * 180 / std::acos(-1.) << " required_turn_deg="
                         << config_.lio.initialization_min_turn_rad * 180 /
                                std::acos(-1.)
                         << " lateral_std_m=" << lateral
                         << " required_lateral_std_m=" << required;
    return false;
  }
  LOG_EVERY_T(INFO, 5) << "联合初始化运动激励通过：turn_deg="
                       << turn * 180 / std::acos(-1.)
                       << " lateral_std_m=" << lateral
                       << " required_lateral_std_m=" << required
                       << " gnss_samples=" << positions.size();
  return true;
}
bool Optimization::Solve(
    std::vector<SensorState>& states,
    const std::multimap<uint64_t, Observation>& observations,
    const std::vector<Imu>& imus, const NoiseCovariance& process_noise,
    const LidarFrame* static_reference, double lidar_position_std,
    double lidar_rotation_std, std::vector<MapKeyframe>& keyframes,
    const SensorState* propagated_prior) const {
  if (states.size() < 3 ||
      !HasSufficientExcitation(states, observations, imus))
    return false;
  lidar_position_std = std::max(config_.lio.registration_position_std_m,
                                lidar_position_std);
  lidar_rotation_std = std::max(config_.lio.registration_rotation_std_rad,
                                lidar_rotation_std);
  const double gyro_noise = std::sqrt(
      process_noise.diagonal().segment<3>(StateLayout::GyroNoise).mean());
  const double accel_noise = std::sqrt(
      process_noise.diagonal().segment<3>(StateLayout::AccelNoise).mean());
  const SensorState& stationary =
      propagated_prior ? *propagated_prior : states.front();
  const auto& gravity = stationary.gravity_;
  auto nodes = states;
  const size_t n = nodes.size();
  std::vector<const Observation*> fixes(n), velocities(n);
  std::vector<std::shared_ptr<const LidarFrame>> raw_scans(n);
  size_t fix_count = 0;
  auto observation = observations.lower_bound(nodes.front().timestamp_);
  for (size_t i = 0; i < n; ++i) {
    const auto time = nodes[i].timestamp_;
    while (observation != observations.end() && observation->first < time)
      ++observation;
    for (; observation != observations.end() && observation->first == time;
         ++observation) {
      const auto& input = observation->second;
      if (input.lidar_ && input.lidar_->frame && input.lidar_->frame->raw) {
        raw_scans[i] = input.lidar_->frame;
        continue;
      }
      if (input.measurement_.size() != 3 || input.noise_covariance_.rows() != 3 ||
          !input.IsMeasurementValid())
        continue;
      if (input.type_ == ObservationType::kGnss) {
        if (!fixes[i]) ++fix_count;
        fixes[i] = &input;
      } else if (input.type_ == ObservationType::kGnssVelocity) {
        velocities[i] = &input;
      }
    }
  }
  if (fix_count < config_.gnss_initialization.min_good_samples) return false;
  std::vector<std::optional<LidarFrame>> scans(n);
  if (static_reference) scans.front() = *static_reference;
  std::vector<V15> parameters(n, V15::Zero());
  using V6 = Eigen::Matrix<double, 6, 1>;
  std::vector<V6> registration_errors(n, V6::Zero());
  std::unique_ptr<ceres::Problem> final_problem;
  using Clock = std::chrono::steady_clock;
  const auto elapsed_ms = [](Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start)
        .count();
  };
  double deskew_ms = 0, final_deskew_ms = 0, matching_ms = 0, ceres_ms = 0;
  size_t deskew_frames = 0;
  const auto deskew = [&](size_t i, double& duration) {
    const auto start = Clock::now();
    scans[i] = lidar_.Prepare(raw_scans[i]->raw, imus, nodes[i]);
    duration += elapsed_ms(start);
    return scans[i].has_value();
  };
  for (int outer = 0; outer < 3; ++outer) {
    for (size_t i = 0; i < n; ++i) {
      nodes[i].nominal_state_ = Decode(nodes[i].nominal_state_, parameters[i].data());
      parameters[i].setZero();
      if (raw_scans[i] && (outer == 0 || config_.lio.redeskew_each_iteration)) {
        if (!deskew(i, deskew_ms)) return false;
        ++deskew_frames;
      }
    }
    for (auto& error : registration_errors) error.setZero();
    auto problem = std::make_unique<ceres::Problem>();
    for (auto& x : parameters) problem->AddParameterBlock(x.data(), 15);
    auto model = MakeStaticResidual(nodes.front().nominal_state_, stationary);
    if (!model) return false;
    problem->AddResidualBlock(
        Unary<StaticImuResidual, 8>(new StaticImuResidual(*model)), nullptr,
        parameters[0].data());
    if (!propagated_prior)
      problem->AddResidualBlock(
          Unary<VelocitySeedResidual, 3>(new VelocitySeedResidual{
              nodes.front().nominal_state_, stationary.nominal_state_, .03}),
          nullptr, parameters[0].data());
    for (size_t i = 1; i < n; ++i) {
      auto samples = SliceImu(imus, nodes[i - 1].timestamp_,
                              nodes[i].timestamp_);
      PreintegratedImu p;
      if (!p.Integrate(
              samples, nodes[i - 1].nominal_state_.bg(),
              nodes[i - 1].nominal_state_.ba(),
              gyro_noise, accel_noise))
        return false;
      Eigen::LLT<Eigen::Matrix<double, 9, 9>> factor(p.covariance);
      if (factor.info() != Eigen::Success) return false;
      auto white = factor.matrixL()
                       .solve(Eigen::Matrix<double, 9, 9>::Identity())
                       .eval();
      problem->AddResidualBlock(
          Binary<InertialResidual, 15>(
              new InertialResidual{nodes[i - 1].nominal_state_,
                                   nodes[i].nominal_state_, p, white,
                                   std::max(config_.imu_noise.gyro_bias,
                                            config_.lio.gyro_walk_floor),
                                   std::max(config_.imu_noise.accel_bias,
                                            config_.lio.accel_walk_floor),
                                   gravity}),
          nullptr, parameters[i - 1].data(), parameters[i].data());
    }
    size_t previous = n, total_matches = 0;
    for (size_t i = 0; i < n; ++i)
      if (scans[i]) {
        if (previous < n) {
          const auto matching_start = Clock::now();
          auto pairs = lidar_.MatchFrames(
              *scans[i], nodes[i].nominal_state_,
              *scans[previous], nodes[previous].nominal_state_);
          matching_ms += elapsed_ms(matching_start);
          if (pairs.size() < config_.lio.min_matches) {
            LOG_EVERY_T(INFO, 2.0)
                << "联合初始化等待：帧间 GICP 对应不足 " << pairs.size();
            return false;
          }
          problem->AddResidualBlock(
              new RegistrationPrior(lidar_position_std, lidar_rotation_std),
              nullptr, registration_errors[i].data());
          for (const auto& pair : pairs) {
            auto ra = nodes[i].nominal_state_.q().toRotationMatrix(),
                 rb = nodes[previous].nominal_state_.q().toRotationMatrix();
            auto white = GicpSqrtInformation(
                ra * pair.source.covariance * ra.transpose(),
                rb * pair.target.covariance * rb.transpose(),
                config_.lio.geometry_sigma_m);
            problem->AddResidualBlock(
                (new GeometryResidual{nodes[i].nominal_state_,
                                      nodes[previous].nominal_state_,
                                      pair, white}),
                new ceres::HuberLoss(config_.lio.huber), parameters[i].data(),
                parameters[previous].data(), registration_errors[i].data());
          }
          total_matches += pairs.size();
        }
        previous = i;
      }
    if (!total_matches) return false;
    const Eigen::Vector3d lever = config_.gnss_to_imu.translation();
    for (size_t i = 0; i < n; ++i) {
      if (const auto* fix = fixes[i]) {
        problem->AddResidualBlock(
            Unary<GnssResidual, 3>(new GnssResidual{
                nodes[i].nominal_state_, lever, fix->measurement_,
                fix->noise_covariance_.diagonal().cwiseSqrt()}),
            new ceres::HuberLoss(config_.lio.huber), parameters[i].data());
      }
      if (scans[i] && scans[i]->structural_gravity) {
        const auto& measurement = *scans[i]->structural_gravity;
        Eigen::LLT<Eigen::Matrix2d> factor(measurement.covariance);
        if (factor.info() != Eigen::Success) return false;
        const Eigen::Matrix2d white = factor.matrixL().solve(Eigen::Matrix2d::Identity());
        problem->AddResidualBlock(Unary<StructuralGravityResidual, 2>(
            new StructuralGravityResidual{nodes[i].nominal_state_, measurement, white}),
            new ceres::HuberLoss(2.5), parameters[i].data());
      }
      const auto* velocity = velocities[i];
      if (!velocity) continue;
      problem->AddResidualBlock(
          Unary<GnssVelocityResidual, 3>(new GnssVelocityResidual{
              nodes[i].nominal_state_, lever, nodes[i].imu_.gyr,
              velocity->measurement_,
              velocity->noise_covariance_.diagonal().cwiseSqrt()}),
          new ceres::HuberLoss(config_.lio.huber), parameters[i].data());
    }
    ceres::Solver::Options options;
    options.max_num_iterations = 20;
    options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
    options.sparse_linear_algebra_library_type = ceres::EIGEN_SPARSE;
    options.num_threads = 2;
    ceres::Solver::Summary summary;
    ceres::Solve(options, problem.get(), &summary);
    ceres_ms += summary.total_time_in_seconds * 1e3;
    if (!summary.IsSolutionUsable() || !std::isfinite(summary.final_cost) ||
        2 * summary.final_cost / std::max(1, summary.num_residuals) > 9 ||
        summary.final_cost > summary.initial_cost + 1e-6)
      return false;
    LOG(INFO) << "初始化图优化: 外层=" << outer << " 节点=" << n
              << " 结构重力节点=" << std::count_if(scans.begin(), scans.end(),
                    [](const auto& scan) { return scan && scan->structural_gravity; })
              << " 匹配=" << total_matches
              << " ceres_ms=" << summary.total_time_in_seconds * 1e3
              << " " << summary.BriefReport();
    final_problem = std::move(problem);
  }
  // 独立检查帧级误差，不能被数千个点的平均代价稀释。
  for (const auto& error : registration_errors) {
    const double squared_error =
        error.head<3>().squaredNorm() / std::pow(lidar_position_std, 2) +
        error.tail<3>().squaredNorm() / std::pow(lidar_rotation_std, 2);
    if (!std::isfinite(squared_error) || squared_error > 54) {
      LOG_EVERY_T(INFO, 2)
          << "联合初始化等待：帧级配准与导航状态不一致，squared_error="
          << squared_error;
      return false;
    }
  }
  const auto covariance_start = Clock::now();
  ceres::Covariance::Options covariance_options;
  covariance_options.algorithm_type = ceres::SPARSE_QR;
  covariance_options.sparse_linear_algebra_library_type =
      ceres::IsSparseLinearAlgebraLibraryTypeAvailable(ceres::SUITE_SPARSE)
          ? ceres::SUITE_SPARSE
          : ceres::EIGEN_SPARSE;
  covariance_options.null_space_rank = 0;
  covariance_options.min_reciprocal_condition_number = 1e-14;
  ceres::Covariance covariance(covariance_options);
  std::vector<std::pair<const double*, const double*>> blocks{
      {parameters.back().data(), parameters.back().data()}};
  if (!covariance.Compute(blocks, final_problem.get())) {
    LOG_EVERY_T(INFO, 2.0) << "联合初始化等待：有效秩不足，无法计算边缘协方差";
    return false;
  }
  Eigen::Matrix<double, 15, 15, Eigen::RowMajor> raw;
  if (!covariance.GetCovarianceBlock(parameters.back().data(),
                                     parameters.back().data(), raw.data()) ||
      !raw.allFinite())
    return false;
  P15 conversion = P15::Identity();
  conversion.block<3, 3>(6, 6) =
      RotationRightJacobian(parameters.back().segment<3>(6));
  // 惯性块来自图优化，轮速参数保留未观测先验及随机游走。
  Covariance p = Covariance::Zero();
  p.topLeftCorner<StateLayout::InertialErrorDim,
                  StateLayout::InertialErrorDim>() =
      conversion * raw * conversion.transpose();
  p(StateLayout::ErrorWheelScale, StateLayout::ErrorWheelScale) =
      nodes.back().covariance_(StateLayout::ErrorWheelScale,
                                      StateLayout::ErrorWheelScale);
  p = (.5 * p + .5 * p.transpose()).eval();
  Eigen::SelfAdjointEigenSolver<Covariance> eig(p);
  if (eig.info() != Eigen::Success || eig.eigenvalues()[0] <= 0 ||
      p.block<3, 3>(9, 9).diagonal().maxCoeff() >
          std::pow(config_.lio.max_bg_std, 2) ||
      p.block<3, 3>(12, 12).diagonal().maxCoeff() >
          std::pow(config_.lio.max_ba_std, 2) ||
      p(8, 8) > std::pow(config_.gnss_initialization.max_heading_std, 2)) {
    LOG_EVERY_T(INFO, 2.0) << "联合初始化等待：边缘协方差未通过门限 bg="
                           << p.block<3, 3>(9, 9).diagonal().transpose()
                           << " ba="
                           << p.block<3, 3>(12, 12).diagonal().transpose()
                           << " yaw=" << p(8, 8);
    return false;
  }
  const double covariance_ms = elapsed_ms(covariance_start);
  for (size_t i = 0; i < n; ++i) {
    nodes[i].nominal_state_ =
        Decode(nodes[i].nominal_state_, parameters[i].data());
    if (nodes[i].nominal_state_.bg().norm() > .5 ||
        nodes[i].nominal_state_.ba().norm() > 3)
      return false;
    if (raw_scans[i] && !deskew(i, final_deskew_ms)) return false;
  }
  auto model = MakeStaticResidual(nodes.front().nominal_state_, stationary);
  if (!model) return false;
  Eigen::Matrix<double, 8, 1> residual;
  const V15 zero = V15::Zero();
  if (!(*model)(zero.data(), residual.data()) || residual.squaredNorm() > 72) {
    LOG_EVERY_T(INFO, 2.0) << "联合初始化等待：独立静止 IMU 先验不一致";
    return false;
  }

  // 单独检查 GNSS 一致性，避免大量激光残差掩盖绝对定位误差。
  size_t position_inliers = 0;
  for (size_t i = 0; i < n; ++i) {
    const auto* fix = fixes[i];
    if (!fix) continue;
    const auto& state = nodes[i].nominal_state_;
    const Eigen::Vector3d error =
        (state.p() + state.q() * config_.gnss_to_imu.translation() -
         fix->measurement_)
            .cwiseQuotient(fix->noise_covariance_.diagonal().cwiseSqrt());
    if (error.norm() <= config_.gnss_position.innovation_gate)
      ++position_inliers;
  }
  if (position_inliers < config_.gnss_initialization.min_good_samples ||
      position_inliers * 5 < fix_count * 4) {
    LOG_EVERY_T(INFO, 2.) << "联合初始化等待：GNSS 位置一致性不足 "
                          << position_inliers << "/" << fix_count;
    return false;
  }
  nodes.back().covariance_ = p;
  keyframes.clear();
  for (size_t i = 0; i < n; ++i) {
    if (!scans[i]) continue;
    keyframes.push_back({std::make_shared<const LidarFrame>(std::move(*scans[i])),
                         StatePose(nodes[i].nominal_state_), i == 0 && static_reference});
  }
  states = std::move(nodes);
  LOG(INFO) << "ENU 联合初始化质量检查通过，yaw_sigma_deg="
            << std::sqrt(p(8, 8)) * 180 / std::acos(-1.);
  LOG(INFO) << "初始化图分段耗时: redeskew_each_iteration="
            << config_.lio.redeskew_each_iteration
            << " deskew_frames=" << deskew_frames
            << " deskew_ms=" << deskew_ms
            << " final_deskew_ms=" << final_deskew_ms
            << " matching_ms=" << matching_ms
            << " ceres_ms=" << ceres_ms
            << " covariance_ms=" << covariance_ms
            << " covariance_backend=" << ceres::SparseLinearAlgebraLibraryTypeToString(
                   covariance_options.sparse_linear_algebra_library_type);
  return true;
}
}  // namespace SLAM::Localization
