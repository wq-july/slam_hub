#include "modules/initialization/initialization_optimizer.hpp"

#include <ceres/ceres.h>
#include <ceres/covariance.h>
#include <glog/logging.h>

#include <chrono>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include "common/transform/coordinate.hpp"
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
struct SeedResidual {
  NominalState base, seed;
  Eigen::Vector3d gyro_mean;
  bool stationary;
  double tilt_std, gyro_std, accel_std;
  bool operator()(const double* x, double* out) const {
    auto s = Decode(base, x);
    Eigen::Map<Eigen::Matrix<double, 11, 1>> r(out);
    // 不给初始 yaw 人造先验；只约束重力方向、速度和零偏。
    auto direction = (s.q() * seed.q().conjugate()) * Eigen::Vector3d::UnitZ();
    r.head<2>() = direction.head<2>() / tilt_std;
    r.segment<3>(2) = (s.v() - seed.v()) / (stationary ? .03 : 2.);
    r.segment<3>(5) = (s.bg() - gyro_mean) / gyro_std;
    r.tail<3>() = (s.ba() - seed.ba()) / accel_std;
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
  InitializationWindow::StaticImuPrior prior;
  Eigen::Matrix<double, 3, 2> tangent;
  Eigen::Matrix<double, 8, 8> white;
  bool operator()(const double* x, double* out) const {
    const auto state = Decode(base, x);
    Eigen::Matrix<double, 8, 1> error;
    // 只比较机体系重力方向，任意 ENU yaw 都不会改变这个残差。
    error.head<2>() = tangent.transpose() *
                      (state.q().conjugate() * Eigen::Vector3d::UnitZ() -
                       prior.rotation.conjugate() * Eigen::Vector3d::UnitZ());
    error.segment<3>(2) = state.bg() - prior.bg;
    error.tail<3>() = state.ba() - prior.ba;
    Eigen::Map<Eigen::Matrix<double, 8, 1>> residual(out);
    residual = white * error;
    return residual.allFinite();
  }
};
std::optional<StaticImuResidual> MakeStaticResidual(
    const NominalState& base,
    const InitializationWindow::StaticImuPrior& prior) {
  if (!prior.rotation.coeffs().allFinite() ||
      std::abs(prior.rotation.norm() - 1) > 1e-9 || !prior.bg.allFinite() ||
      !prior.ba.allFinite() || !prior.covariance.allFinite())
    return {};
  StaticImuResidual model;
  model.base = base;
  model.prior = prior;
  const Eigen::Vector3d up =
      prior.rotation.conjugate() * Eigen::Vector3d::UnitZ();
  model.tangent.col(0) = up.unitOrthogonal();
  model.tangent.col(1) = up.cross(model.tangent.col(0));
  Eigen::Matrix<double, 8, 9> projection = Eigen::Matrix<double, 8, 9>::Zero();
  projection.topLeftCorner<2, 3>() = model.tangent.transpose() * SkewMatrix(up);
  projection.block<3, 3>(2, 3).setIdentity();
  projection.bottomRightCorner<3, 3>().setIdentity();
  const Eigen::Matrix<double, 8, 8> covariance =
      projection * prior.covariance * projection.transpose();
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
  InitializationGnssVelocity observation;
  bool operator()(const double* x, double* out) const {
    const auto state = Decode(seed, x);
    const Eigen::Vector3d prediction =
        state.v() + state.q() * (gyro - state.bg()).cross(lever);
    Eigen::Map<Eigen::Vector3d> residual(out);
    residual = (prediction - observation.velocity).cwiseQuotient(observation.sigma);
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
bool InitializationOptimizer::HasSufficientExcitation(
    const InitializationWindow& window) const {
  if (!config_.lio.require_motion_excitation) return true;
  if (window.frames.size() < 3) return false;
  const auto begin = window.frames.front().state.timestamp_;
  const auto end = window.frames.back().state.timestamp_;
  std::vector<Eigen::Vector2d> positions, sigmas;
  for (const auto& node : window.frames) {
    if (!node.gnss || node.state.timestamp_ < begin || node.state.timestamp_ > end)
      continue;
    positions.push_back(node.gnss->position.head<2>());
    sigmas.push_back(node.gnss->sigma.head<2>());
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
  const auto imus = SliceImu(window.imus, begin, end);
  if (imus.size() < 2) return false;
  const Eigen::Vector3d bg =
      window.gyro_bias_prior ? window.gyro_bias_prior->mean
                             : window.frames.front().state.nominal_state_.bg();
  auto rotation = window.frames.front().state.nominal_state_.q();
  Eigen::Vector3d forward = rotation * config_.wheel_speed_axis;
  double previous = std::atan2(forward.y(), forward.x());
  double angle = 0, low = 0, high = 0;
  for (size_t i = 1; i < imus.size(); ++i) {
    const double dt = (imus[i].meas_ts_ns - imus[i - 1].meas_ts_ns) * 1e-9;
    rotation = (rotation *
                RotationExp((.5 * (imus[i - 1].gyr + imus[i].gyr) - bg) * dt))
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
std::optional<InitializationResult> InitializationOptimizer::Solve(
    const InitializationWindow& w, const LidarProcessor& lidar) const {
  if (w.frames.size() < 3 || !HasSufficientExcitation(w))
    return {};
  const double lidar_position_std = std::max(
      config_.lio.registration_position_std_m, w.lidar_static_position_std);
  const double lidar_rotation_std = std::max(
      config_.lio.registration_rotation_std_rad, w.lidar_static_rotation_std);
  const double gyro_noise = w.process_noise
      ? std::sqrt(w.process_noise->diagonal().segment<3>(StateLayout::GyroNoise).mean())
      : std::max(config_.imu_noise.gyro, config_.lio.gyro_noise_floor);
  const double accel_noise = w.process_noise
      ? std::sqrt(w.process_noise->diagonal().segment<3>(StateLayout::AccelNoise).mean())
      : std::max(config_.imu_noise.accel, config_.lio.accel_noise_floor);
  std::vector<InitializationFrame> frames = w.frames;
  for (auto& frame : frames) frame.state.gravity_ = w.gravity;
  const size_t n = frames.size();
  // GNSS 与节点严格同一时刻，避免把高速运动中的观测挪到相邻关键帧。
  struct Fix {
    size_t node;
    const InitializationGnssObservation* measurement;
  };
  std::vector<Fix> fixes;
  for (size_t i = 0; i < n; ++i) {
    const auto& fix = frames[i].gnss;
    if (fix && fix->position.allFinite() && fix->sigma.allFinite() &&
        (fix->sigma.array() > 0).all())
      fixes.push_back({i, &*fix});
  }
  if (fixes.size() < config_.gnss_initialization.min_good_samples) return {};
  // 原点、运动航向种子和 ENU 初值由 Initializer 提供；不再拟合位置轨迹变换。
  if (!w.heading) return {};
  const NominalState fixed_seed = frames.front().state.nominal_state_;
  Eigen::Vector3d gyro_mean = fixed_seed.bg();
  double gyro_std = config_.gnss_initialization.gyro_bias_std;
  if (w.gyro_bias_prior) {
    const auto& prior = *w.gyro_bias_prior;
    if (prior.timestamp > frames.front().state.timestamp_ ||
        !prior.mean.allFinite() || !std::isfinite(prior.std) || prior.std <= 0)
      return {};
    gyro_mean = prior.mean;
    const double age =
        (frames.front().state.timestamp_ - prior.timestamp) * 1e-9;
    const double walk =
        std::max(config_.imu_noise.gyro_bias, config_.lio.gyro_walk_floor);
    gyro_std = std::sqrt(prior.std * prior.std + walk * walk * age);
  }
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
  const auto deskew = [&](InitializationFrame& frame, double& duration) {
    const auto start = Clock::now();
    auto prepared = lidar.Prepare(frame.lidar->raw, w.imus, frame.state);
    duration += elapsed_ms(start);
    if (!prepared) return false;
    frame.lidar = std::move(prepared);
    return true;
  };
  for (int outer = 0; outer < 3; ++outer) {
    for (size_t i = 0; i < n; ++i) {
      frames[i].state.nominal_state_ =
          Decode(frames[i].state.nominal_state_, parameters[i].data());
      parameters[i].setZero();
      if (frames[i].lidar && (outer == 0 || config_.lio.redeskew_each_iteration)) {
        if (!deskew(frames[i], deskew_ms)) return {};
        ++deskew_frames;
      }
    }
    for (auto& error : registration_errors) error.setZero();
    auto problem = std::make_unique<ceres::Problem>();
    for (auto& x : parameters) problem->AddParameterBlock(x.data(), 15);
    auto& seed = frames.front().state.nominal_state_;
    if (w.static_imu_prior) {
      if (w.static_imu_prior->timestamp != frames.front().state.timestamp_)
        return {};
      auto model = MakeStaticResidual(seed, *w.static_imu_prior);
      if (!model) return {};
      problem->AddResidualBlock(
          Unary<StaticImuResidual, 8>(new StaticImuResidual(*model)), nullptr,
          parameters[0].data());
      problem->AddResidualBlock(
          Unary<VelocitySeedResidual, 3>(new VelocitySeedResidual{
              seed, fixed_seed, w.starts_static ? .03 : 2.}),
          nullptr, parameters[0].data());
    } else {
      problem->AddResidualBlock(
          Unary<SeedResidual, 11>(new SeedResidual{
              seed, fixed_seed, gyro_mean, w.starts_static,
              config_.gnss_initialization.roll_pitch_std, gyro_std,
              config_.gnss_initialization.accel_bias_std}),
          nullptr, parameters[0].data());
    }
    for (size_t i = 1; i < n; ++i) {
      auto samples = SliceImu(w.imus, frames[i - 1].state.timestamp_,
                              frames[i].state.timestamp_);
      PreintegratedImu p;
      if (!p.Integrate(
              samples, frames[i - 1].state.nominal_state_.bg(),
              frames[i - 1].state.nominal_state_.ba(),
              gyro_noise, accel_noise))
        return {};
      Eigen::LLT<Eigen::Matrix<double, 9, 9>> factor(p.covariance);
      if (factor.info() != Eigen::Success) return {};
      auto white = factor.matrixL()
                       .solve(Eigen::Matrix<double, 9, 9>::Identity())
                       .eval();
      problem->AddResidualBlock(
          Binary<InertialResidual, 15>(
              new InertialResidual{frames[i - 1].state.nominal_state_,
                                   frames[i].state.nominal_state_, p, white,
                                   std::max(config_.imu_noise.gyro_bias,
                                            config_.lio.gyro_walk_floor),
                                   std::max(config_.imu_noise.accel_bias,
                                            config_.lio.accel_walk_floor),
                                   w.gravity}),
          nullptr, parameters[i - 1].data(), parameters[i].data());
    }
    size_t previous = n, total_matches = 0;
    for (size_t i = 0; i < n; ++i)
      if (frames[i].lidar) {
        if (previous < n) {
          const auto matching_start = Clock::now();
          auto pairs = lidar.MatchFrames(
              *frames[i].lidar, frames[i].state.nominal_state_,
              *frames[previous].lidar, frames[previous].state.nominal_state_);
          matching_ms += elapsed_ms(matching_start);
          if (pairs.size() < config_.lio.min_matches) {
            LOG_EVERY_T(INFO, 2.0)
                << "联合初始化等待：帧间 GICP 对应不足 " << pairs.size();
            return {};
          }
          problem->AddResidualBlock(
              new RegistrationPrior(lidar_position_std, lidar_rotation_std),
              nullptr, registration_errors[i].data());
          for (const auto& pair : pairs) {
            auto ra = frames[i].state.nominal_state_.q().toRotationMatrix(),
                 rb = frames[previous]
                          .state.nominal_state_.q()
                          .toRotationMatrix();
            auto white = GicpSqrtInformation(
                ra * pair.source.covariance * ra.transpose(),
                rb * pair.target.covariance * rb.transpose(),
                config_.lio.geometry_sigma_m);
            problem->AddResidualBlock(
                (new GeometryResidual{frames[i].state.nominal_state_,
                                      frames[previous].state.nominal_state_,
                                      pair, white}),
                new ceres::HuberLoss(config_.lio.huber), parameters[i].data(),
                parameters[previous].data(), registration_errors[i].data());
          }
          total_matches += pairs.size();
        }
        previous = i;
      }
    if (!total_matches) return {};
    for (const auto& fix : fixes) {
      auto lever = config_.gnss_to_imu.translation().eval();
      problem->AddResidualBlock(Unary<GnssResidual, 3>(new GnssResidual{
                                    frames[fix.node].state.nominal_state_,
                                    lever, fix.measurement->position,
                                    fix.measurement->sigma}),
                                new ceres::HuberLoss(config_.lio.huber),
                                parameters[fix.node].data());
    }
    for (size_t i = 0; i < n; ++i) {
      if (frames[i].lidar && frames[i].lidar->structural_gravity) {
        const auto& measurement = *frames[i].lidar->structural_gravity;
        Eigen::LLT<Eigen::Matrix2d> factor(measurement.covariance);
        if (factor.info() != Eigen::Success) return {};
        const Eigen::Matrix2d white = factor.matrixL().solve(Eigen::Matrix2d::Identity());
        problem->AddResidualBlock(Unary<StructuralGravityResidual, 2>(
            new StructuralGravityResidual{frames[i].state.nominal_state_, measurement, white}),
            new ceres::HuberLoss(2.5), parameters[i].data());
      }
      if (!frames[i].gnss_velocity) continue;
      problem->AddResidualBlock(
          Unary<GnssVelocityResidual, 3>(new GnssVelocityResidual{
              frames[i].state.nominal_state_, config_.gnss_to_imu.translation(),
              frames[i].state.imu_.gyr, *frames[i].gnss_velocity}),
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
      return {};
    LOG(INFO) << "初始化图优化: 外层=" << outer << " 节点=" << n
              << " 结构重力节点=" << std::count_if(frames.begin(), frames.end(),
                    [](const InitializationFrame& frame) {
                      return frame.lidar && frame.lidar->structural_gravity;
                    })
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
      return {};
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
    return {};
  }
  Eigen::Matrix<double, 15, 15, Eigen::RowMajor> raw;
  if (!covariance.GetCovarianceBlock(parameters.back().data(),
                                     parameters.back().data(), raw.data()) ||
      !raw.allFinite())
    return {};
  P15 conversion = P15::Identity();
  conversion.block<3, 3>(6, 6) =
      RotationRightJacobian(parameters.back().segment<3>(6));
  // 惯性块来自图优化，轮速参数保留未观测先验及随机游走。
  Covariance p = Covariance::Zero();
  p.topLeftCorner<StateLayout::InertialErrorDim,
                  StateLayout::InertialErrorDim>() =
      conversion * raw * conversion.transpose();
  p(StateLayout::ErrorWheelScale, StateLayout::ErrorWheelScale) =
      frames.back().state.covariance_(StateLayout::ErrorWheelScale,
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
    return {};
  }
  const double covariance_ms = elapsed_ms(covariance_start);
  for (size_t i = 0; i < n; ++i) {
    frames[i].state.nominal_state_ =
        Decode(frames[i].state.nominal_state_, parameters[i].data());
    if (frames[i].state.nominal_state_.bg().norm() > .5 ||
        frames[i].state.nominal_state_.ba().norm() > 3)
      return {};
    if (frames[i].lidar && !deskew(frames[i], final_deskew_ms)) return {};
  }
  if (w.static_imu_prior) {
    auto model = MakeStaticResidual(frames.front().state.nominal_state_,
                                    *w.static_imu_prior);
    if (!model) return {};
    Eigen::Matrix<double, 8, 1> residual;
    const V15 zero = V15::Zero();
    if (!(*model)(zero.data(), residual.data()) ||
        residual.squaredNorm() > 72) {
      LOG_EVERY_T(INFO, 2) << "联合初始化等待：独立静止 IMU 先验不一致";
      return {};
    }
    LOG(INFO) << "独立静止 IMU 先验检验: squared_error="
              << residual.squaredNorm()
              << " ba=" << frames.back().state.nominal_state_.ba().transpose();
  }
  // 点云残差数量远多于 GNSS，不能仅用总平均代价掩盖绝对位置的不一致。
  size_t position_inliers = 0;
  for (const auto& fix : fixes) {
    const auto& state = frames[fix.node].state.nominal_state_;
    const Eigen::Vector3d error =
        (state.p() + state.q() * config_.gnss_to_imu.translation() -
         fix.measurement->position)
            .cwiseQuotient(fix.measurement->sigma);
    if (error.norm() <= config_.gnss_position.innovation_gate)
      ++position_inliers;
  }
  if (position_inliers < config_.gnss_initialization.min_good_samples ||
      position_inliers * 5 < fixes.size() * 4) {
    LOG_EVERY_T(INFO, 2.) << "联合初始化等待：GNSS 位置一致性不足 "
                          << position_inliers << "/" << fixes.size();
    return {};
  }
  InitializationResult result;
  result.state = frames.back().state;
  result.state.covariance_ = p;
  result.heading = *w.heading;
  result.process_noise = w.process_noise;
  // 优化结果直接作为 ENU 滤波状态，不再携带局部系对齐参数。
  result.frames = std::move(frames);
  auto heading_node = std::find_if(
      result.frames.begin(), result.frames.end(), [&](const auto& f) {
        return f.state.timestamp_ == w.heading->timestamp;
      });
  if (heading_node == result.frames.end()) return {};
  const auto forward =
      heading_node->state.nominal_state_.q() * config_.wheel_speed_axis;
  const double difference =
      std::remainder(std::atan2(forward.y(), forward.x()) - w.heading->yaw,
                     2 * std::acos(-1.));
  if (std::abs(difference) > std::max(.0872664625997165, 3 * w.heading->std)) {
    LOG_EVERY_T(INFO, 2.)
        << "联合初始化等待：优化航向与运动种子不一致，差值_deg="
        << difference * 180 / std::acos(-1.);
    return {};
  }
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
  return result;
}
}  // namespace SLAM::Localization
