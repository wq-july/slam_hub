#include <glog/logging.h>

#include <Eigen/Eigenvalues>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <thread>

#include "common/timestamp_queue.hpp"
#include "common/transform/coordinate.hpp"
#include "modules/filter/filter.hpp"
#include "modules/gnss/gnss_processor.hpp"
#include "modules/initialization/initialization_optimizer.hpp"
#include "initialization_replay.hpp"
#include "modules/system/localization_system.h"
#include "modules/wheel/wheel_processor.hpp"
using namespace SLAM::Localization;
#undef CHECK
#define CHECK(x)                                          \
  do {                                                    \
    if (!(x))                                             \
      throw std::runtime_error(std::string(#x) + " at " + \
                               std::to_string(__LINE__)); \
  } while (0)
namespace {
constexpr uint64_t base = 1'000'000'000;
uint64_t Stamp(double t) { return base + uint64_t(std::llround(t * 1e9)); }
Eigen::Vector3d bg(.002, -.001, .003), ba(.03, -.02, .04);
double initial_heading = .8;
struct Pose {
  Eigen::Vector3d p = Eigen::Vector3d::Zero(), v = p, a = p;
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  double rate = 0;
};
Pose Truth(double t) {
  Pose s;
  double u = std::max(0., t - 5);
  Eigen::Quaterniond heading(
      Eigen::AngleAxisd(initial_heading, Eigen::Vector3d::UnitZ()));
  s.p = heading * Eigen::Vector3d(.3 * u * u, .1 * (u - std::sin(u)), 0);
  s.v = heading * Eigen::Vector3d(.6 * u, .1 * (1 - std::cos(u)), 0);
  s.a = heading *
        Eigen::Vector3d(u > 0 ? .6 : 0, u > 0 ? .1 * std::sin(u) : 0, 0);
  const double vx = .6 * u, vy = .1 * (1 - std::cos(u));
  const double yaw = u > 0 ? std::atan2(vy, vx) : 0;
  s.q = heading * RotationExp({0, 0, yaw});
  s.rate =
      u > 1e-8 ? (vx * .1 * std::sin(u) - vy * .6) / (vx * vx + vy * vy) : 0;
  return s;
}
Imu Measurement(double t) {
  auto s = Truth(t);
  Imu m;
  m.meas_ts_ns = Stamp(t);
  m.meas_ts_s = m.meas_ts_ns * 1e-9;
  m.acc =
      s.q.conjugate() * (s.a + Eigen::Vector3d(0, 0, kStandardGravity)) + ba;
  m.gyr = Eigen::Vector3d(0, 0, s.rate) + bg;
  return m;
}
std::vector<Eigen::Vector3d> Scene() {
  std::vector<Eigen::Vector3d> out;
  for (int i = -8; i <= 8; ++i)
    for (int j = -5; j <= 5; ++j) {
      out.push_back({i * .4, j * .4, -1.5});
      out.push_back({i * .4, 3, j * .4});
      out.push_back({-4, i * .4, j * .4});
    }
  return out;
}
std::shared_ptr<const PointCloud> Cloud(double t) {
  auto raw = std::make_shared<PointCloud>();
  raw->meas_ts_ns = Stamp(t);
  raw->has_point_time = true;
  auto scene = Scene();
  for (size_t i = 0; i < scene.size(); ++i) {
    double offset = -.099 + .098 * double(i) / scene.size();
    auto s = Truth(t + offset);
    Eigen::Vector3d p = s.q.conjugate() * (scene[i] - s.p);
    raw->cloud.push_back(pcl::PointXYZI(p.x(), p.y(), p.z(), 1));
    raw->point_time_offsets_s.push_back(offset);
  }
  return raw;
}
SensorState State(double t) {
  auto a = Truth(t);
  SensorState s;
  s.timestamp_ = Stamp(t);
  s.imu_ = Measurement(t);
  s.nominal_state_.set_p(a.p);
  s.nominal_state_.set_v(a.v);
  s.nominal_state_.set_q(a.q);
  s.nominal_state_.set_bg(bg);
  s.nominal_state_.set_ba(ba);
  s.covariance_ *= .01;
  return s;
}
Gnss Fix(double t) {
  Gnss g;
  g.measurement_time = Stamp(t);
  g.status = GnssStatus::RTK_INTEGER;
  g.num_sats = 15;
  auto truth = Truth(t);
  CoordinateTrans::GetInstance()->ENU2LLA(truth.p, &g.position);
  g.linear_velocity = truth.v;
  g.position_std_dev.setConstant(.03);
  g.linear_velocity_std_dev.setConstant(.03);
  return g;
}
void CheckWheelCalibration() {
  LocalizationConfig config;
  config.visualization.enabled = config.recording.enabled = false;
  config.enable_lidar = false;
  config.use_nonholonomic_constraints = true;
  config.wheel_speed_unsigned = true;
  config.wheel_speed_scale = 1.08;
  WheelProcessor processor(config);
  for (double direction : {1., -1.}) {
    auto state = State(6);
    state.nominal_state_.set_wheel_scale(config.wheel_speed_scale);
    state.nominal_state_.set_q(RotationExp({.2, -.1, .7}));
    state.nominal_state_.set_v(state.nominal_state_.q() *
                               Eigen::Vector3d(direction * 7, .2, -.1));
    Can wheel;
    wheel.meas_ts_ns = state.timestamp_;
    if (direction < 0) ++wheel.meas_ts_ns;
    wheel.velocity_rl = wheel.velocity_rr = 1.08 * 7;
    auto observation = processor.Process(wheel);
    CHECK(observation);
    state.timestamp_ = observation->timestamp_;
    CHECK(observation->Linearize(state));
    CHECK((observation->residual_ - Eigen::Vector3d(0, -.2, .1)).norm() <
          1e-10);
    const auto h = observation->observation_matrix_;
    for (int column = 0; column < StateLayout::ErrorStateDim; ++column) {
      auto plus = state, minus = state;
      ErrorState::ErrorVector delta = ErrorState::ErrorVector::Zero();
      delta[column] = 1e-6;
      CHECK(plus.nominal_state_.InjectError(ErrorState(delta)));
      CHECK(minus.nominal_state_.InjectError(ErrorState(-delta)));
      auto a = *observation, b = *observation;
      CHECK(a.Linearize(plus) && b.Linearize(minus));
      CHECK(((a.residual_ - b.residual_) / 2e-6 + h.col(column)).norm() < 1e-7);
    }
  }
  auto seed = State(6);
  Filter filter;
  CHECK(filter.SetInitialState(seed, seed.timestamp_));
  CHECK(filter.Predict(Measurement(6.01)));
  const auto prior = filter.state();
  Can slip;
  slip.meas_ts_ns = Stamp(6.01);
  slip.velocity_rl = slip.velocity_rr = 100;
  auto outlier = processor.Process(slip);
  CHECK(outlier);
  CHECK(filter.Update(*outlier) == ObservationUpdateResult::kRejected);
  CHECK((filter.state().nominal_state_.vector() - prior.nominal_state_.vector())
            .norm() < 1e-12);
  CHECK((filter.state().covariance_ - prior.covariance_).norm() < 1e-12);
  std::cout << "wheel scale, forward/reverse NHC Jacobian and slip gate PASS\n";
}
void CheckGnssLever() {
  const Eigen::Vector3d lever(.8, -.3, .5);
  auto state = State(7);
  auto fix = Fix(7);
  const Eigen::Vector3d antenna =
      state.nominal_state_.p() + state.nominal_state_.q() * lever;
  CHECK(CoordinateTrans::GetInstance()->ENU2LLA(antenna, &fix.position));
  auto observation = GnssProcessor({}, lever).Process(fix);
  CHECK(observation && observation->Linearize(state));
  CHECK(observation->residual_.norm() < 1e-4);
  const auto residual = observation->residual_;
  const auto h = observation->observation_matrix_;
  for (int axis = 0; axis < StateLayout::ErrorStateDim; ++axis) {
    auto changed = state;
    ErrorState::ErrorVector dx = ErrorState::ErrorVector::Zero();
    dx[axis] = 1e-6;
    CHECK(changed.nominal_state_.InjectError(ErrorState(dx)));
    CHECK(observation->Linearize(changed));
    CHECK(((residual - observation->residual_) / 1e-6 - h.col(axis)).norm() <
          1e-6);
  }
  std::cout << "ENU GNSS nonzero lever and attitude Jacobian PASS\n";
}
void CheckOnlineWheelCalibration() {
  LocalizationConfig config;
  config.visualization.enabled = config.recording.enabled = false;
  config.enable_lidar = false;
  config.wheel_speed_unsigned = true;
  config.wheel_speed_std_dev = .05;
  WheelProcessor producer(config);
  auto wheel_observation = [&](double time, double raw) {
    Can wheel;
    wheel.meas_ts_ns = Stamp(time);
    wheel.velocity_rl = wheel.velocity_rr = raw;
    auto observation = producer.Process(wheel);
    CHECK(observation);
    return *observation;
  };
  // 已知非零速度下可估计唯一尺度；零速度时尺度仍不可观。
  SensorState seed;
  seed.timestamp_ = Stamp(0);
  seed.imu_.meas_ts_ns = seed.timestamp_;
  seed.imu_.acc = {0, 0, kStandardGravity};
  seed.nominal_state_.set_v({1, 0, 0});
  seed.covariance_.setZero();
  seed.covariance_(StateLayout::ErrorWheelScale, StateLayout::ErrorWheelScale) =
      .04;
  Filter constant;
  CHECK(constant.SetInitialState(seed, seed.timestamp_));
  for (int i = 1; i <= 30; ++i) {
    auto imu = seed.imu_;
    imu.meas_ts_ns = Stamp(i * .01);
    CHECK(constant.Predict(imu));
    CHECK(constant.Update(wheel_observation(i * .01, 1.2)) ==
          ObservationUpdateResult::kAccepted);
  }
  CHECK(std::abs(constant.state().nominal_state_.wheel_scale() - 1.2) < .001);
  auto parked = seed;
  parked.timestamp_ = parked.imu_.meas_ts_ns = Stamp(.4);
  parked.nominal_state_.set_v(Eigen::Vector3d::Zero());
  Filter stationary;
  CHECK(stationary.SetInitialState(parked, parked.timestamp_));
  for (int i = 41; i <= 70; ++i) {
    auto imu = parked.imu_;
    imu.meas_ts_ns = Stamp(i * .01);
    CHECK(stationary.Predict(imu));
    CHECK(stationary.Update(wheel_observation(i * .01, 0)) ==
          ObservationUpdateResult::kAccepted);
  }
  CHECK(stationary.state().nominal_state_.wheel_scale() == 1.);
  CHECK(stationary.state().nominal_state_.v().norm() == 0.);
  CHECK(stationary.state().covariance_(StateLayout::ErrorWheelScale,
                                       StateLayout::ErrorWheelScale) == .04);
  ErrorState negative_scale;
  negative_scale.set_dwheel_scale(-2);
  auto invalid = seed.nominal_state_;
  CHECK(!invalid.InjectError(negative_scale));
  CHECK(invalid.vector() == seed.nominal_state_.vector());
  Predictor walk;
  CHECK(walk.SetState(seed));
  NoiseCovariance noise = NoiseCovariance::Zero();
  noise(StateLayout::WheelScaleNoise, StateLayout::WheelScaleNoise) = 1e-4;
  CHECK(walk.SetNoiseCovariance(noise));
  auto next = seed.imu_;
  next.meas_ts_ns = Stamp(.1);
  CHECK(walk.Predict(next));
  CHECK(std::abs(walk.state().covariance_(StateLayout::ErrorWheelScale,
                                          StateLayout::ErrorWheelScale) -
                 .04001) < 1e-12);
  CHECK(std::abs(walk.state().nominal_state_.p().x() - .1) < 1e-12);

  // 不同速度激励 + 独立位置约束，估计轮速尺度，并校验迟到轮速回放。
  auto measurement = [](double t) {
    Imu imu;
    imu.meas_ts_ns = Stamp(t);
    imu.acc = {1.4 * std::cos(.7 * t), 0, kStandardGravity};
    return imu;
  };
  seed.timestamp_ = Stamp(1);
  seed.imu_ = measurement(1);
  seed.nominal_state_.set_p({4 + 2 * (1 - std::cos(.7)) / .7, 0, 0});
  seed.nominal_state_.set_v({4 + 2 * std::sin(.7), 0, 0});
  seed.covariance_ = Covariance::Identity() * 1e-8;
  seed.covariance_(StateLayout::ErrorWheelScale, StateLayout::ErrorWheelScale) =
      .01;
  Filter ordered, delayed;
  CHECK(ordered.SetInitialState(seed, seed.timestamp_));
  CHECK(delayed.SetInitialState(seed, seed.timestamp_));
  std::deque<Observation> pending;
  for (int i = 101; i <= 2000; ++i) {
    double t = i * .01;
    auto imu = measurement(t);
    CHECK(ordered.Predict(imu) && delayed.Predict(imu));
    if (i % 10 == 4) {
      auto wheel = wheel_observation(t, 1.07 * (4 + 2 * std::sin(.7 * t)));
      CHECK(ordered.Update(wheel) == ObservationUpdateResult::kAccepted);
      pending.push_back(std::move(wheel));
    }
    if (i % 10 == 9) {
      Observation position;
      position.timestamp_ = imu.meas_ts_ns;
      position.measurement_ =
          Eigen::Vector3d(4 * t + 2 * (1 - std::cos(.7 * t)) / .7, 0, 0);
      position.noise_covariance_ = Eigen::Matrix3d::Identity() * .0004;
      position.linearize_ =
          [](const NominalState& state, const Eigen::VectorXd& z,
             Eigen::VectorXd& residual, ObservationMatrix& h) {
            residual = z - state.p();
            h = ObservationMatrix::Zero(3, StateLayout::ErrorStateDim);
            h.leftCols<3>().setIdentity();
            return true;
          };
      CHECK(ordered.Update(position) == ObservationUpdateResult::kAccepted);
      CHECK(delayed.Update(position) == ObservationUpdateResult::kAccepted);
    }
    while (!pending.empty() &&
           pending.front().timestamp_ + 150'000'000 <= imu.meas_ts_ns) {
      CHECK(delayed.Update(pending.front()) ==
            ObservationUpdateResult::kAccepted);
      pending.pop_front();
    }
  }
  for (const auto& wheel : pending)
    CHECK(delayed.Update(wheel) == ObservationUpdateResult::kAccepted);
  const auto& calibrated = ordered.state().nominal_state_;
  CHECK(std::abs(calibrated.wheel_scale() - 1.07) < .003);
  CHECK((calibrated.vector() - delayed.state().nominal_state_.vector()).norm() <
        1e-8);
  CHECK((ordered.state().covariance_ - delayed.state().covariance_).norm() <
        1e-8);
  std::cout << "online wheel calibration + zero-speed observability + "
               "process noise + delayed replay PASS k="
            << calibrated.wheel_scale() << '\n';
}
void CheckGravityAndWeights() {
  GravityConfig model;
  Eigen::Vector3d equator(0, 0, 0), pole(0, 90, 0),
      urban(-76.4848, 44.2239, 78.86);
  CHECK(std::abs(model.At(&equator).norm() - 9.7803253359) < 1e-10);
  CHECK(std::abs(model.At(&pole).norm() - 9.8321849379) < 1e-9);
  CHECK(model.At(&urban).norm() > 9.804 && model.At(&urban).norm() < 9.807);
  // 非默认重力必须同时用于中值和 RK4，静止时不能产生虚假速度。
  SensorState stationary;
  stationary.timestamp_ = Stamp(0);
  stationary.gravity_ = model.At(&urban);
  stationary.imu_.meas_ts_ns = stationary.timestamp_;
  stationary.nominal_state_.set_q(RotationExp({.1, -.07, .3}));
  stationary.imu_.acc =
      -(stationary.nominal_state_.q().conjugate() * stationary.gravity_);
  stationary.imu_.gyr.setZero();
  for (auto method : {Predictor::IntegrationMethod::kMidpoint,
                      Predictor::IntegrationMethod::kRK4}) {
    Predictor predictor;
    CHECK(predictor.SetState(stationary));
    for (int i = 1; i <= 100; ++i) {
      auto imu = stationary.imu_;
      imu.meas_ts_ns = Stamp(i * .01);
      CHECK(predictor.Predict(imu, method));
    }
    CHECK(predictor.state().nominal_state_.p().norm() < 1e-10);
    CHECK(predictor.state().nominal_state_.v().norm() < 1e-10);
  }
  auto fix = Fix(6);
  GnssPositionConfig standard, weighted;
  weighted.std_scale = {.5, .5, .25};
  auto a = GnssProcessor(standard).Process(fix);
  auto b = GnssProcessor(weighted).Process(fix);
  CHECK(a && b);
  CHECK(std::abs(b->noise_covariance_(0, 0) / a->noise_covariance_(0, 0) -
                 .25) < 1e-10);
  CHECK(std::abs(b->noise_covariance_(2, 2) / a->noise_covariance_(2, 2) -
                 .0625) < 1e-10);
  auto initial = State(0);
  initial.covariance_ *= 1e-6;
  Filter normal, fast;
  CHECK(normal.SetInitialState(initial, initial.timestamp_));
  CHECK(fast.SetInitialState(initial, initial.timestamp_));
  CHECK(normal.Predict(Measurement(.01)) && fast.Predict(Measurement(.01)));
  auto offset = Fix(.01);
  CoordinateTrans::GetInstance()->ENU2LLA({.5, 0, 0}, &offset.position);
  auto plain = GnssProcessor(standard).Process(offset);
  CHECK(plain);
  plain->noise_covariance_ = Eigen::Matrix3d::Identity() * .25;
  auto trusted = *plain;
  trusted.prior_position_std_floor_.setConstant(.1);
  CHECK(normal.Update(*plain) == ObservationUpdateResult::kAccepted);
  CHECK(fast.Update(trusted) == ObservationUpdateResult::kAccepted);
  CHECK(fast.state().nominal_state_.p().x() >
        100 * normal.state().nominal_state_.p().x());
  CHECK(Eigen::SelfAdjointEigenSolver<Covariance>(fast.state().covariance_)
            .eigenvalues()[0] >= 0);
  std::cout << "normal gravity, midpoint/RK4 consistency, per-axis GNSS "
               "weights, trusted-position covariance adaptation PASS\n";
}
void CheckMapFrame(const LocalizationConfig& config, const LidarFrame& frame,
                   const NominalState& state) {
  LidarProcessor map(config);
  map.Insert(frame, state);
  const auto before = map.MapSnapshot();
  auto historical = map.MakeObservation(frame, state);
  Observation::Information original, replay;
  CHECK(historical.information_model_ &&
        historical.information_model_(state, original));
  Eigen::Isometry3d correction = Eigen::Isometry3d::Identity();
  correction.translation() = Eigen::Vector3d(2, -1, .3);
  correction.linear() = RotationExp({.03, -.02, .2}).toRotationMatrix();
  const auto revision = map.MapRevision();
  map.ApplyWorldCorrection(correction);
  const auto after = map.MapSnapshot();
  CHECK(after.size() == before.size() && map.MapRevision() > revision);
  for (size_t i = 0; i < after.size(); ++i) {
    const Eigen::Vector3d expected =
        correction * Eigen::Vector3d(before[i].x, before[i].y, before[i].z);
    CHECK((expected - Eigen::Vector3d(after[i].x, after[i].y, after[i].z))
              .norm() < 1e-5);
  }
  auto shifted = state;
  shifted.set_p(correction * state.p());
  shifted.set_q(Eigen::Quaterniond(correction.linear()) * state.q());
  auto fresh = map.MakeObservation(frame, shifted);
  Observation::Information transformed;
  CHECK(fresh.information_model_ &&
        fresh.information_model_(shifted, transformed));
  CHECK(std::abs(transformed.cost - original.cost) < 1e-5);
  auto delayed = historical;
  RebaseLidarObservation(delayed, correction);
  Observation::Information rebased;
  CHECK(delayed.information_model_(shifted, rebased));
  CHECK(std::abs(rebased.cost - original.cost) < 1e-8);
  CHECK((rebased.matrix - transformed.matrix).norm() < 1e-5);
  CHECK(historical.information_model_(state, replay));
  CHECK((original.matrix - replay.matrix).norm() == 0);
  std::cout << "rigid local map frame, rotated covariances, stable old "
               "observation targets PASS\n";
}

void CheckStructuralGravity() {
  LioConfig config;
  StructuralGravity estimator(config);
  const auto rotation = RotationExp({.09, -.06, .4});
  const Eigen::Vector3d up = rotation.conjugate() * Eigen::Vector3d::UnitZ();
  std::vector<LidarSample> points;
  for (int wall = 0; wall < 2; ++wall) {
    const Eigen::Vector3d normal = rotation.conjugate() *
        (wall == 0 ? Eigen::Vector3d::UnitX().eval() : Eigen::Vector3d::UnitY().eval());
    const Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity() -
                                       .999 * normal * normal.transpose();
    for (int i = -4; i <= 4; ++i) {
      for (int j = -3; j <= 3; ++j) {
        const Eigen::Vector3d position = wall == 0
            ? Eigen::Vector3d(5, i, j) : Eigen::Vector3d(i, 6, j);
        points.push_back({rotation.conjugate() * position, covariance, 1});
      }
    }
    if (wall == 0) CHECK(!estimator.Estimate(points, up));
  }
  const auto gravity = estimator.Estimate(points, Eigen::Vector3d::UnitZ());
  CHECK(gravity && gravity->directions == 2);
  CHECK((gravity->up - up).norm() < 1e-10);
  auto observation = StructuralGravity::MakeObservation(Stamp(5), *gravity);
  SensorState state;
  state.timestamp_ = Stamp(5);
  state.nominal_state_.set_q(rotation);
  CHECK(observation.Linearize(state));
  CHECK(observation.residual_.norm() < 1e-10);
  for (int axis = 0; axis < 3; ++axis) {
    auto perturbed = state;
    Eigen::Vector3d delta = Eigen::Vector3d::Zero();
    delta[axis] = 1e-6;
    perturbed.nominal_state_.set_q(rotation * RotationExp(delta));
    auto shifted = StructuralGravity::MakeObservation(Stamp(5), *gravity);
    CHECK(shifted.Linearize(perturbed));
    CHECK(((observation.residual_ - shifted.residual_) / 1e-6 -
           observation.observation_matrix_.col(StateLayout::ErrorRotation + axis))
              .norm() < 1e-5);
  }
  auto yaw = state;
  yaw.nominal_state_.set_q(RotationExp({0, 0, 1.1}) * rotation);
  CHECK(observation.Linearize(yaw));
  CHECK(observation.residual_.norm() < 1e-10);
  ImuStaticStatistics stats;
  stats.begin = Stamp(0);
  const Eigen::Vector3d bias(.08, -.14, .035);
  for (int i = 0; i <= 500; ++i) {
    Imu imu;
    imu.meas_ts_ns = Stamp(i * .01);
    imu.acc = kStandardGravity * up + bias;
    imu.gyr = bg;
    stats.samples.Add(imu);
    stats.last = imu;
  }
  LocalizationConfig c;
  c.gravity.use_geodetic = false;
  StaticLidarSnapshot lidar;
  lidar.structural_gravity = gravity;
  lidar.gravity_timestamp = Stamp(5);
  const auto seed = MakeStaticSeed(c, stats, {}, lidar);
  CHECK(seed);
  CHECK((seed->state.nominal_state_.q().conjugate() * Eigen::Vector3d::UnitZ() -
         up).norm() < 1e-10);
  CHECK((seed->state.nominal_state_.ba() - bias).norm() < 1e-10);
  CHECK((seed->state.nominal_state_.bg() - bg).norm() < 1e-10);
  config.structural_gravity_enabled = false;
  CHECK(!StructuralGravity(config).Estimate(points, up));
  std::cout << "structural gravity: two walls, single-wall rejection, right Jacobian, "
               "free yaw and static accelerometer bias PASS\n";
}
}  // namespace
int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = true;
  try {
    // 非零姿态下验证右雅可比，避免四元数参数化与滤波误差约定不一致。
    Eigen::Vector3d r(.2, -.3, .1), d(1e-6, -2e-6, 3e-6);
    CHECK((RotationLog(RotationExp(r).conjugate() * RotationExp(r + d)) -
           RotationRightJacobian(r) * d)
              .norm() < 1e-10);
    std::vector<Imu> samples;
    for (int i = 0; i <= 1100; ++i) samples.push_back(Measurement(i * .01));
    auto segment = SliceImu(samples, Stamp(5.01), Stamp(6.17));
    CHECK(segment.front().meas_ts_ns == Stamp(5.01));
    PreintegratedImu pi;
    CHECK(pi.Integrate(segment, bg, ba, .001, .03));
    auto predicted = pi.Predict(State(5.01).nominal_state_);
    CHECK((predicted.p() - Truth(6.17).p).norm() < .002);
    CHECK(RotationLog(predicted.q().conjugate() * Truth(6.17).q).norm() < .001);
    auto shifted = segment;
    shifted[4].meas_ts_ns = shifted[3].meas_ts_ns;
    CHECK(!pi.Integrate(shifted, bg, ba, .001, .03));
    LocalizationConfig config;
    // 本合成场景只含短距离小角度运动；独立检查多方向激励门限。
    config.lio.require_motion_excitation = false;
    config.gravity.use_geodetic = false;
    config.enable_lidar = true;
    // 合成短程只采集 4 秒；实车默认在起步后收集 5 秒再优化。
    config.lio.window_duration_s = 4;
    config.lio.max_points = 500;
    config.lio.min_matches = 25;
    config.gnss_initialization.min_speed = 1.;
    config.gnss_initialization.min_satellites = 5;
    config.gnss_initialization.max_heading_std = .3;
    config.gnss_position.single_std_floor.setConstant(.03);
    config.gnss_initialization.velocity_std.setConstant(.03);
    config.gnss_initialization.accel_bias_std = .3;
    CoordinateTrans::GetInstance()->SetOrigin({120, 30, 10}, true);
    CheckStructuralGravity();
    CheckGravityAndWeights();
    CheckGnssLever();
    CheckWheelCalibration();
    CheckOnlineWheelCalibration();
    LidarProcessor lidar(config);
    auto cloud = Cloud(7);
    auto frame = lidar.Prepare(cloud, samples, State(7));
    CHECK(frame && frame->points.size() > 25);
    CheckMapFrame(config, *frame, State(7).nominal_state_);
    // 去畸变后的每个点在三面静态墙中的至少一个平面上。
    double worst = 0;
    for (const auto& p : frame->points) {
      auto s = Truth(7);
      Eigen::Vector3d w = s.q * p.position + s.p;
      worst =
          std::max(worst, std::min({std::abs(w.z() + 1.5), std::abs(w.y() - 3),
                                    std::abs(w.x() + 4)}));
    }
    CHECK(worst < .003);
    CHECK(!lidar.Prepare(cloud, SliceImu(samples, Stamp(6.95), Stamp(7)),
                         State(7)));
    lidar.Insert(*frame, State(7).nominal_state_);
    auto estimate = State(7).nominal_state_;
    estimate.set_p(estimate.p() + Eigen::Vector3d(.05, -.04, .03));
    estimate.set_q(estimate.q() * RotationExp({.01, -.01, .015}));
    CHECK(lidar.Align(*frame, estimate));
    CHECK((estimate.p() - Truth(7).p).norm() < .02);
    // 同一信息观测在重放时保持等价，检查间接零偏更新路径。
    Filter filter;
    auto initial = State(6);
    CHECK(filter.SetInitialState(initial, initial.timestamp_));
    for (int i = 601; i <= 700; ++i) CHECK(filter.Predict(samples[i]));
    auto obs = lidar.MakeObservation(*frame, filter.state().nominal_state_);
    CHECK(obs.information_model_);
    Observation::Information registration;
    CHECK(obs.information_model_(State(7).nominal_state_, registration));
    for (int axis = 0; axis < 3; ++axis) {
      CHECK(registration.matrix(axis, axis) <=
            1 / std::pow(config.lio.registration_position_std_m, 2) + 1e-5);
      CHECK(registration.matrix(axis + 6, axis + 6) <=
            1 / std::pow(config.lio.registration_rotation_std_rad, 2) + 1e-5);
    }
    CHECK(Eigen::SelfAdjointEigenSolver<Covariance>(registration.matrix)
              .eigenvalues()[0] > -1e-7);
    CHECK(filter.Update(obs) == ObservationUpdateResult::kAccepted);
    CHECK(filter.state().covariance_.allFinite());
    std::cout << "preintegration, time coverage, deskew, GICP, iterated "
                 "information update PASS\n";
    Filter ordered, delayed;
    CHECK(ordered.SetInitialState(initial, initial.timestamp_));
    CHECK(delayed.SetInitialState(initial, initial.timestamp_));
    for (int i = 601; i <= 700; ++i) {
      CHECK(ordered.Predict(samples[i]));
      CHECK(delayed.Predict(samples[i]));
    }
    Observation position;
    position.timestamp_ = Stamp(6.5);
    position.type_ = ObservationType::kGnss;
    position.measurement_ = Truth(6.5).p + Eigen::Vector3d(.01, -.01, .005);
    position.noise_covariance_ = Eigen::Matrix3d::Identity() * .01;
    position.linearize_ = [](const NominalState& s, const Eigen::VectorXd& z,
                             Eigen::VectorXd& r, ObservationMatrix& h) {
      r = z - s.p();
      h = ObservationMatrix::Zero(3, StateLayout::ErrorStateDim);
      h.leftCols<3>().setIdentity();
      return true;
    };
    CHECK(ordered.Update(position) == ObservationUpdateResult::kAccepted);
    CHECK(ordered.Update(obs) == ObservationUpdateResult::kAccepted);
    CHECK(delayed.Update(obs) == ObservationUpdateResult::kAccepted);
    CHECK(delayed.Update(position) == ObservationUpdateResult::kAccepted);
    CHECK((ordered.state().nominal_state_.vector() -
           delayed.state().nominal_state_.vector())
              .norm() < 1e-10);
    CHECK((ordered.state().covariance_ - delayed.state().covariance_).norm() <
          1e-10);
    std::cout << "delayed GNSS replays historical LiDAR identically PASS\n";
    // 同一时刻晚到的高方差观测先更新，相同方差保持到达顺序。
    std::vector<int> corrections;
    auto ranked = [&](int id, double variance) {
      Observation fix = position;
      fix.sensor_id_ = id;
      fix.noise_covariance_ = Eigen::Matrix3d::Identity() * variance;
      fix.linearize_ = [&, id](const NominalState& s, const Eigen::VectorXd& z,
                               Eigen::VectorXd& r, ObservationMatrix& h) {
        corrections.push_back(id);
        return position.linearize_(s, z, r, h);
      };
      return fix;
    };
    auto low = ranked(1, .01);
    auto high = ranked(2, .04);
    auto tied = ranked(3, .04);
    TimestampQueue<Observation> queue(3, Observation::UpdatePriority);
    CHECK(queue.Push(position.timestamp_, low));
    CHECK(queue.Push(position.timestamp_, high));
    CHECK(queue.Push(position.timestamp_, tied));
    auto earlier = low;
    earlier.timestamp_ -= 4'000'000'000ULL;
    CHECK(!queue.Push(earlier.timestamp_, earlier));
    CHECK(queue.Pop()->sensor_id_ == 2);
    CHECK(queue.Pop()->sensor_id_ == 3);
    CHECK(queue.Pop()->sensor_id_ == 1);
    CHECK(!queue.Pop());
    CHECK(queue.Push(position.timestamp_, low));
    CHECK(queue.Push(earlier.timestamp_, earlier));
    CHECK(queue.Pop()->timestamp_ == earlier.timestamp_);
    CHECK(queue.Pop()->timestamp_ == position.timestamp_);
    queue.SetEvictionEnabled(false);
    CHECK(queue.Push(position.timestamp_, low));
    CHECK(queue.Push(position.timestamp_, high));
    CHECK(queue.Push(position.timestamp_, tied));
    CHECK(queue.Push(earlier.timestamp_, earlier));
    queue.SetEvictionEnabled(true);
    CHECK(queue.Size() == 4);
    CHECK(queue.Pop()->timestamp_ == earlier.timestamp_);
    CHECK(queue.Pop()->sensor_id_ == 2);
    CHECK(queue.Pop()->sensor_id_ == 3);
    CHECK(queue.Pop()->sensor_id_ == 1);
    Filter by_variance, late_high;
    for (auto* f : {&by_variance, &late_high}) {
      CHECK(f->SetInitialState(initial, initial.timestamp_));
      for (int i = 601; i <= 700; ++i) CHECK(f->Predict(samples[i]));
    }
    const auto accepted = ObservationUpdateResult::kAccepted;
    CHECK(by_variance.Update(high) == accepted);
    CHECK(by_variance.Update(tied) == accepted);
    CHECK(by_variance.Update(low) == accepted);
    CHECK(late_high.Update(low) == accepted);
    CHECK(late_high.Update(high) == accepted);
    corrections.clear();
    const Observation* applied = nullptr;
    CHECK(late_high.Update(tied, &applied) == accepted);
    CHECK((corrections == std::vector<int>{2, 3, 1}));
    CHECK(applied && applied->sensor_id_ == 3 && std::isfinite(applied->nis_));
    CHECK((by_variance.state().nominal_state_.vector() -
           late_high.state().nominal_state_.vector()).norm() < 1e-10);
    CHECK((by_variance.state().covariance_ -
           late_high.state().covariance_).norm() < 1e-10);
    std::cout << "equal timestamp covariance order and delayed replay PASS\n";
    Filter capped(3);
    CHECK(capped.SetInitialState(initial, initial.timestamp_));
    for (int i : {601, 604, 612}) CHECK(capped.Predict(samples[i]));
    CHECK(!capped.StateAt(initial.timestamp_));
    CHECK(capped.history().begin()->first == Stamp(6.01));
    position.timestamp_ = Stamp(6.01);
    CHECK(capped.Update(position) == ObservationUpdateResult::kOutsideHistory);
    position.timestamp_ = Stamp(6.015);
    CHECK(capped.Update(position) == accepted);
    CHECK(capped.Predict(samples[613]));
    CHECK(!capped.StateAt(position.timestamp_));
    CHECK(capped.history().begin()->first == Stamp(6.04));
    std::cout << "count-based input and replay history retention PASS\n";
    InitializationWindow window;
    window.imus = samples;
    for (int k = 0; k <= 10; ++k) {
      double t = 5 + k * .5;
      InitializationFrame f;
      f.state = State(t);
      f.state.nominal_state_.set_ba(Eigen::Vector3d::Zero());
      f.state.nominal_state_.set_bg(bg + Eigen::Vector3d(.0003, -.0002, .0001));
      if (k > 0) f.lidar = lidar.Prepare(Cloud(t), samples, State(t));
      const auto fix = Fix(t);
      const auto sigma = GnssProcessor(config.gnss_position).PositionStd(fix);
      CHECK(sigma);
      Eigen::Vector3d enu;
      CHECK(CoordinateTrans::GetInstance()->ProjectPosition(
          fix.position, fix.height_is_ellipsoidal, &enu));
      f.gnss = InitializationGnssObservation{enu, *sigma};
      window.frames.push_back(std::move(f));
    }
    // 状态直接以 ENU 建模；优化前提供可修正的航向种子，不拟合位置轨迹。
    const auto heading = Truth(10).q.toRotationMatrix();
    window.heading =
        HeadingSeed{Stamp(10), std::atan2(heading(1, 0), heading(0, 0)), .02,
                    Truth(10).v, false};
    InitializationOptimizer optimizer(config);
    auto excitation_config = config;
    excitation_config.lio.require_motion_excitation = true;
    InitializationOptimizer excitation(excitation_config);
    CHECK(!excitation.HasSufficientExcitation(window));
    auto curved = window;
    for (size_t i = 0; i < curved.frames.size(); ++i) {
      const double angle =
          double(i) / (curved.frames.size() - 1) * std::acos(-1.) / 2;
      curved.frames[i].gnss->position =
          Eigen::Vector3d(20 * std::sin(angle), 20 * (1 - std::cos(angle)), 0);
    }
    for (auto& imu : curved.imus)
      imu.gyr = bg + Eigen::Vector3d(0, 0, std::acos(-1.) / 10);
    CHECK(excitation.HasSufficientExcitation(curved));
    // 光有 GNSS 横向抖动或只有角速度，不能替代一致的多方向运动。
    curved.imus = window.imus;
    CHECK(!excitation.HasSufficientExcitation(curved));
    std::cout << "motion alone insufficient; GNSS spread + independent IMU "
                 "turn excitation gate PASS\n";
    auto stationary = window;
    for (auto& frame : stationary.frames)
      frame.gnss->position = stationary.frames.front().gnss->position;
    CHECK(!optimizer.Solve(stationary, lidar));
    auto no_geometry = window;
    for (auto& f : no_geometry.frames) f.lidar.reset();
    CHECK(!optimizer.Solve(no_geometry, lidar));
    auto result = optimizer.Solve(window, lidar);
    CHECK(result);
    const auto enu_result = result->state;
    CHECK((enu_result.nominal_state_.p() - Truth(10).p).norm() < .1);
    CHECK(RotationLog(enu_result.nominal_state_.q().conjugate() * Truth(10).q)
              .norm() < .05);
    CHECK((enu_result.nominal_state_.v() - Truth(10).v).norm() < .1);
    CHECK((result->state.nominal_state_.ba() - ba).norm() < .15);
    CHECK(result->state.covariance_.diagonal().minCoeff() > 0);
    std::cout << "Ceres joint initialization PASS ba="
              << result->state.nominal_state_.ba().transpose()
              << " bg=" << result->state.nominal_state_.bg().transpose()
              << "\n";
    auto fixed_scan_config = config;
    fixed_scan_config.lio.redeskew_each_iteration = false;
    const auto fixed_scan =
        InitializationOptimizer(fixed_scan_config).Solve(window, lidar);
    CHECK(fixed_scan);
    CHECK((fixed_scan->state.nominal_state_.p() - Truth(10).p).norm() < .1);
    CHECK(RotationLog(fixed_scan->state.nominal_state_.q().conjugate() *
                      Truth(10).q).norm() < .05);
    CHECK(fixed_scan->state.covariance_.diagonal().minCoeff() > 0);
    std::cout << "joint initialization with first-pass deskew reused PASS\n";
    // 静止节点滑出后，零偏先验仍来自静止标定，不能变成运动跟踪的零偏。
    auto moving = window;
    moving.frames.erase(moving.frames.begin(), moving.frames.begin() + 2);
    moving.starts_static = false;
    moving.gyro_bias_prior =
        InitializationWindow::GyroBiasPrior{Stamp(5), bg, 3e-5};
    for (auto& frame : moving.frames)
      frame.state.nominal_state_.set_bg(bg +
                                        Eigen::Vector3d(.002, -.003, .004));
    auto precise_imu = config;
    precise_imu.lio.gyro_walk_floor = 1e-7;
    auto retained_prior =
        InitializationOptimizer(precise_imu).Solve(moving, lidar);
    CHECK(retained_prior);
    CHECK((retained_prior->state.nominal_state_.bg() - bg).norm() < 1e-4);
    CHECK((retained_prior->state.covariance_.block<3, 3>(9, 9)
               .diagonal()
               .maxCoeff() < 1e-8));
    std::cout << "sliding motion window retains static gyro-bias prior PASS\n";
    auto tilted = moving;
    InitializationWindow::StaticImuPrior independent;
    independent.timestamp = tilted.frames.front().state.timestamp_;
    independent.rotation = Truth(6).q;
    independent.bg = bg;
    independent.ba = ba;
    independent.covariance.topLeftCorner<3, 3>() =
        Eigen::Matrix3d::Identity() * .0004;
    independent.covariance.block<3, 3>(3, 3) =
        Eigen::Matrix3d::Identity() * 9e-10;
    independent.covariance.bottomRightCorner<3, 3>() =
        Eigen::Matrix3d::Identity() * .01;
    tilted.static_imu_prior = independent;
    for (auto& frame : tilted.frames) {
      const double t = (frame.state.timestamp_ - base) * 1e-9;
      frame.state.nominal_state_.set_q(Truth(t).q *
                                       RotationExp({.07, -.03, .02}));
      frame.state.nominal_state_.set_ba(ba + Eigen::Vector3d(.4, -.6, .1));
    }
    auto repaired = InitializationOptimizer(precise_imu).Solve(tilted, lidar);
    CHECK(repaired);
    CHECK(RotationLog(repaired->state.nominal_state_.q().conjugate() *
                      Truth(10).q)
              .norm() < .03);
    CHECK((repaired->state.nominal_state_.ba() - ba).norm() < .1);
    // 任意修改先验的 ENU yaw，重力方向约束和优化结果都不应改变。
    tilted.static_imu_prior->rotation =
        RotationExp({0, 0, 1.2}) * independent.rotation;
    auto yaw_free = InitializationOptimizer(precise_imu).Solve(tilted, lidar);
    CHECK(yaw_free);
    CHECK((repaired->state.nominal_state_.vector() -
           yaw_free->state.nominal_state_.vector())
              .norm() < 1e-5);
    std::cout << "independent static tilt/accel-bias prior repairs corrupted "
                 "moving seed without constraining ENU yaw PASS\n";
    if (argc > 1) {
      auto& detector = StationaryDetector::GetInstance();
      auto reset_detector = [&] {
        detector.Stop();
        CHECK(detector.Init(config.stationary, kStandardGravity));
      };
      auto feed_imu = [&](InitializationReplay& initializer, const Imu& imu) {
        detector.AddImu(imu);
        initializer.SetImu(imu);
      };
      {
        reset_detector();
        TimestampQueue<Observation> observations(10, Observation::UpdatePriority);
        TimestampQueue<Observation> graph(10);
        ImuHistory imus;
        GnssProcessor gnss(config, observations, &graph, &imus);
        const auto warmup = StationaryDetector::kWindowSamples;
        for (size_t i = 0; i < warmup - 1; ++i) {
          detector.AddImu(samples[i]);
          imus.Push(samples[i]);
        }
        CHECK(gnss.SetGnss(Fix(1.), samples[warmup - 2].meas_ts_ns));
        CHECK(!detector.Ready() && !observations.Pop() && !graph.Pop());
        for (size_t i = warmup - 1; i <= 300; ++i) {
          detector.AddImu(samples[i]);
          imus.Push(samples[i]);
        }
        auto stationary_fix = Fix(2.);
        stationary_fix.linear_velocity.setZero();
        CHECK(gnss.SetGnss(stationary_fix, samples[300].meas_ts_ns));
        CHECK(!observations.Pop() && !graph.Pop());
        auto moving_fix = Fix(3.);
        moving_fix.linear_velocity = Eigen::Vector3d(5., 0., 0.);
        CHECK(gnss.SetGnss(moving_fix, samples[300].meas_ts_ns));
        const auto check_queue = [&](TimestampQueue<Observation>& queue) {
          bool position = false, velocity = false;
          while (auto observation = queue.Pop()) {
            CHECK(observation->timestamp_ == moving_fix.measurement_time &&
                  observation->measurement_.size() == 3);
            if (observation->type_ == ObservationType::kGnss) position = true;
            if (observation->type_ == ObservationType::kGnssVelocity) velocity = true;
          }
          CHECK(position && velocity);
        };
        check_queue(observations);
        check_queue(graph);
        std::cout << "GNSS warmup, static statistics, position and velocity fan-out PASS\n";
      }
      {
        reset_detector();
        auto calibration_config = config;
        calibration_config.gnss_initialization.static_reference_lla =
            Eigen::Vector3d(120, 30, 10);
        StaticGnssCalibration gnss_calibration;
        StaticLidarCalibration lidar_calibration(calibration_config);
        const Eigen::Vector3d injected_bias(.4, -.2, .1);
        for (int i = 0; i <= 500; ++i) {
          const double t = i * .01;
          detector.AddImu(samples[i]);
          if (i % 50 == 0) {
            auto fix = Fix(t);
            const Eigen::Vector3d offset =
                injected_bias + Eigen::Vector3d(.02 * ((i / 50) % 3 - 1), 0, 0);
            CHECK(
                CoordinateTrans::GetInstance()->ENU2LLA(offset, &fix.position));
            gnss_calibration.Add(fix, calibration_config.gnss_initialization);
            if (i > 0) lidar_calibration.Add(Cloud(t));
          }
        }
        gnss_calibration.FinishOrigin(calibration_config.gnss_initialization);
        const auto stats = detector.LastStationaryStatistics();
        CHECK(stats);
        const auto seed = MakeStaticSeed(
            calibration_config, *stats,
            gnss_calibration.Snapshot(calibration_config.gnss_initialization),
            lidar_calibration.Snapshot());
        CHECK(seed && seed->reference_frames.size() == 3);
        CHECK(seed->reference_frames.front().full_reference &&
              seed->reference_frames.front().full_reference->size() ==
                  seed->reference_frames.front().raw->cloud.size());
        const auto& gnss = seed->gnss_statistics.at(GnssStatus::RTK_INTEGER);
        CHECK(gnss.has_surveyed_reference && gnss.samples == 11);
        CHECK((gnss.offset_enu_m - injected_bias).norm() < .004);
        CHECK(gnss.std_enu_m.x() > .01 && gnss.std_enu_m.x() < .025);
        std::cout << "static IMU, surveyed GNSS offset/std and LiDAR reference "
                     "PASS\n";
      }
      {
        reset_detector();
        auto full_config = config;
        full_config.lio.window_duration_s = 20;
        // 直行用例用略紧的静止零偏先验来检查异步取样和窗口长度。
        full_config.gnss_initialization.accel_bias_std = .29;
        auto trajectory = [](double t) {
          Pose pose;
          const double elapsed = std::max(0., t - 5.);
          const double accelerating = std::min(elapsed, 2.);
          pose.q = RotationExp({0, 0, .8});
          pose.p = pose.q * Eigen::Vector3d(.25 * accelerating * accelerating +
                                                std::max(0., elapsed - 2.),
                                            0, 0);
          pose.v = pose.q * Eigen::Vector3d(.5 * accelerating, 0, 0);
          pose.a = pose.q *
                   Eigen::Vector3d(elapsed > 0 && elapsed < 2 ? .5 : 0, 0, 0);
          return pose;
        };
        StaticGnssCalibration static_gnss;
        StaticLidarCalibration static_lidar(full_config);
        for (int i = 0; i <= 500; ++i) {
          detector.AddImu(samples[i]);
          if (i % 50 == 0) {
            static_gnss.Add(Fix(i * .01), full_config.gnss_initialization);
            if (i > 0) static_lidar.Add(Cloud(i * .01));
          }
        }
        static_gnss.FinishOrigin(full_config.gnss_initialization);
        const auto stats = detector.LastStationaryStatistics();
        CHECK(stats);
        auto seed = MakeStaticSeed(
            full_config, *stats,
            static_gnss.Snapshot(full_config.gnss_initialization),
            static_lidar.Snapshot());
        CHECK(seed && seed->reference_frames.size() == 3);
        ImuHistory motion_imus;
        motion_imus.Push(seed->state.imu_);
        TimestampQueue<Observation> observations(1000, Observation::UpdatePriority);
        GnssProcessor motion_gnss(full_config.gnss_position,
                                  full_config.gnss_to_imu.translation());
        MapWorker motion_map(full_config);
        LidarWorker motion_lidar(full_config, observations);
        InitializationOptimizer optimizer(full_config);
        LidarProcessor matching(full_config);
        MotionInitializer motion(full_config, motion_imus, &motion_map);
        CHECK(motion.Start(std::move(*seed), Stamp(5.01)));
        const auto scene = Scene();
        std::optional<InitializationResult> result;
        for (int i = 501; i <= 2600 && !result; ++i) {
          const double t = i * .01;
          const auto pose = trajectory(t);
          auto imu = Measurement(t);
          imu.gyr = bg;
          imu.acc = pose.q.conjugate() * (pose.a - StandardGravityEnu()) + ba;
          detector.AddImu(imu);
          motion_imus.Push(imu);
          CHECK(motion.AddImu(imu));
          if (i % 50 == 1) {
            const double sample_time = t - .003;
            const auto sample = trajectory(sample_time);
            auto fix = Fix(sample_time);
            CHECK(CoordinateTrans::GetInstance()->ENU2LLA(sample.p,
                                                          &fix.position));
            fix.linear_velocity = sample.v;
            auto observation = motion_gnss.Process(fix, true);
            CHECK(observation);
            observations.Push(fix.measurement_time, std::move(*observation));
          }
          if (i % 30 == 10) {
            auto cloud = std::make_shared<PointCloud>();
            cloud->meas_ts_ns = Stamp(t - .003);
            cloud->has_point_time = true;
            for (size_t j = 0; j < scene.size(); ++j) {
              const double offset = -.099 + .098 * double(j) / scene.size();
              const auto point_pose = trajectory(t - .003 + offset);
              const Eigen::Vector3d p =
                  point_pose.q.conjugate() * (scene[j] - point_pose.p);
              cloud->cloud.emplace_back(p.x(), p.y(), p.z(), 1);
              cloud->point_time_offsets_s.push_back(offset);
            }
            CHECK(motion_lidar.SetPointCloud(std::move(cloud)));
            CHECK(motion_lidar.AdvanceInitialization(motion_imus, Stamp(5.01)));
            motion_lidar.Flush();
          }
          while (auto observation = observations.Pop()) {
            if (observation->type_ == ObservationType::kLidar) {
              CHECK(observation->lidar_ && observation->lidar_->frame->raw);
              CHECK(observation->lidar_->frame->points.empty());
            }
            motion.AddObservation(std::move(*observation));
          }
          if (i % 10 == 0) {
            if (auto window = motion.PrepareWindow())
              result = optimizer.Solve(*window, matching);
          }
          if (i < 2501) CHECK(!result);
        }
        CHECK(result && result->frames.size() <= full_config.lio.max_keyframes);
        CHECK(result->state.timestamp_ - result->frames.front().state.timestamp_ <=
              20'000'000'000ULL);
        CHECK(result->state.timestamp_ >= Stamp(25.01));
        for (const auto& frame : result->frames)
          CHECK(frame.state.imu_.meas_ts_ns == frame.state.timestamp_);
        CHECK((result->state.nominal_state_.p() -
               trajectory((result->state.timestamp_ - base) * 1e-9).p)
                  .norm() < .2);
        std::cout << "20s motion collection, asynchronous alignment and node "
                     "cap PASS\n";
      }
      reset_detector();
      auto short_window_config = config;
      short_window_config.lio.window_duration_s = 1;
      InitializationReplay initializer(short_window_config);
      std::optional<InitializationResult> initialized;
      for (int i = 0; i <= 1100 && !initialized; ++i) {
        double t = i * .01;
        feed_imu(initializer, samples[i]);
        if (i % 10 == 0) initializer.SetGnss(Fix(t));
        if (i >= 505 && i % 20 == 5) initializer.SetPointCloud(Cloud(t));
        if (i % 10 == 0) initialized = initializer.Process();
      }
      CHECK(initialized);
      CHECK(initialized->frames.back().state.timestamp_ -
                initialized->frames.front().state.timestamp_ <= 1'000'000'000ULL);
      const auto start = initialized->frames.front().state.timestamp_;
      const auto end = initialized->frames.back().state.timestamp_;
      CHECK(initialized->replayed_filter &&
            initialized->replayed_filter->StateAt(start + (end - start) / 2));
      CHECK(initializer.BootstrapState());
      CHECK(initializer.IsInitialized());
      CHECK(initialized->heading.timestamp <= initialized->state.timestamp_);
      CHECK((initialized->state.nominal_state_.p() -
             Truth(double(initialized->state.timestamp_ - base) * 1e-9).p)
                .norm() < .2);
      std::cout << "static -> ENU seed -> 1s joint optimization PASS\n";

      // 静止 IMU 可以整批送入，GNSS 在车辆起步后才恢复。
      reset_detector();
      InitializationReplay delayed_gnss(config);
      for (int i = 0; i <= 500; ++i) feed_imu(delayed_gnss, samples[i]);
      CHECK(!delayed_gnss.Process());
      CHECK(delayed_gnss.stage() == InitializationStage::kWaitingForMotion);
      auto static_state = delayed_gnss.BootstrapState();
      CHECK(static_state && static_state->timestamp_ == Stamp(5));
      CHECK(RotationLog(static_state->nominal_state_.q()).norm() < .01);
      std::optional<InitializationResult> delayed_result;
      for (int i = 501; i <= 1300 && !delayed_result; ++i) {
        const double t = i * .01;
        feed_imu(delayed_gnss, Measurement(t));
        if (i >= 650 && i % 50 == 0) delayed_gnss.SetGnss(Fix(t));
        if (i % 50 == 10) delayed_gnss.SetPointCloud(Cloud(t));
        if (i % 20 == 0) delayed_result = delayed_gnss.Process();
      }
      CHECK(delayed_result);
      const auto delayed_truth =
          Truth(double(delayed_result->state.timestamp_ - base) * 1e-9);
      CHECK(
          (delayed_result->state.nominal_state_.p() - delayed_truth.p).norm() <
          .2);
      std::cout
          << "batched static IMU -> late GNSS -> ENU initialization PASS\n";

      // 接收机速度缺失时，位置差分需提供可用的备用航向，仍必须完成图优化。
      reset_detector();
      InitializationReplay difference_initializer(config);
      std::optional<InitializationResult> difference;
      for (int i = 0; i <= 1300 && !difference; ++i) {
        const double t = i * .01;
        feed_imu(difference_initializer, Measurement(t));
        if (i % 50 == 0) {
          auto fix = Fix(t);
          fix.linear_velocity.setConstant(
              std::numeric_limits<double>::quiet_NaN());
          difference_initializer.SetGnss(fix);
        }
        if (i >= 510 && i % 50 == 10)
          difference_initializer.SetPointCloud(Cloud(t));
        if (i % 10 == 0) difference = difference_initializer.Process();
      }
      CHECK(difference && difference->heading.from_position_difference);
      std::cout
          << "missing receiver velocity -> position-difference seed PASS\n";

      // 大航向初值与非零杆臂：历史地图和状态必须一起重建。
      initial_heading = -3.0;
      auto lever_config = config;
      lever_config.gnss_to_imu.translation() = Eigen::Vector3d(.8, -.3, .5);
      reset_detector();
      InitializationReplay lever_initializer(lever_config);
      std::optional<InitializationResult> lever_result;
      for (int i = 0; i <= 1100 && !lever_result; ++i) {
        const double t = i * .01;
        feed_imu(lever_initializer, Measurement(t));
        if (i % 50 == 0) {
          auto fix = Fix(t);
          const auto truth = Truth(t);
          CoordinateTrans::GetInstance()->ENU2LLA(
              truth.p + truth.q * lever_config.gnss_to_imu.translation(),
              &fix.position);
          fix.linear_velocity =
              truth.v +
              truth.q * Eigen::Vector3d(0, 0, truth.rate)
                            .cross(lever_config.gnss_to_imu.translation());
          lever_initializer.SetGnss(fix);
        }
        if (i >= 510 && i % 50 == 10) lever_initializer.SetPointCloud(Cloud(t));
        if (i % 10 == 0) lever_result = lever_initializer.Process();
      }
      CHECK(lever_result);
      const auto lever_truth =
          Truth(double(lever_result->state.timestamp_ - base) * 1e-9);
      CHECK((lever_result->state.nominal_state_.p() - lever_truth.p).norm() <
            .2);
      CHECK(RotationLog(lever_result->state.nominal_state_.q().conjugate() *
                        lever_truth.q)
                .norm() < .05);
      initial_heading = .8;
      std::cout << "large yaw correction, nonzero lever, ENU frame/map "
                   "consistency PASS\n";

      // 上电等待一分钟后再启动；不丢失静止种子，不依赖原窗口内的 50m 跨度。
      reset_detector();
      InitializationReplay parked_initializer(config);
      std::optional<InitializationResult> parked;
      for (int i = 0; i <= 7100 && !parked; ++i) {
        const double t = i * .01, physical = std::max(0., t - 60);
        auto imu = Measurement(physical);
        imu.meas_ts_ns = Stamp(t);
        imu.meas_ts_s = imu.meas_ts_ns * 1e-9;
        feed_imu(parked_initializer, imu);
        if (i % 50 == 0) {
          auto fix = Fix(physical);
          fix.measurement_time = Stamp(t);
          parked_initializer.SetGnss(fix);
        }
        if (i >= 510 && i % 50 == 10) {
          auto cloud = std::make_shared<PointCloud>(*Cloud(physical));
          cloud->meas_ts_ns = Stamp(t);
          parked_initializer.SetPointCloud(cloud);
        }
        if (i % 10 == 0) parked = parked_initializer.Process();
        if (t < 65) CHECK(!parked);
      }
      CHECK(parked);
      CHECK(parked->state.timestamp_ >= Stamp(65));
      std::cout << "60s parked startup -> bounded motion window -> "
                   "initialization PASS\n";
      detector.Stop();
    }

    if (argc > 2) {
      config.use_nonholonomic_constraints = true;
      config.wheel_speed_unsigned = true;
      config.wheel_speed_std_dev = .3;
      if (argc > 3) {
        config.visualization.enabled = true;
        config.visualization.recording_path = argv[3];
      }
      if (argc > 4) {
        config.visualization.enabled = false;
        config.recording.enabled = true;
        config.recording.directory = argv[4];
      }
      LocSystem system(config);
      for (int i = 0; i <= 1500; ++i) {
        double t = i * .01;
        CHECK(system.SetImu(Measurement(t)));
        if (argc > 3 && i % 2 == 0) {
          const auto truth = Truth(t);
          ReferenceState reference;
          reference.timestamp = Stamp(t);
          reference.geodetic = false;
          reference.position = truth.p;
          reference.orientation = truth.q;
          CHECK(system.SetReference(reference));
        }
        if (i == 550) {
          for (int wait = 0; wait < 100 && !system.BootstrapState(); ++wait)
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
          CHECK(system.BootstrapState());
          CHECK(!system.state());
          CHECK(!system.WorldAligned());
        }
        if (i % 50 == 0) system.SetGnss(Fix(t));
        if (i % 5 == 1) {
          Can wheel;
          wheel.meas_ts_ns = Stamp(t);
          wheel.velocity_rl = wheel.velocity_rr = 1.08 * Truth(t).v.norm();
          CHECK(system.SetCan(wheel));
        }
        if (i >= 510 && i % 50 == 10) system.SetPointCloud(*Cloud(t));
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      for (int attempt = 0; attempt < 200; ++attempt) {
        auto state = system.state();
        if (system.WorldAligned() && state && state->timestamp_ == Stamp(15))
          break;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      CHECK(system.WorldAligned());
      auto local = system.BootstrapState();
      CHECK(local);
      auto state = system.state();
      CHECK(state && state->timestamp_ == Stamp(15));
      CHECK((state->nominal_state_.p() - local->nominal_state_.p()).norm() <
            1e-12);
      auto historical = system.StateAt(Stamp(14.8));
      CHECK(historical);
      CHECK((historical->nominal_state_.p() - Truth(14.8).p).norm() < 1.0);
      CHECK((state->nominal_state_.p() - Truth(15).p).norm() < 1.0);
      CHECK(std::abs(state->nominal_state_.wheel_scale() - 1.08) < .04);
      CHECK(!system.SetGnss(Fix(14.99)));
      Can late_wheel;
      late_wheel.meas_ts_ns = Stamp(14.96);
      CHECK(!system.SetCan(late_wheel));
      late_wheel.meas_ts_ns = Stamp(14.95);
      CHECK(!system.SetCan(late_wheel));
      std::cout << "SDK async inputs, initialization handoff, continuous LIO "
                   "PASS error="
                << (state->nominal_state_.p() - Truth(15).p).norm() << "\n";
    }
    // 旧 GNSS 模式也由工作线程推进，不依赖同步 SetGnss 副作用。
    if (argc > 2) {
      auto legacy = config;
      legacy.enable_lidar = false;
      legacy.visualization.enabled = false;
      legacy.recording.enabled = false;
      LocSystem system(legacy);
      bool gnss_ok = true, wheel_ok = true, imu_ok = true;
      std::thread gnss([&] {
        for (int i = 0; i <= 1000; i += 50) {
          if (!system.SetGnss(Fix(i * .01))) gnss_ok = false;
          std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
      });
      std::thread wheel([&] {
        for (int i = 0; i <= 1000; i += 10) {
          const double t = i * .01;
          Can can;
          can.meas_ts_ns = Stamp(t);
          can.velocity_rl = can.velocity_rr = Truth(t).v.norm();
          if (!system.SetCan(can)) wheel_ok = false;
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      });
      for (int i = 0; i <= 1000; ++i) {
        if (!system.SetImu(Measurement(i * .01))) imu_ok = false;
        if (i % 10 == 0)
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      gnss.join();
      wheel.join();
      CHECK(gnss_ok && wheel_ok && imu_ok);
      for (int i = 0; i < 100 && !system.WorldAligned(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      CHECK(system.WorldAligned());
      CHECK(system.state());
      std::cout << "legacy GNSS initialization with concurrent sensor inputs PASS\n";
    }
    lidar.Reset();
    Observation::Information retained;
    CHECK(obs.information_model_(State(7).nominal_state_, retained));
    CHECK((retained.matrix - registration.matrix).norm() == 0);
    std::cout << "frame-correlated geometry information bound and immutable "
                 "replay targets PASS\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "FAIL " << e.what() << '\n';
    return 1;
  }
}
