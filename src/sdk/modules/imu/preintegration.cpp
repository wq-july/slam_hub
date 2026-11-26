#include "modules/imu/preintegration.hpp"

#include <algorithm>
#include <cmath>
namespace SLAM::Localization {
Eigen::Matrix3d SkewMatrix(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}
Eigen::Quaterniond RotationExp(const Eigen::Vector3d& v) {
  double a = v.norm();
  return a < 1e-12 ? Eigen::Quaterniond(1, v.x() / 2, v.y() / 2, v.z() / 2)
                         .normalized()
                   : Eigen::Quaterniond(Eigen::AngleAxisd(a, v / a));
}
Eigen::Vector3d RotationLog(Eigen::Quaterniond q) {
  q.normalize();
  if (q.w() < 0) q.coeffs() = -q.coeffs();
  double s = q.vec().norm();
  if (s < 1e-12) return 2 * q.vec();
  return q.vec() * (2 * std::atan2(s, q.w()) / s);
}
Eigen::Matrix3d RotationRightJacobian(const Eigen::Vector3d& v) {
  double a = v.norm();
  auto s = SkewMatrix(v);
  if (a < 1e-6) return Eigen::Matrix3d::Identity() - .5 * s + s * s / 6;
  return Eigen::Matrix3d::Identity() - (1 - std::cos(a)) / (a * a) * s +
         (a - std::sin(a)) / (a * a * a) * s * s;
}
std::optional<Imu> InterpolateImu(const Imu& before, const Imu& at_or_after,
                                 uint64_t time) {
  if (time < before.meas_ts_ns || time > at_or_after.meas_ts_ns) return {};
  Imu out = at_or_after;
  if (at_or_after.meas_ts_ns != time) {
    const auto dt = at_or_after.meas_ts_ns - before.meas_ts_ns;
    if (dt > 100'000'000) return {};
    const double f = double(time - before.meas_ts_ns) / dt;
    out.acc = before.acc + f * (at_or_after.acc - before.acc);
    out.gyr = before.gyr + f * (at_or_after.gyr - before.gyr);
  }
  out.meas_ts_ns = time;
  out.meas_ts_s = time * 1e-9;
  if (!out.acc.allFinite() || !out.gyr.allFinite()) return {};
  return out;
}

std::optional<Imu> InterpolateImu(const std::vector<Imu>& samples, uint64_t t) {
  const auto right = std::lower_bound(
      samples.begin(), samples.end(), t,
      [](const Imu& imu, uint64_t time) { return imu.meas_ts_ns < time; });
  if (right == samples.end()) return {};
  const auto left = right == samples.begin() ? right : std::prev(right);
  return InterpolateImu(*left, *right, t);
}
std::vector<Imu> SliceImu(const std::vector<Imu>& samples, uint64_t begin,
                          uint64_t end) {
  std::vector<Imu> out;
  if (begin >= end) return out;
  auto a = InterpolateImu(samples, begin), b = InterpolateImu(samples, end);
  if (!a || !b) return out;
  out.push_back(*a);
  for (auto i = std::upper_bound(
           samples.begin(), samples.end(), begin,
           [](uint64_t t, const Imu& i) { return t < i.meas_ts_ns; });
       i != samples.end() && i->meas_ts_ns < end; ++i)
    out.push_back(*i);
  out.push_back(*b);
  for (size_t i = 1; i < out.size(); ++i)
    if (out[i].meas_ts_ns - out[i - 1].meas_ts_ns > 100'000'000) return {};
  return out;
}
namespace {
bool Accumulate(const std::vector<Imu>& s, const Eigen::Vector3d& bg,
                const Eigen::Vector3d& ba, PreintegratedImu& out, double ng,
                double na, bool covariance) {
  out.dt = 0;
  out.rotation.setIdentity();
  out.position.setZero();
  out.velocity.setZero();
  out.covariance.setZero();
  if (s.size() < 2) return false;
  for (size_t i = 1; i < s.size(); ++i) {
    if (s[i].meas_ts_ns <= s[i - 1].meas_ts_ns ||
        s[i].meas_ts_ns - s[i - 1].meas_ts_ns > 100'000'000 ||
        !s[i].acc.allFinite() || !s[i].gyr.allFinite() ||
        !s[i - 1].acc.allFinite() || !s[i - 1].gyr.allFinite())
      return false;
    double dt = (s[i].meas_ts_ns - s[i - 1].meas_ts_ns) * 1e-9;
    Eigen::Vector3d w = .5 * (s[i - 1].gyr + s[i].gyr) - bg;
    Eigen::Matrix3d r = out.rotation.toRotationMatrix(),
                    mid = r * RotationExp(w * dt / 2).toRotationMatrix();
    Eigen::Vector3d a = .5 * (s[i - 1].acc + s[i].acc) - ba;
    if (covariance) {
      Eigen::Matrix<double, 9, 9> f = Eigen::Matrix<double, 9, 9>::Identity();
      f.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity() * dt;
      f.block<3, 3>(0, 6) = -.5 * mid * SkewMatrix(a) * dt * dt;
      f.block<3, 3>(3, 6) = -mid * SkewMatrix(a) * dt;
      f.block<3, 3>(6, 6) = RotationExp(-w * dt).toRotationMatrix();
      Eigen::Matrix<double, 9, 6> g = Eigen::Matrix<double, 9, 6>::Zero();
      g.block<3, 3>(0, 3) = .5 * mid * dt;
      g.block<3, 3>(3, 3) = mid;
      g.block<3, 3>(6, 0) = Eigen::Matrix3d::Identity();
      Eigen::Matrix<double, 6, 1> noise;
      noise << ng * ng, ng * ng, ng * ng, na * na, na * na, na * na;
      out.covariance = (f * out.covariance * f.transpose() +
                        dt * g * noise.asDiagonal() * g.transpose())
                           .eval();
    }
    out.position += out.velocity * dt + .5 * mid * a * dt * dt;
    out.velocity += mid * a * dt;
    out.rotation = (out.rotation * RotationExp(w * dt)).normalized();
    out.dt += dt;
  }
  return true;
}
}  // namespace
bool PreintegratedImu::Integrate(const std::vector<Imu>& s,
                                 const Eigen::Vector3d& gyro,
                                 const Eigen::Vector3d& accel, double ng,
                                 double na) {
  if (!gyro.allFinite() || !accel.allFinite() || !std::isfinite(ng) ||
      !std::isfinite(na) || ng <= 0 || na <= 0)
    return false;
  bg = gyro;
  ba = accel;
  if (!Accumulate(s, bg, ba, *this, ng, na, true)) return false;
  // 初始化窗口规模较小，中心差分预计算零偏雅可比；求解内不重复积分。
  constexpr double eps = 1e-5;
  for (int j = 0; j < 6; ++j) {
    Eigen::Vector3d dg = Eigen::Vector3d::Zero(), da = dg;
    if (j < 3)
      dg[j] = eps;
    else
      da[j - 3] = eps;
    PreintegratedImu p, m;
    Accumulate(s, bg + dg, ba + da, p, ng, na, false);
    Accumulate(s, bg - dg, ba - da, m, ng, na, false);
    bias_jacobian.block<3, 1>(0, j) = (p.position - m.position) / (2 * eps);
    bias_jacobian.block<3, 1>(3, j) = (p.velocity - m.velocity) / (2 * eps);
    bias_jacobian.block<3, 1>(6, j) =
        RotationLog(m.rotation.conjugate() * p.rotation) / (2 * eps);
  }
  covariance.diagonal().array() += 1e-12;
  return covariance.allFinite() && bias_jacobian.allFinite();
}
NominalState PreintegratedImu::Predict(const NominalState& s,
                                       const Eigen::Vector3d& g) const {
  NominalState out = s;
  out.set_p(s.p() + s.v() * dt + .5 * g * dt * dt + s.q() * position);
  out.set_v(s.v() + g * dt + s.q() * velocity);
  out.set_q(s.q() * rotation);
  return out;
}
}  // namespace SLAM::Localization
