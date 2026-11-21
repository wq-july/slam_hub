#include <cmath>
#include <iostream>
#include <stdexcept>

#include "common/gravity.hpp"
#include "common/transform/coordinate.hpp"
#include "common/transform/reference_projector.hpp"

using namespace SLAM::Localization;
void Check(bool b) {
  if (!b) throw std::runtime_error("Geodesy check failed");
}
int main() {
  auto* coordinates = CoordinateTrans::GetInstance();
  Eigen::Vector3d origin(-76.4848, 44.2239, 80);
  constexpr uint64_t anchor_time = 1'000'000'000;
  ReferenceProjector early(Eigen::Isometry3d::Identity(), {0, 0, .1});
  ReferenceState early_ref;
  early_ref.geodetic = true;
  early_ref.timestamp = anchor_time;
  early_ref.position = origin + Eigen::Vector3d(0, 0, 29.9);
  early.Observe(early_ref);
  Check(!early.Project(early_ref));
  Check(coordinates->SetOrigin(origin, false, anchor_time));
  Check(early.Project(early_ref) &&
        std::abs(*early.height_offset() - 30) < 1e-10);
  Eigen::Vector3d at_origin;
  Check(coordinates->ProjectPosition(origin, false, &at_origin));
  Check(at_origin.norm() < 1e-8);
  for (double distance : {100., 1000., 10000.}) {
    Eigen::Vector3d lla;
    Check(coordinates->ENU2LLA({distance, 0, 0}, &lla));
    const double tangent_height = lla.z();
    lla.z() = origin.z();  // 同一 MSL 高程，不等于同一 ENU Up。
    Eigen::Vector3d flat, higher;
    Check(coordinates->ProjectPosition(lla, false, &flat));
    Check(flat.z() < 0 && std::abs(flat.z() + tangent_height) < 1e-4);
    lla.z() += 2;
    Check(coordinates->ProjectPosition(lla, false, &higher));
    Check(std::abs(higher.z() - flat.z() - 2) < 1e-10);
    Check((higher.head<2>() - flat.head<2>()).norm() == 0);
  }
  Eigen::Vector3d invalid;
  Check(!coordinates->ProjectPosition(origin, true, &invalid));
  ReferenceProjector reference(Eigen::Isometry3d::Identity(), {0, 0, .1});
  ReferenceState ref;
  ref.geodetic = true;
  ref.timestamp = anchor_time;
  ref.position = origin;
  ref.position.z() += 30 - .1;  // 椭球高比 MSL 高 30m，参考点在天线下方 0.1m。
  Check(!reference.Project(ref));
  reference.Observe(ref);
  Check(reference.height_offset() &&
        std::abs(*reference.height_offset() - 30) < 1e-10);
  auto projected = reference.Project(ref);
  Check(projected && std::abs(projected->position.z() + .1) < 1e-8);
  auto later = ref;
  later.timestamp += 100'000'000;
  later.position.z() += 2;
  later.orientation =
      Eigen::Quaterniond(Eigen::AngleAxisd(.4, Eigen::Vector3d::UnitZ()));
  reference.Observe(later);
  auto moved = reference.Project(later);
  Check(moved && std::abs(moved->position.z() - 1.9) < 1e-8 &&
        moved->orientation.isApprox(later.orientation, 1e-12));
  Check(std::abs(*reference.height_offset() - 30) < 1e-10);
  // 起点没有同步参考时，不能用后来的首帧或里程计位置伪造高度锚点。
  ReferenceProjector missing;
  missing.Observe(later);
  Check(!missing.Project(later));
  // 已经是 ENU 的参考原样保留误差，不会因短轨迹而等待或被自动拉齐。
  ReferenceState enu;
  enu.timestamp = 2'000'000'000;
  enu.position = {5, -2, 3};
  Check(reference.Project(enu)->position.isApprox(enu.position, 1e-12));
  auto raised = origin;
  raised.z() += 100;
  GravityConfig gravity;
  Check(std::abs(gravity.At(&origin).norm() - gravity.At(&raised).norm() -
                 .0003086) < 1e-10);
  std::cout << "MSL height datum, ENU curvature to 10km, vertical increments, "
               "normal gravity, shared INS origin, mixed-height datum, no pose "
               "fitting PASS\n";
}
