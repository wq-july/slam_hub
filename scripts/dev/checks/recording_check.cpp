#include <pcl/io/pcd_io.h>

#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>

#include "common/transform/reference_projector.hpp"
#include "modules/system/recording/result_recorder.hpp"
using namespace SLAM::Localization;
namespace fs = std::filesystem;
namespace {
constexpr uint64_t base = 1'700'000'000'123'456'789ULL;
uint64_t Stamp(int i) { return base + uint64_t(i) * 10'000'000; }
void Check(bool value) {
  if (!value) throw std::runtime_error("Recording check failed");
}
std::vector<std::vector<std::string>> Rows(const fs::path& path) {
  std::ifstream file(path);
  Check(bool(file));
  std::string line;
  std::getline(file, line);
  std::vector<std::vector<std::string>> out;
  while (std::getline(file, line)) {
    std::istringstream row(line);
    std::vector<std::string> values;
    std::string value;
    while (std::getline(row, value, ',')) values.push_back(value);
    out.push_back(std::move(values));
  }
  return out;
}
std::string Text(const fs::path& path) {
  std::ifstream in(path);
  return {std::istreambuf_iterator<char>(in), {}};
}
SensorState State(int i) {
  SensorState s;
  s.timestamp_ = Stamp(i);
  s.nominal_state_.set_p({i * .1, 0, 0});
  return s;
}
std::shared_ptr<const PointCloud::PclCloud> Cloud(float x, float y = 0) {
  auto p = std::make_shared<PointCloud::PclCloud>();
  p->push_back(pcl::PointXYZI(x, y, 1, 42));
  p->push_back(pcl::PointXYZI(x + .02f, y, 1, 43));
  return p;
}
}  // namespace
int main(int argc, char** argv) {
  if (argc != 2) return 2;
  try {
    RecordingConfig c;
    c.enabled = true;
    c.directory = argv[1];
    c.queue_capacity = 2;
    Eigen::Isometry3d local_from_ins = Eigen::Isometry3d::Identity();

    Eigen::Isometry3d extrinsic = Eigen::Isometry3d::Identity();
    extrinsic.linear() =
        Eigen::AngleAxisd(.1, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    extrinsic.translation() = Eigen::Vector3d(.2, -.3, .4);
    ResultRecorder recorder(c, std::make_shared<ReferenceProjector>(extrinsic));
    Check(recorder.enabled());
    const fs::path run = recorder.directory();
    // 真值先到，与估计错开 5ms，且含非零安装外参。
    for (int j = 0; j <= 551; ++j) {
      Eigen::Isometry3d imu = Eigen::Isometry3d::Identity();
      imu.translation() =
          local_from_ins.inverse() * Eigen::Vector3d(j * .2 - .05, 0, 0);
      imu.linear() =
          Eigen::AngleAxisd(-.4, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      auto sensor = imu * extrinsic;
      ReferenceState r;
      r.timestamp = base - 5'000'000ULL + uint64_t(j) * 20'000'000;
      r.position = sensor.translation();
      r.orientation = Eigen::Quaterniond(sensor.linear());
      Check(recorder.LogReference(r));
    }
    Check(recorder.BeginSession(State(0)));
    Check(recorder.LogMapFrame(Stamp(0), Cloud(0)));
    std::map<uint64_t, SensorState> history;
    for (int i = 0; i <= 1100; ++i) {
      auto state = State(i);
      if (i >= 500 && i < 550) state.nominal_state_.set_p({i * .1, .25, 0});
      history.emplace(state.timestamp_, state);
      uint64_t changed = state.timestamp_;
      if (i == 540) {
        auto extra = State(520);
        extra.timestamp_ += 1;
        history.emplace(extra.timestamp_, extra);
        changed = Stamp(520);
      }
      if (i == 560) {
        history.erase(Stamp(520) + 1);
        for (int j = 500; j < 550; ++j) history.at(Stamp(j)) = State(j);
        changed = Stamp(500);
        Check(recorder.LogMapFrame(Stamp(500), Cloud(50, 0)));
      }
      if (i == 500) Check(recorder.LogMapFrame(Stamp(500), Cloud(50, 5)));
      if (i == 800) Check(recorder.LogMapFrame(Stamp(800), Cloud(200)));
      auto stable = Stamp(std::max(0, i - 100));
      history.erase(history.begin(), history.lower_bound(stable));
      Check(recorder.LogStates(history, changed, stable));
    }
    Check(recorder.EndSession());
    auto second = State(2000);
    Check(recorder.BeginSession(second));
    ReferenceState short_ref;
    short_ref.timestamp = second.timestamp_;
    short_ref.position = {1, 2, 3};
    Check(recorder.LogReference(short_ref));
    Check(recorder.LogMapFrame(second.timestamp_, Cloud(-10)));
    Check(recorder.LogStates({{second.timestamp_, second}}, second.timestamp_,
                             second.timestamp_));
    Check(recorder.Stop() && recorder.Stop() && !recorder.enabled());
    auto first = run / ("session-1-" + std::to_string(base));
    auto rows = Rows(first / "trajectory.csv");
    auto truth = Rows(first / "reference_aligned.csv");
    Check(rows.size() == 1101 && truth.size() == rows.size());
    std::set<uint64_t> stamps;
    for (size_t i = 0; i < rows.size(); ++i) {
      auto t = std::stoull(rows[i][0]);
      Check(t == Stamp(i) && stamps.insert(t).second);
      Check(std::abs(std::stod(rows[i][2]) - i * .1) < 1e-8 &&
            std::abs(std::stod(rows[i][3])) < 1e-10);
      Check(truth[i][0] == rows[i][0] &&
            std::abs(std::stod(truth[i][2]) - i * .1) < 1e-8 &&
            std::abs(std::stod(truth[i][3])) < 1e-8);
    }
    Check(Text(first / "trajectory.tum").find("1700000000.123456789 ") !=
          std::string::npos);
    PointCloud::PclCloud map;
    Check(pcl::io::loadPCDFile((first / "global_map.pcd").string(), map) == 0);
    Check(map.size() == 3);
    std::set<int> xs;
    for (const auto& p : map) {
      xs.insert(int(std::lround(p.x)));
      Check(p.y == 0 && p.intensity == 42);
    }
    Check(xs == std::set<int>({0, 50, 200}));
    Check(Text(first / "status.json").find("\"status\":\"complete\"") !=
          std::string::npos);
    auto next = run / ("session-2-" + std::to_string(second.timestamp_));
    Check(Rows(next / "trajectory.csv").size() == 1 &&
          Rows(next / "reference_aligned.csv").size() == 1);
    Check(Text(next / "status.json")
              .find("\"reference_frame_mode\":\"shared_enu_origin\"") !=
          std::string::npos);
    Check(Text(run / "status.json").find(next.filename().string()) !=
          std::string::npos);
    // 不需要初始化时刻的 INS 锚点；后续有同步参考就立即输出。
    ResultRecorder missing_anchor(c);
    Check(missing_anchor.BeginSession(State(0)));
    for (int i = 0; i <= 11; ++i) {
      auto s = State(i * 100);
      if (i) {
        ReferenceState ref;
        ref.timestamp = s.timestamp_;
        ref.position = s.nominal_state_.p();
        Check(missing_anchor.LogReference(ref));
      }
      Check(missing_anchor.LogStates({{s.timestamp_, s}}, s.timestamp_,
                                     s.timestamp_));
    }
    Check(missing_anchor.Stop());
    const auto missing = fs::path(missing_anchor.directory()) /
                         ("session-1-" + std::to_string(base));
    Check(Rows(missing / "reference_aligned.csv").size() == 11);
    Check(Text(missing / "status.json")
              .find("\"reference_frame_mode\":\"shared_enu_origin\"") !=
          std::string::npos);
    std::cout << "RUN_DIRECTORY=" << run.string() << "\n";
    std::cout
        << "full-rate poses, replay replacement, exact timestamps, "
           "synchronized truth, PCL PCD, bounded queue, multi-session PASS\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
