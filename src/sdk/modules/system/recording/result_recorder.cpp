#include "modules/system/recording/result_recorder.hpp"

#include <glog/logging.h>
#include <pcl/io/pcd_io.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>
#include <thread>
#include <variant>

#include "common/pose_sample.hpp"
#include "common/transform/coordinate.hpp"
#include "common/transform/reference_projector.hpp"
#include "modules/map/display_map.hpp"

namespace SLAM::Localization {
namespace {
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
using Pose = DisplayPose;
struct Begin {
  Pose pose;
  Eigen::Vector3d gravity;
};
struct States {
  uint64_t begin, stable_before;
  std::vector<Pose> poses;
};
struct Frame {
  uint64_t time;
  std::shared_ptr<const PointCloud::PclCloud> cloud;
};
struct End {};
using Task = std::variant<Begin, States, ReferenceState, Frame, SubmapUpdate,
                          GnssDiagnostics, End>;
size_t Bytes(const Task& task) {
  size_t bytes = sizeof(Task);
  if (auto p = std::get_if<States>(&task))
    bytes += p->poses.capacity() * sizeof(Pose);
  if (auto p = std::get_if<Frame>(&task))
    bytes += p->cloud->points.capacity() * sizeof(PointCloud::PointType);
  if (auto p = std::get_if<SubmapUpdate>(&task))
    bytes += p->points->points.capacity() * sizeof(PointCloud::PointType);
  return bytes;
}
bool Valid(const Pose& p) {
  return p.timestamp <= uint64_t(INT64_MAX) && p.position.allFinite() &&
         p.orientation.coeffs().allFinite() &&
         std::abs(p.orientation.norm() - 1) < 1e-9;
}
Pose ToPose(const SensorState& s) {
  return {s.timestamp_, s.nominal_state_.p(), s.nominal_state_.q()};
}
void Open(std::ofstream& stream, const fs::path& path) {
  stream.exceptions(std::ios::badbit | std::ios::failbit);
  stream.open(path);
  stream << std::setprecision(17);
}
void Seconds(std::ostream& out, uint64_t t) {
  out << t / 1'000'000'000 << '.' << std::setfill('0') << std::setw(9)
      << t % 1'000'000'000 << std::setfill(' ');
}
struct PoseFiles {
  std::ofstream csv, tum;
  size_t count = 0;
  std::optional<double> yaw;
  void Start(const fs::path& dir, const std::string& name) {
    Open(csv, dir / (name + ".csv"));
    Open(tum, dir / (name + ".tum"));
    csv << "timestamp_ns,timestamp_s,x,y,z,qx,qy,qz,qw,roll_deg,pitch_deg,yaw_"
           "deg\n";
    tum << "# timestamp_s x y z qx qy qz qw\n";
    count = 0;
    yaw.reset();
  }
  void Write(const Pose& p) {
    const auto& q = p.orientation;
    const auto r = q.toRotationMatrix();
    const double deg = 180 / std::acos(-1.);
    double heading = deg * std::atan2(r(1, 0), r(0, 0));
    if (yaw) heading += 360 * std::round((*yaw - heading) / 360);
    yaw = heading;
    csv << p.timestamp << ',';
    Seconds(csv, p.timestamp);
    for (double v : {p.position.x(), p.position.y(), p.position.z(), q.x(),
                     q.y(), q.z(), q.w()})
      csv << ',' << v;
    csv << ',' << deg * std::atan2(r(2, 1), r(2, 2)) << ','
        << deg * std::asin(std::clamp(-r(2, 0), -1., 1.)) << ',' << heading
        << '\n';
    Seconds(tum, p.timestamp);
    for (double v : {p.position.x(), p.position.y(), p.position.z(), q.x(),
                     q.y(), q.z(), q.w()})
      tum << ' ' << v;
    tum << '\n';
    ++count;
  }
  void Flush() {
    if (csv.is_open()) csv.flush();
    if (tum.is_open()) tum.flush();
  }
  void Close() {
    Flush();
    if (csv.is_open()) csv.close();
    if (tum.is_open()) tum.close();
  }
};
template <typename F>
void ReadPoses(const fs::path& path, F visitor) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("Cannot read trajectory: " + path.string());
  std::string line;
  std::getline(in, line);
  while (std::getline(in, line)) {
    std::istringstream row(line);
    std::string v[9];
    for (auto& item : v)
      if (!std::getline(row, item, ','))
        throw std::runtime_error("Incomplete trajectory row");
    visitor(Pose{std::stoull(v[0]),
                 {std::stod(v[2]), std::stod(v[3]), std::stod(v[4])},
                 Eigen::Quaterniond(std::stod(v[8]), std::stod(v[5]),
                                    std::stod(v[6]), std::stod(v[7]))});
  }
  if (!in.eof()) throw std::runtime_error("Trajectory read failed");
}
void Matrix(std::ostream& out, const Eigen::Isometry3d& t) {
  out << '[';
  for (int r = 0; r < 4; ++r) {
    if (r) out << ',';
    out << '[';
    for (int c = 0; c < 4; ++c) {
      if (c) out << ',';
      out << t.matrix()(r, c);
    }
    out << ']';
  }
  out << ']';
}
}  // namespace
struct ResultRecorder::Impl {
  Impl(const RecordingConfig& c, std::shared_ptr<ReferenceProjector> projection)
      : config(c),
        reference_projection(std::move(projection)),
        global_map(c.map_voxel_size_m) {
    if (!c.enabled) return;
    if (!c.IsValid())
      throw std::invalid_argument("Invalid result recording configuration");
    fs::create_directories(c.directory);
    auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
                     std::chrono::system_clock::now().time_since_epoch())
                     .count();
    auto base = fs::absolute(c.directory) / ("run-" + std::to_string(stamp));
    for (int suffix = 0;; ++suffix) {
      fs::path dir =
          base.string() + (suffix ? "-" + std::to_string(suffix) : "");
      if (fs::create_directory(dir)) {
        root = dir.string();
        break;
      }
    }
    Open(reference_input, fs::path(root) / "reference_input.csv");
    reference_input
        << "timestamp_ns,geodetic,x,y,z,qx,qy,qz,qw,height_is_ellipsoidal\n";
    WriteMetadata(root, "not_initialized", 0, 0, 0);
    accepting = true;
    worker = std::thread(&Impl::Run, this);
    LOG(INFO) << "离线定位结果保存目录: " << root;
  }
  ~Impl() { Stop(); }
  void Fail(const std::string& message) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      failed = true;
      accepting = false;
    }
    LOG(ERROR) << "Result recording failed: " << message;
    ready.notify_all();
    space.notify_all();
  }
  bool Push(Task task) {
    const size_t bytes = Bytes(task);
    if (bytes > config.queue_bytes) {
      Fail("task exceeds recording.queue_bytes");
      return false;
    }
    std::unique_lock<std::mutex> lock(mutex);
    space.wait(lock, [&] {
      return !accepting || (queue.size() < config.queue_capacity &&
                            queued_bytes <= config.queue_bytes - bytes);
    });
    if (!accepting) return false;
    queue.push_back(std::move(task));
    queued_bytes += bytes;
    lock.unlock();
    ready.notify_one();
    return true;
  }
  bool Stop() {
    std::lock_guard<std::mutex> guard(stop_mutex);
    {
      std::lock_guard<std::mutex> lock(mutex);
      accepting = false;
    }
    ready.notify_all();
    space.notify_all();
    if (worker.joinable()) worker.join();
    return !failed;
  }
  void Handle(const Begin& task) {
    Finish();
    ++session_index;
    first_time = task.pose.timestamp;
    gravity = task.gravity;
    session = fs::path(root) / ("session-" + std::to_string(session_index) +
                                "-" + std::to_string(first_time));
    fs::create_directory(session);
    estimates.Start(session, "trajectory");
    Open(gnss_diagnostics, session / "gnss_diagnostics.csv");
    gnss_diagnostics << "timestamp_ns,accepted,stationary,nis,gnss_e,gnss_n,"
                        "gnss_u,imu_e,imu_n,imu_u,antenna_e,antenna_n,antenna_"
                        "u,residual_e,residual_n,residual_u,observed_lever_x,"
                        "observed_lever_y,observed_lever_z,lever_error_x,lever_"
                        "error_y,lever_error_z,sigma_e,sigma_n,sigma_u\n";
    recorded_submaps.clear();
    open = true;
    committed.reset();
    active.clear();
    global_map.Clear();
    global_map.TakeChanges();
    active.emplace(first_time, task.pose);
    auto left = references.lower_bound(first_time);
    if (left != references.begin())
      references.erase(references.begin(), std::prev(left));
    WriteMetadata(session, "recording", 0, 0, 0);
    WriteMetadata(root, "recording", 0, 0, 0);
  }
  void Commit(uint64_t before, bool all = false) {
    auto end = all ? active.end() : active.lower_bound(before);
    for (auto it = active.begin(); it != end; ++it) {
      estimates.Write(it->second);
      committed = it->first;
    }
    active.erase(active.begin(), end);
  }
  void Handle(const States& task) {
    if (!open) return;
    auto from = committed ? std::max(task.begin, *committed + 1) : task.begin;
    active.erase(active.lower_bound(from), active.end());
    for (const auto& p : task.poses)
      if (p.timestamp >= first_time && (!committed || p.timestamp > *committed))
        active.insert_or_assign(p.timestamp, p);
    Commit(task.stable_before);
    global_map.CommitBefore(task.stable_before);
  }
  void Handle(const Frame& task) {
    if (open) global_map.SetFrame(task.time, *task.cloud);
  }
  void Handle(const SubmapUpdate& task) {
    if (!open) return;
    global_map.SetSubmap(task);
    recorded_submaps.insert_or_assign(task.id, task);
  }
  void Handle(const GnssDiagnostics& d) {
    if (!open) return;
    gnss_diagnostics << d.timestamp << ',' << d.accepted << ',' << d.stationary
                     << ',' << d.nis;
    for (const auto& v :
         {d.measurement_enu, d.imu_enu, d.predicted_antenna_enu, d.residual_enu,
          d.observed_lever_imu, d.lever_error_imu, d.sigma})
      gnss_diagnostics << ',' << v.x() << ',' << v.y() << ',' << v.z();
    gnss_diagnostics << '\n';
  }
  void Handle(const End&) { Finish(); }
  void Handle(const ReferenceState& r) {
    ++reference_inputs;
    references.insert_or_assign(r.timestamp, r);
    while (!open && references.size() > 20000)
      references.erase(references.begin());
    reference_input << r.timestamp << ',' << r.geodetic;
    for (double v :
         {r.position.x(), r.position.y(), r.position.z(), r.orientation.x(),
          r.orientation.y(), r.orientation.z(), r.orientation.w()})
      reference_input << ',' << v;
    reference_input << ',' << r.height_is_ellipsoidal << '\n';
  }
  std::map<uint64_t, Pose> ReferencePoses() const {
    std::map<uint64_t, Pose> poses;
    auto first = references.lower_bound(first_time);
    if (first != references.begin()) --first;
    for (auto it = first; it != references.end(); ++it) {
      const auto& [t, r] = *it;
      if (t > committed.value_or(first_time) + 100'000'000ULL) break;
      if (auto pose = reference_projection->Project(r)) poses.emplace(t, *pose);
    }
    return poses;
  }
  void Finish() {
    if (!open) return;
    Commit(0, true);
    estimates.Close();
    gnss_diagnostics.close();
    if (!recorded_submaps.empty()) {
      fs::create_directories(session / "submaps");
      std::ofstream poses;
      Open(poses, session / "submaps.csv");
      poses << "id,timestamp_ns,x,y,z,qx,qy,qz,qw,points\n";
      for (const auto& [id, submap] : recorded_submaps) {
        const auto t = submap.enu_from_submap.translation();
        const Eigen::Quaterniond q(submap.enu_from_submap.linear());
        poses << id << ',' << submap.timestamp << ',' << t.x() << ',' << t.y()
              << ',' << t.z() << ',' << q.x() << ',' << q.y() << ',' << q.z()
              << ',' << q.w() << ',' << submap.points->size() << '\n';
        if (pcl::io::savePCDFileBinary(
                (session / "submaps" / (std::to_string(id) + ".pcd")).string(),
                *submap.points) != 0)
          throw std::runtime_error("Submap PCD write failed");
      }
    }
    auto truth = ReferencePoses();
    PoseFiles raw, aligned;
    raw.Start(session, "reference_unaligned");
    for (const auto& [t, p] : truth) raw.Write(p);
    raw.Close();
    // 同一 ENU 中仅做时间插值，不拟合旋转和平移，也不等待累计路程。
    aligned.Start(session, "reference_aligned");
    ReadPoses(session / "trajectory.csv", [&](const Pose& p) {
      if (auto r = InterpolateDisplayPose(truth, p.timestamp))
        aligned.Write(*r);
    });
    aligned.Close();
    auto map = global_map.Snapshot();
    if (!map.empty()) {
      auto temporary = session / "global_map.tmp.pcd";
      if (pcl::io::savePCDFileBinary(temporary.string(), map) != 0)
        throw std::runtime_error("PCD write failed");
      fs::rename(temporary, session / "global_map.pcd");
    }
    WriteMetadata(session, "complete", map.size(), raw.count, aligned.count);
    WriteMetadata(root, "complete", map.size(), raw.count, aligned.count);
    LOG(INFO) << "定位结果已保存: " << session << " poses=" << estimates.count
              << " paired_truth=" << aligned.count << " map=" << map.size();
    open = false;
    active.clear();
    global_map.Clear();
    global_map.TakeChanges();
  }
  void WriteMetadata(const fs::path& directory, const std::string& status,
                     size_t points, size_t raw, size_t paired) const {
    auto temporary = directory / "status.json.tmp";
    std::ofstream out;
    Open(out, temporary);
    out << "{\n  \"schema_version\":3,\n  \"frame\":\"" << "enu"
        << "\",\n  "
           "\"pose_origin\":\"imu\",\n  \"quaternion_order\":\"xyzw\",\n"
        << "  \"status\":\"" << status << "\",\n  \"complete\":"
        << ((!failed && status == "complete") ? "true" : "false")
        << ",\n  \"initialization_time_ns\":" << first_time
        << ",\n  \"poses\":" << estimates.count
        << ",\n  \"reference_unaligned_poses\":" << raw
        << ",\n  \"paired_reference_poses\":" << paired
        << ",\n  \"map_points\":" << points
        << ",\n  \"map_voxel_size_m\":" << config.map_voxel_size_m;
    out << ",\n  \"session_index\":" << session_index
        << ",\n  \"session_directory\":\"" << session.filename().string()
        << "\"";
    out << ",\n  \"reference_inputs\":" << reference_inputs
        << ",\n  \"reference_frame_mode\":\"shared_enu_origin\"";
    out << ",\n  \"reference_height_offset_m\":";
    if (auto height = reference_projection->height_offset())
      out << *height;
    else
      out << "null";
    out << ",\n  \"gravity_enu_mps2\":[" << gravity.x() << ',' << gravity.y()
        << ',' << gravity.z() << ']';
    out << ",\n  \"world_from_ins\":";
    Matrix(out, Eigen::Isometry3d::Identity());
    Eigen::Vector3d origin;
    bool ellipsoid;
    out << ",\n  \"world_origin\":";
    if (CoordinateTrans::GetInstance()->GetOrigin(&origin, &ellipsoid))
      out << "{\"lla\":[" << origin.x() << ',' << origin.y() << ','
          << origin.z() << "],\"height_datum\":\""
          << (ellipsoid ? "ellipsoid" : "MSL") << "\"}";
    else
      out << "null";
    out << "\n}\n";
    out.close();
    fs::rename(temporary, directory / "status.json");
  }
  void Flush() {
    estimates.Flush();
    if (gnss_diagnostics.is_open()) gnss_diagnostics.flush();
    reference_input.flush();
  }
  void Run() {
    try {
      auto flushed = Clock::now();
      for (;;) {
        std::optional<Task> task;
        {
          std::unique_lock<std::mutex> lock(mutex);
          ready.wait_for(lock, std::chrono::seconds(1),
                         [&] { return !queue.empty() || !accepting; });
          if (queue.empty() && !accepting) break;
          if (!queue.empty()) {
            queued_bytes -= Bytes(queue.front());
            task = std::move(queue.front());
            queue.pop_front();
          }
        }
        space.notify_all();
        if (task) std::visit([&](const auto& v) { Handle(v); }, *task);
        if (Clock::now() - flushed >= std::chrono::seconds(1)) {
          Flush();
          flushed = Clock::now();
        }
      }
      Finish();
      if (session_index == 0) WriteMetadata(root, "not_initialized", 0, 0, 0);
      Flush();
      reference_input.close();
    } catch (const std::exception& error) {
      Fail(error.what());
    }
  }
  const RecordingConfig config;
  const std::shared_ptr<ReferenceProjector> reference_projection;
  DisplayMap global_map;
  std::string root;
  fs::path session;
  size_t session_index = 0;
  size_t reference_inputs = 0;
  uint64_t first_time = 0;
  Eigen::Vector3d gravity = StandardGravityEnu();
  bool open = false;
  std::optional<uint64_t> committed;
  std::map<uint64_t, Pose> active;
  std::map<uint64_t, ReferenceState> references;
  PoseFiles estimates;
  std::ofstream reference_input;
  std::ofstream gnss_diagnostics;
  std::map<uint64_t, SubmapUpdate> recorded_submaps;
  std::mutex mutex, stop_mutex;
  std::condition_variable ready, space;
  std::deque<Task> queue;
  size_t queued_bytes = 0;
  std::atomic<bool> accepting{false}, failed{false};
  std::thread worker;
};
ResultRecorder::ResultRecorder(const RecordingConfig& c,
                               std::shared_ptr<ReferenceProjector> projection)
    : impl_(std::make_unique<Impl>(
          c, projection ? std::move(projection)
                        : std::make_shared<ReferenceProjector>())) {}
ResultRecorder::~ResultRecorder() = default;
bool ResultRecorder::enabled() const { return impl_->accepting; }
const std::string& ResultRecorder::directory() const { return impl_->root; }
bool ResultRecorder::Stop() { return impl_->Stop(); }
bool ResultRecorder::BeginSession(const SensorState& s) {
  auto p = ToPose(s);
  return enabled() && Valid(p) && s.gravity_.allFinite() &&
         s.gravity_.norm() >= 9 && s.gravity_.norm() <= 11 &&
         impl_->Push(Begin{p, s.gravity_});
}
bool ResultRecorder::LogStates(const std::map<uint64_t, SensorState>& states,
                               uint64_t from, uint64_t stable) {
  if (!enabled() || states.empty()) return false;
  States task{from, stable, {}};
  for (auto it = states.lower_bound(from); it != states.end(); ++it) {
    auto p = ToPose(it->second);
    if (p.timestamp != it->first || !Valid(p)) return false;
    task.poses.push_back(p);
  }
  return !task.poses.empty() && impl_->Push(std::move(task));
}
bool ResultRecorder::LogReference(const ReferenceState& r) {
  if (!enabled() || !Valid({r.timestamp, r.position, r.orientation}) ||
      (r.geodetic &&
       (std::abs(r.position.x()) > 180 || std::abs(r.position.y()) > 90)))
    return false;
  impl_->reference_projection->Observe(r);
  return impl_->Push(r);
}
bool ResultRecorder::LogMapFrame(
    uint64_t t, std::shared_ptr<const PointCloud::PclCloud> cloud) {
  return enabled() && cloud && impl_->Push(Frame{t, std::move(cloud)});
}
bool ResultRecorder::EndSession() { return enabled() && impl_->Push(End{}); }
bool ResultRecorder::LogSubmap(SubmapUpdate submap) {
  return enabled() && submap.points &&
         submap.enu_from_submap.matrix().allFinite() &&
         impl_->Push(std::move(submap));
}
bool ResultRecorder::LogGnssDiagnostics(const GnssDiagnostics& diagnostics) {
  return enabled() && diagnostics.residual_enu.allFinite() &&
         impl_->Push(diagnostics);
}
}  // namespace SLAM::Localization
