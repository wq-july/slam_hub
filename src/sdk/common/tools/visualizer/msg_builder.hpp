#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <iomanip>
#include <rapidjson/rapidjson.h>
#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>
#include <string>
#include <vector>

namespace SLAM {
namespace Common {

class MsgBuilder {
public:
  explicit MsgBuilder(const double timestamp) : ts_(timestamp) {}

  // 添加向量数据
  MsgBuilder &Add(const std::string &name, const Eigen::VectorXd &vec) {
    named_vecs_.emplace_back(name, vec);
    return *this;
  }

  MsgBuilder &Add(const std::string &name, double value) {
    named_scalars_.emplace_back(name, value);
    return *this;
  }

  MsgBuilder &Add(const std::string &name, const Eigen::Vector3d &vec3) {
    Eigen::VectorXd v(3);
    v << vec3.x(), vec3.y(), vec3.z();
    return Add(name, v);
  }

  MsgBuilder &Add(const std::string &name, const Eigen::Quaterniond &q) {
    Eigen::VectorXd v(4);
    v << q.w(), q.x(), q.y(), q.z();
    return Add(name, v);
  }

  MsgBuilder &AddEuler(const std::string &name, const Eigen::Vector3d &ypr) {
    Eigen::VectorXd v(3);
    v << ypr[2], ypr[1], ypr[0]; // 转换为 roll, pitch, yaw
    named_eulers_.emplace_back(name, v);
    return *this;
  }

  // 生成JSON字符串
  std::string ToJson() const {
    rapidjson::StringBuffer buffer;
    rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);

    writer.StartObject();

    // 添加时间戳
    writer.Key("timestamp");
    writer.Double(ts_);

    // 直接添加向量数据到顶层
    for (const auto &item : named_vecs_) {
      writer.Key(item.first.c_str());
      WriteVector(writer, item.second);
    }

    // 直接添加欧拉角数据到顶层
    for (const auto &item : named_eulers_) {
      writer.Key(item.first.c_str());
      WriteEuler(writer, item.second);
    }

    // 添加标量数据
    for (const auto &item : named_scalars_) {
      writer.Key(item.first.c_str());
      writer.Double(item.second);
    }

    writer.EndObject();

    return buffer.GetString();
  }

private:
  // 写入向量数据的辅助函数
  void WriteVector(rapidjson::Writer<rapidjson::StringBuffer> &writer,
                   const Eigen::VectorXd &vec) const {
    if (vec.size() == 3) {
      // 3D向量：使用 x, y, z 格式
      writer.StartObject();
      writer.Key("x");
      writer.Double(vec[0]);
      writer.Key("y");
      writer.Double(vec[1]);
      writer.Key("z");
      writer.Double(vec[2]);
      writer.EndObject();
    } else if (vec.size() == 4) {
      // 四元数：使用 w, x, y, z 格式
      writer.StartObject();
      writer.Key("w");
      writer.Double(vec[0]);
      writer.Key("x");
      writer.Double(vec[1]);
      writer.Key("y");
      writer.Double(vec[2]);
      writer.Key("z");
      writer.Double(vec[3]);
      writer.EndObject();
    } else {
      // 其他向量：使用数组格式
      writer.StartArray();
      for (int i = 0; i < vec.size(); ++i) {
        writer.Double(vec[i]);
      }
      writer.EndArray();
    }
  }

  // 写入欧拉角数据的辅助函数
  void WriteEuler(rapidjson::Writer<rapidjson::StringBuffer> &writer,
                  const Eigen::VectorXd &rpy) const {
    writer.StartObject();
    writer.Key("roll");
    writer.Double(rpy[0]);
    writer.Key("pitch");
    writer.Double(rpy[1]);
    writer.Key("yaw");
    writer.Double(rpy[2]);
    writer.EndObject();
  }

private:
  double ts_;
  std::vector<std::pair<std::string, Eigen::VectorXd>> named_vecs_;
  std::vector<std::pair<std::string, Eigen::VectorXd>> named_eulers_;
  std::vector<std::pair<std::string, double>> named_scalars_;
};

} // namespace Common
} // namespace SLAM