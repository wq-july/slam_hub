#pragma once

#include <atomic>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <glog/logging.h>
#include <iomanip>
#include <memory>
#include <mutex>
#include <netinet/tcp.h>
#include <rapidjson/document.h>
#include <rapidjson/rapidjson.h>
#include <string>
#include <unordered_map>
#include <vector>
#include <zmq.hpp>

namespace SLAM {
namespace Common {

class ZmqService {
public:
  static ZmqService &GetInstance() {
    static ZmqService instance;
    return instance;
  }

  ZmqService(const ZmqService &) = delete;
  ZmqService &operator=(const ZmqService &) = delete;

  void Publish(const std::string &topic, const std::string &json_data,
               const std::string &file_path = "") {
    if (is_terminating_.load(std::memory_order_acquire)) {
      LOG(WARNING) << "[ZMQ] " << "Skipping Publish during shutdown";
      return;
    }

    EnsureInitialized();

    std::lock_guard<std::mutex> lock(mutex_);
    try {
      // Save to file if path is provided
      if (!file_path.empty()) {
        SaveToFile(topic, json_data, file_path);
      }

      zmq::message_t topic_msg(topic.data(), topic.size());
      auto result1 = pub_socket_->send(topic_msg, zmq::send_flags::sndmore);
      if (!result1.has_value() || *result1 == 0) {
        LOG(WARNING) << "[ZMQ] " << "Failed to send PUB topic";
        return;
      }

      zmq::message_t data_msg(json_data.data(), json_data.size());
      auto result2 = pub_socket_->send(data_msg, zmq::send_flags::dontwait);
      if (!result2.has_value() || *result2 == 0) {
        LOG(WARNING) << "[ZMQ] " << "Failed to send PUB data";
      } else {
        // LOG(INFO) << "[ZMQ] " << "PUB sent: topic=[" << topic << "] size=" <<
        // *result2;
        constexpr size_t LOG_LIMIT = 200;
        std::string log_data = json_data.substr(0, std::min(json_data.size(), LOG_LIMIT));
        if (json_data.size() > LOG_LIMIT)
          log_data += "...[truncated]";
        // LOG(INFO) << "[ZMQ] " << "Data: " << log_data;
      }

    } catch (const zmq::error_t &e) {
      int err = e.num();
      LOG(ERROR) << "[ZMQ] " << "PUB send error: " << e.what() << " (" << err << ")";
    }
  }

private:
  ZmqService() : context_(1) {}
  ~ZmqService() {
    LOG(INFO) << "[ZMQ] " << "Shutting down ZmqService...";
    is_terminating_.store(true, std::memory_order_release);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (pub_socket_) {
        try {
          pub_socket_->set(zmq::sockopt::linger, 0);
          pub_socket_->close();
          LOG(INFO) << "[ZMQ] " << "PUB socket closed";
        } catch (const zmq::error_t &e) {
          LOG(ERROR) << "[ZMQ] " << "Error closing PUB socket: " << e.what();
        }
        pub_socket_.reset();
      }

      // Close all open file streams
      for (auto &pair : file_streams_) {
        if (pair.second.stream.is_open()) {
          pair.second.stream.close();
          LOG(INFO) << "[ZMQ] " << "Closed file stream for topic [" << pair.first << "]";
        }
      }
      file_streams_.clear();
    }

    try {
      context_.close();
      LOG(INFO) << "[ZMQ] " << "ZMQ context closed";
    } catch (const zmq::error_t &e) {
      LOG(ERROR) << "[ZMQ] " << "Error closing ZMQ context: " << e.what();
    }
  }

  void EnsureInitialized() {
    if (!is_initialized_.load(std::memory_order_acquire)) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!is_initialized_.load(std::memory_order_relaxed)) {
        try {
          pub_socket_ = std::make_unique<zmq::socket_t>(context_, ZMQ_PUB);
          pub_socket_->set(zmq::sockopt::linger, 0);
          pub_socket_->set(zmq::sockopt::sndhwm, 100);
          const std::string bind_address = "tcp://*:5555";
          LOG(INFO) << "[ZMQ] " << "Binding PUB socket to " << bind_address;
          pub_socket_->bind(bind_address.c_str());

          is_initialized_.store(true, std::memory_order_release);
          LOG(INFO) << "[ZMQ] " << "PUB socket ready at " << bind_address;
        } catch (const zmq::error_t &e) {
          int err = e.num();
          LOG(ERROR) << "[ZMQ] " << "PUB bind failed: " << e.what() << " (" << err << ")";
        }
      }
    }
  }

  // Helper function to extract column headers from JSON data
  std::vector<std::string> ExtractHeaders(const rapidjson::Document &doc) {
    std::vector<std::string> headers;
    headers.push_back("timestamp"); // Always add timestamp as first column

    for (auto json_it = doc.MemberBegin(); json_it != doc.MemberEnd(); ++json_it) {
      const std::string key = json_it->name.GetString();
      if (key == "timestamp")
        continue; // Already processed

      if (json_it->value.IsNumber()) {
        // Simple scalar value
        headers.push_back(key);
      } else if (json_it->value.IsObject()) {
        // Object value (like a vector with named fields)
        const auto &obj = json_it->value.GetObject();

        // Handle specific known formats
        if (obj.HasMember("x") && obj.HasMember("y") && obj.HasMember("z")) {
          // Vector3 format
          headers.push_back(key + "_x");
          headers.push_back(key + "_y");
          headers.push_back(key + "_z");
        } else if (obj.HasMember("w") && obj.HasMember("x") && obj.HasMember("y") &&
                   obj.HasMember("z")) {
          // Quaternion format
          headers.push_back(key + "_w");
          headers.push_back(key + "_x");
          headers.push_back(key + "_y");
          headers.push_back(key + "_z");
        } else if (obj.HasMember("roll") && obj.HasMember("pitch") && obj.HasMember("yaw")) {
          // Euler angles format
          headers.push_back(key + "_roll");
          headers.push_back(key + "_pitch");
          headers.push_back(key + "_yaw");
        } else {
          // Unknown object format - flatten with key prefixes
          for (auto field = obj.MemberBegin(); field != obj.MemberEnd(); ++field) {
            if (field->value.IsNumber()) {
              headers.push_back(key + "_" + field->name.GetString());
            }
          }
        }
      } else if (json_it->value.IsArray()) {
        // Array value
        const auto &arr = json_it->value.GetArray();
        for (rapidjson::SizeType i = 0; i < arr.Size(); i++) {
          if (arr[i].IsNumber()) {
            headers.push_back(key + "_" + std::to_string(i));
          }
        }
      }
    }

    return headers;
  }

  // Helper function to save JSON data to CSV file
  void SaveToFile(const std::string &topic, const std::string &json_data,
                  const std::string &file_path) {
    try {
      // Parse JSON data first to check structure
      rapidjson::Document doc;
      doc.Parse(json_data.c_str());

      if (doc.HasParseError()) {
        LOG(ERROR) << "[ZMQ] " << "Failed to parse JSON data for topic [" << topic << "]";
        return;
      }

      // Check if we need to initialize or update the file stream for this topic
      auto it = file_streams_.find(topic);
      bool need_init = (it == file_streams_.end());
      bool path_changed = (!need_init && it->second.path != file_path);

      // If path changed, close the old file stream
      if (path_changed) {
        if (it->second.stream.is_open()) {
          it->second.stream.close();
        }
        need_init = true;
      }

      // Initialize file stream if needed
      if (need_init) {
        // Create directory if it doesn't exist
        std::filesystem::path dir_path = std::filesystem::path(file_path).parent_path();
        if (!dir_path.empty() && !std::filesystem::exists(dir_path)) {
          std::filesystem::create_directories(dir_path);
        }

        bool is_new_file = !std::filesystem::exists(file_path);

        // Create file cache entry
        FileStreamCache cache;
        cache.path = file_path;

        // If file is new, create it and write header based on JSON structure
        if (is_new_file) {
          std::ofstream header_file(file_path);
          if (header_file.is_open()) {
            // Extract headers from the JSON data
            auto headers = ExtractHeaders(doc);

            // Write headers
            for (size_t i = 0; i < headers.size(); ++i) {
              if (i > 0)
                header_file << ",";
              header_file << headers[i];
            }
            header_file << std::endl;
            header_file.close();

            LOG(INFO) << "[ZMQ] " << "Created CSV file with " << headers.size()
                      << " columns for topic [" << topic << "]: " << file_path;
          } else {
            LOG(ERROR) << "[ZMQ] " << "Failed to create CSV file: " << file_path;
            return;
          }
        }

        // Open file stream in append mode
        cache.stream.open(file_path, std::ios::app);
        if (!cache.stream.is_open()) {
          LOG(ERROR) << "[ZMQ] " << "Failed to open file stream for topic [" << topic
                     << "]: " << file_path;
          return;
        }

        // Set high precision for floating point values
        cache.stream << std::setprecision(15);
        cache.initialized = true;

        // Store in cache map
        if (path_changed) {
          it->second = std::move(cache);
        } else {
          file_streams_[topic] = std::move(cache);
          it = file_streams_.find(topic);
        }

        LOG(INFO) << "[ZMQ] " << "Initialized file stream for topic [" << topic << "] to "
                  << file_path;
      }

      // Create CSV row
      std::string csv_row = "";

      // Add timestamp
      if (doc.HasMember("timestamp") && doc["timestamp"].IsNumber()) {
        csv_row += std::to_string(doc["timestamp"].GetDouble());
      } else {
        csv_row += "0.0"; // Default timestamp if not present
      }

      // Process each field in the JSON (same order as headers)
      for (auto json_it = doc.MemberBegin(); json_it != doc.MemberEnd(); ++json_it) {
        const std::string key = json_it->name.GetString();
        if (key == "timestamp")
          continue; // Already processed

        // Handle different value types
        if (json_it->value.IsNumber()) {
          // Simple scalar value
          csv_row += "," + std::to_string(json_it->value.GetDouble());
        } else if (json_it->value.IsObject()) {
          // Object value (like a vector with named fields)
          const auto &obj = json_it->value.GetObject();

          // Handle specific known formats
          if (obj.HasMember("x") && obj.HasMember("y") && obj.HasMember("z")) {
            // Vector3 format
            csv_row += "," + std::to_string(obj["x"].GetDouble());
            csv_row += "," + std::to_string(obj["y"].GetDouble());
            csv_row += "," + std::to_string(obj["z"].GetDouble());
          } else if (obj.HasMember("w") && obj.HasMember("x") && obj.HasMember("y") &&
                     obj.HasMember("z")) {
            // Quaternion format
            csv_row += "," + std::to_string(obj["w"].GetDouble());
            csv_row += "," + std::to_string(obj["x"].GetDouble());
            csv_row += "," + std::to_string(obj["y"].GetDouble());
            csv_row += "," + std::to_string(obj["z"].GetDouble());
          } else if (obj.HasMember("roll") && obj.HasMember("pitch") && obj.HasMember("yaw")) {
            // Euler angles format
            csv_row += "," + std::to_string(obj["roll"].GetDouble());
            csv_row += "," + std::to_string(obj["pitch"].GetDouble());
            csv_row += "," + std::to_string(obj["yaw"].GetDouble());
          } else {
            // Unknown object format - flatten with key prefixes
            for (auto field = obj.MemberBegin(); field != obj.MemberEnd(); ++field) {
              if (field->value.IsNumber()) {
                csv_row += "," + std::to_string(field->value.GetDouble());
              }
            }
          }
        } else if (json_it->value.IsArray()) {
          // Array value
          const auto &arr = json_it->value.GetArray();
          for (rapidjson::SizeType i = 0; i < arr.Size(); i++) {
            if (arr[i].IsNumber()) {
              csv_row += "," + std::to_string(arr[i].GetDouble());
            }
          }
        }
      }

      // Write the CSV row to the cached stream
      it->second.stream << csv_row << std::endl;

      // Periodically flush the stream to ensure data is written to disk
      // This is a performance vs. safety tradeoff - adjust as needed
      static int write_count = 0;
      if (++write_count % 100 == 0) { // Flush every 100 writes
        it->second.stream.flush();
      }

    } catch (const std::exception &e) {
      LOG(ERROR) << "[ZMQ] " << "Error saving data to file: " << e.what();
    }
  }

  // File stream cache for efficient file operations
  struct FileStreamCache {
    std::ofstream stream;
    std::string path;
    bool initialized = false;
  };

  zmq::context_t context_{1};
  std::unique_ptr<zmq::socket_t> pub_socket_;
  std::atomic<bool> is_initialized_{false};
  std::atomic<bool> is_terminating_{false};
  std::mutex mutex_;
  std::unordered_map<std::string, FileStreamCache>
      file_streams_; // Maps topics to their file streams
};

} // namespace Common
} // namespace SLAM
