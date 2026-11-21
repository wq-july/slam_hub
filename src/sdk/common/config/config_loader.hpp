#pragma once
#include "common/config/config.hpp"
#include <string>

namespace SLAM::Localization {
// Reads configuration with yaml-cpp; parsing errors propagate to the caller.
LocalizationConfig LoadConfig(const std::string &file_path);
} // namespace SLAM::Localization
