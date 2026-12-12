#pragma once

#include <string>

#include "diesel/platform/adapted/types.hpp"

namespace diesel::platform::adapted {

/// @brief 设备静态信息。
struct SensorInfo {
    std::string vendor;
    std::string model;
    std::string serial;
    std::string user_defined_name;
    std::string firmware_version;
    Transport transport = Transport::kAny;
    std::string ip_address;
    std::string frame_id;
};

} // namespace diesel::platform::adapted
