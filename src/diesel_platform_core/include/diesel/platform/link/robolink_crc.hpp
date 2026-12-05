#pragma once

#include <cstddef>
#include <cstdint>

namespace diesel::platform::link {
std::uint32_t crc32_iso_hdlc(const std::uint8_t* data, std::size_t size);

} // namespace diesel::platform::link
