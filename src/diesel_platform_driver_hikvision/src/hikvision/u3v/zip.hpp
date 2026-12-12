#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "diesel/platform/result/result.hpp"

namespace diesel::platform::driver::hikvision::u3v {

/**
 * @brief ZIP 归档中的一个文件（已解压）。
 *
 * USB3 Vision 的 GenICam 档案在 manifest 里以 ZIP（schema type = 1）发布，
 * 本结构是解析结果：文件名、压缩方式、大小与解压后的字节。
 */
struct ZipEntry {
    std::string name;                  ///< 中央目录里的文件名，原样保留（通常是一个 .xml）。
    std::uint16_t method = 0;          ///< 0 = stored，8 = deflate。
    std::uint32_t crc32 = 0;           ///< 中央目录记录的 CRC-32（解压后已校验）。
    std::uint32_t compressed_size = 0; ///< 负载在归档里的字节数。
    std::uint32_t uncompressed_size = 0; ///< 解压后的字节数。
    std::vector<std::uint8_t> data;    ///< 解压后的内容。
};

/**
 * @brief 解析完整的 ZIP 归档。
 *
 * 只支持 stored（method 0）与 deflate（method 8），这是 USB3 Vision
 * GenICam 档案的两种合法压缩方式；其他 method 返回 `kNotSupported`。
 * 解析以中央目录为准（EOCD → central directory → local header），因此
 * 带 data descriptor 的归档也能读；每个文件的 CRC-32 都会校验。
 *
 * @param data 归档首字节，允许为空指针（此时按长度 0 处理）。
 * @param size 归档字节数。
 * @return 所有文件；任何结构损坏都返回可读中文错误，不会越界或崩溃。
 */
Result<std::vector<ZipEntry>> parse_zip(const std::uint8_t* data, std::size_t size);

/// @brief `parse_zip` 的 vector 便捷重载。
inline Result<std::vector<ZipEntry>> parse_zip(
    const std::vector<std::uint8_t>& archive) {
    return parse_zip(archive.data(), archive.size());
}

/**
 * @brief 解析并返回归档中的第一个文件。
 *
 * GenICam 档案通常只有一个 XML，调用方不关心文件名时用这个入口。
 */
Result<ZipEntry> extract_first_file(const std::uint8_t* data, std::size_t size);

/// @brief `extract_first_file` 的 vector 便捷重载。
inline Result<ZipEntry> extract_first_file(
    const std::vector<std::uint8_t>& archive) {
    return extract_first_file(archive.data(), archive.size());
}

/**
 * @brief 原始 deflate 解压（raw deflate，不含 zlib/gzip 包装）。
 *
 * 对应 `inflateInit2(..., -15)`；ZIP 的 method 8 负载就是这种格式。
 *
 * @param compressed 压缩数据。
 * @param size 压缩数据长度。
 * @param expected_size 期望的解压字节数（来自中央目录）；0 表示不校验。
 * @return 解压结果；数据损坏或超过安全上限时返回 `kInvalidArgument`。
 */
Result<std::vector<std::uint8_t>> inflate_raw(const std::uint8_t* compressed,
                                              std::size_t size,
                                              std::size_t expected_size);

} // namespace diesel::platform::driver::hikvision::u3v
