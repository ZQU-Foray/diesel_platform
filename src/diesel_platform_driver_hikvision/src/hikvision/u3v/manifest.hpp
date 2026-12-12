#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "diesel/platform/result/result.hpp"
#include "hikvision/u3v/register_io.hpp"
#include "hikvision/u3v/zip.hpp"

namespace diesel::platform::driver::hikvision::u3v {

/// @brief USB3 Vision 的 ManifestTableAddress（ABRM 0x1D0），真机实测 0x60000。
inline constexpr std::uint64_t kManifestTableAddress = 0x60000;

/// @brief manifest 表头长度：u64 entry count。
inline constexpr std::size_t kManifestTableHeaderSize = 8;
/// @brief 每个 manifest 条目 64 B（版本 4 + schema 4 + 地址 8 + 大小 8 + 哈希 16 + 算法 8 + 保留
/// 16）。
inline constexpr std::size_t kManifestEntrySize = 64;
/// @brief 条目数安全上限：真机为 1，留 32 条余量。
inline constexpr std::uint64_t kManifestMaxEntries = 32;
/// @brief 一次 READ_MEMORY 的分片字节数。
///
/// S2 契约要求单块 ≤1500 B，这是**时延策略**而非设备硬约束：真机 1500/2048/2060 B
/// 单次读都能成功，≥4096 B 设备不回应但链路自行恢复，见 `transport.hpp` 类注释。
inline constexpr std::size_t kManifestReadChunkSize = 1500;
/// @brief manifest 负载安全上限：真机 ZIP 100,375 B / XML 1,119,900 B，留 16 MiB 余量。
inline constexpr std::uint64_t kManifestMaxPayloadBytes = 16U * 1024U * 1024U;

/// @brief schema 里的文件类型：0 = 原始 XML，1 = ZIP。
inline constexpr std::uint32_t kManifestSchemaTypeXml = 0;
inline constexpr std::uint32_t kManifestSchemaTypeZip = 1;

/**
 * @brief 一个 manifest 条目。
 *
 * 布局（小端，来源 USB3 Vision 规范 1.2 的 ManifestEntry）：
 * +0 u32 file version、+4 u32 schema、+8 u64 address、+0x10 u64 size、
 * +0x18 16 B hash、+0x28 u64 hash algorithm。
 */
struct ManifestFile {
    std::uint8_t version_major = 0;      ///< 文件版本主号（u32 的最高字节）。
    std::uint8_t version_minor = 0;      ///< 文件版本次号（u32 的 16..23 位）。
    std::uint16_t version_subminor = 0;  ///< 文件版本子号（u32 的低 16 位）。
    std::uint32_t schema = 0;            ///< 原始 schema 字。
    std::uint32_t schema_type = 0;       ///< schema 的 bits 10..15：0=XML，1=ZIP。
    std::uint64_t address = 0;           ///< 文件在设备内存中的地址。
    std::uint64_t size = 0;              ///< 文件字节数。
    std::array<std::uint8_t, 16> hash{}; ///< 16 B 哈希；S2 不做 SHA-256 校验。
    std::uint64_t hash_algorithm = 0;    ///< 哈希算法编号（SHA-256 通常为 1）。

    /// @brief 条目描述的是否是 ZIP（schema type 1）。
    bool is_zip() const {
        return schema_type == kManifestSchemaTypeZip;
    }
};

/// @brief manifest 表（尚未读取负载）。
struct Manifest {
    std::uint64_t entry_count = 0;     ///< 表里的条目数。
    std::vector<ManifestFile> entries; ///< 条目列表。
};

/// @brief 一次读取的结果：manifest 条目 + 解包后的 GenICam 文件。
struct GenicamArchive {
    ManifestFile manifest_file; ///< 命中的 manifest 条目。
    ZipEntry entry;             ///< 解包后的文件（raw XML 时 name 为空、data 为原文）。
};

/**
 * @brief 读取 0x60000 的 manifest 表头与条目。
 *
 * 只读表，不读负载；条目用一次 64 B READ_MEMORY 取回。
 *
 * @param io 寄存器读写接缝。
 * @param table_address manifest 表地址，默认 0x60000。
 * @return 条目表；读失败、条目数越界、地址/大小非法时返回可读错误。
 */
Result<Manifest> read_manifest(RegisterIo& io, std::uint64_t table_address = kManifestTableAddress);

/**
 * @brief 按条目地址分块读取文件负载（每块 ≤1500 B）。
 *
 * 不计算 SHA-256；哈希留给验证方外部比对（S2 交付明确要求）。
 *
 * @param io 寄存器读写接缝。
 * @param file manifest 条目（用 address/size）。
 * @return 负载字节；越界、读失败或超过 16 MiB 上限时返回错误。
 */
Result<std::vector<std::uint8_t>> read_manifest_payload(RegisterIo& io, const ManifestFile& file);

/**
 * @brief 读取 manifest、分块取回负载并解包成 GenICam 文件。
 *
 * 优先选 ZIP（schema type 1），没有 ZIP 时退回 raw XML（schema type 0）。
 * ZIP 由 `parse_zip` 解压，因此损坏归档会得到 `kInvalidArgument`。
 *
 * @param io 寄存器读写接缝。
 * @param table_address manifest 表地址，默认 0x60000。
 */
Result<GenicamArchive> read_genicam_archive(RegisterIo& io,
                                            std::uint64_t table_address = kManifestTableAddress);

/// @brief 读取并解包，返回 GenICam XML 文本（UTF-8）。
Result<std::string> read_genicam_xml(RegisterIo& io,
                                     std::uint64_t table_address = kManifestTableAddress);

} // namespace diesel::platform::driver::hikvision::u3v
