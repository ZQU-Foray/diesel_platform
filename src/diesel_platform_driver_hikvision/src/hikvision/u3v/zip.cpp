#include "hikvision/u3v/zip.hpp"

#include <zlib.h>

#include <algorithm>
#include <cstring>
#include <string>
#include <utility>

#include "diesel/platform/result/error.hpp"

namespace diesel::platform::driver::hikvision::u3v {

namespace {

// ZIP 结构签名，来源：PKWARE APPNOTE 4.3.6 / 4.3.7 / 4.3.16。
constexpr std::uint32_t kLocalHeaderSignature = 0x04034b50U;
constexpr std::uint32_t kCentralHeaderSignature = 0x02014b50U;
constexpr std::uint32_t kEndOfCentralDirectorySignature = 0x06054b50U;

// EOCD 固定部分 22 B；注释长度字段是 u16，最大 65535 B（APPNOTE 4.3.16）。
constexpr std::size_t kEocdFixedSize = 22;
constexpr std::size_t kMaxEocdComment = 65535;
// 单次 ZIP 的本地头 / 中央目录头固定部分长度（APPNOTE 4.3.7 / 4.3.12）。
constexpr std::size_t kLocalHeaderFixedSize = 30;
constexpr std::size_t kCentralHeaderFixedSize = 46;

// 安全上限：真机 GenICam XML 实测 1,119,900 B，解压后留 64 MiB 余量；
// 目的是让损坏的长度字段直接报错，而不是按 4 GiB 去分配内存。
constexpr std::size_t kMaxArchiveBytes = 64U * 1024U * 1024U;
// 整包解压总量上限（防御性，不来自 APPNOTE）：USB3 Vision 的 GenICam 归档只有
// 1 个 XML + 少量 bin，正常远小于 64 MiB。单条 64 MiB 上限挡不住「多条 24 MiB 可压缩
// 负载」的放大（实测 0.55 MB 归档可解出 512 MB），因此再按整包累计解压量设一道闸：
// 超过即拒绝，且检查发生在分配/解压之前。
constexpr std::size_t kMaxTotalUncompressedBytes = 64U * 1024U * 1024U;
constexpr std::size_t kMaxEntries = 4096;
// inflate 输出缓冲分块 16 KiB，避免一次要求 1 MB 连续输出空间。
constexpr std::size_t kInflateChunk = 16U * 1024U;

std::uint16_t read_u16(const std::uint8_t* p) {
    return static_cast<std::uint16_t>(static_cast<std::uint16_t>(p[0]) |
                                      (static_cast<std::uint16_t>(p[1]) << 8));
}

std::uint32_t read_u32(const std::uint8_t* p) {
    return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
           (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}

Result<std::vector<ZipEntry>> fail(std::string message) {
    return Result<std::vector<ZipEntry>>::failure(
        make_error(ErrorCode::kInvalidArgument, std::move(message)));
}

Result<ZipEntry> fail_entry(std::string message) {
    return Result<ZipEntry>::failure(make_error(ErrorCode::kInvalidArgument, std::move(message)));
}

} // namespace

Result<std::vector<std::uint8_t>> inflate_raw(const std::uint8_t* compressed, std::size_t size,
                                              std::size_t expected_size) {
    using ResultBytes = Result<std::vector<std::uint8_t>>;
    if (compressed == nullptr && size != 0) {
        return ResultBytes::failure(
            make_error(ErrorCode::kInvalidArgument, "deflate 输入为空指针但长度非 0"));
    }
    if (expected_size > kMaxArchiveBytes) {
        return ResultBytes::failure(make_error(
            ErrorCode::kInvalidArgument, "deflate 期望解压长度 " + std::to_string(expected_size) +
                                             " B 超过安全上限 64 MiB，拒绝分配"));
    }

    z_stream stream{};
    // windowBits = -15：raw deflate（ZIP method 8），不带 zlib 2 B 头与 Adler-32。
    if (inflateInit2(&stream, -15) != Z_OK) {
        return ResultBytes::failure(
            make_error(ErrorCode::kInternal, "inflateInit2(-15) 初始化失败"));
    }

    std::vector<std::uint8_t> output;
    output.reserve(expected_size != 0 ? expected_size : 4096);
    std::vector<std::uint8_t> chunk(kInflateChunk);

    stream.next_in = const_cast<Bytef*>(reinterpret_cast<const Bytef*>(compressed));
    stream.avail_in =
        static_cast<uInt>(std::min<std::size_t>(size, static_cast<std::size_t>(0xFFFFFFFFU)));

    int rc = Z_OK;
    while (rc != Z_STREAM_END) {
        stream.next_out = chunk.data();
        stream.avail_out = static_cast<uInt>(chunk.size());
        rc = inflate(&stream, Z_NO_FLUSH);
        const std::size_t produced = chunk.size() - stream.avail_out;
        if (produced != 0) {
            if (output.size() + produced > kMaxArchiveBytes) {
                inflateEnd(&stream);
                return ResultBytes::failure(make_error(
                    ErrorCode::kInvalidArgument, "deflate 解压结果超过安全上限 64 MiB，拒绝继续"));
            }
            output.insert(output.end(), chunk.begin(),
                          chunk.begin() + static_cast<std::ptrdiff_t>(produced));
        }
        if (rc == Z_STREAM_END) {
            break;
        }
        if (rc != Z_OK && rc != Z_BUF_ERROR) {
            inflateEnd(&stream);
            return ResultBytes::failure(
                make_error(ErrorCode::kInvalidArgument,
                           "deflate 解压失败（zlib rc=" + std::to_string(rc) + "），归档可能损坏"));
        }
        if (stream.avail_in == 0 && produced == 0) {
            inflateEnd(&stream);
            return ResultBytes::failure(
                make_error(ErrorCode::kInvalidArgument, "deflate 数据在流结束前耗尽，归档被截断"));
        }
    }
    inflateEnd(&stream);

    if (expected_size != 0 && output.size() != expected_size) {
        return ResultBytes::failure(make_error(ErrorCode::kInvalidArgument,
                                               "deflate 解压长度 " + std::to_string(output.size()) +
                                                   " B 与中央目录记录 " +
                                                   std::to_string(expected_size) + " B 不一致"));
    }
    return ResultBytes::success(std::move(output));
}

Result<std::vector<ZipEntry>> parse_zip(const std::uint8_t* data, std::size_t size) {
    if (data == nullptr || size < kEocdFixedSize) {
        return fail("ZIP 归档过短（" + std::to_string(size) + " B），至少需要 22 B 的 EOCD");
    }
    if (size > kMaxArchiveBytes) {
        return fail("ZIP 归档 " + std::to_string(size) + " B 超过 64 MiB 安全上限");
    }

    // 从尾部向前找 EOCD，最多扫 22 B 固定部分 + 65535 B 注释。
    std::size_t eocd_offset = 0;
    bool found_eocd = false;
    const std::size_t scan_begin =
        size > (kEocdFixedSize + kMaxEocdComment) ? size - (kEocdFixedSize + kMaxEocdComment) : 0;
    for (std::size_t pos = size - kEocdFixedSize + 1; pos-- > scan_begin;) {
        if (read_u32(data + pos) != kEndOfCentralDirectorySignature) {
            continue;
        }
        const std::uint16_t comment_length = read_u16(data + pos + 20);
        if (pos + kEocdFixedSize + comment_length <= size) {
            eocd_offset = pos;
            found_eocd = true;
            break;
        }
    }
    if (!found_eocd) {
        return fail("未找到 ZIP 的中央目录结束记录（EOCD），不是完整 ZIP 归档");
    }

    const std::uint16_t entry_count = read_u16(data + eocd_offset + 10);
    const std::uint32_t central_size = read_u32(data + eocd_offset + 12);
    const std::uint32_t central_offset = read_u32(data + eocd_offset + 16);
    if (entry_count > kMaxEntries) {
        return fail("ZIP 条目数 " + std::to_string(entry_count) + " 超过安全上限 4096");
    }
    if (static_cast<std::size_t>(central_offset) + central_size > size) {
        return fail("ZIP 中央目录越界（offset=" + std::to_string(central_offset) + "，size=" +
                    std::to_string(central_size) + "，归档=" + std::to_string(size) + " B）");
    }

    std::vector<ZipEntry> entries;
    entries.reserve(entry_count);
    std::size_t total_uncompressed = 0;
    std::size_t cursor = central_offset;
    for (std::uint16_t index = 0; index < entry_count; ++index) {
        if (cursor + kCentralHeaderFixedSize > size) {
            return fail("ZIP 中央目录第 " + std::to_string(index) + " 条被截断");
        }
        if (read_u32(data + cursor) != kCentralHeaderSignature) {
            return fail("ZIP 中央目录第 " + std::to_string(index) + " 条签名错误，期望 0x02014b50");
        }
        ZipEntry entry;
        entry.method = read_u16(data + cursor + 10);
        entry.crc32 = read_u32(data + cursor + 16);
        entry.compressed_size = read_u32(data + cursor + 20);
        entry.uncompressed_size = read_u32(data + cursor + 24);
        const std::uint16_t name_length = read_u16(data + cursor + 28);
        const std::uint16_t extra_length = read_u16(data + cursor + 30);
        const std::uint16_t comment_length = read_u16(data + cursor + 32);
        const std::uint32_t local_offset = read_u32(data + cursor + 42);
        const std::size_t name_offset = cursor + kCentralHeaderFixedSize;
        const std::size_t next_cursor = name_offset + name_length + extra_length + comment_length;
        if (name_offset + name_length > size || next_cursor > size) {
            return fail("ZIP 中央目录第 " + std::to_string(index) + " 条的名称/扩展字段越界");
        }
        entry.name.assign(reinterpret_cast<const char*>(data + name_offset), name_length);

        // 聚合上限必须在 distribution 之前检查：stored 分支的 assign 同样会按
        // uncompressed_size 分配内存，只看单条长度挡不住多条目放大。
        if (entry.uncompressed_size > kMaxTotalUncompressedBytes - total_uncompressed) {
            return fail("ZIP 归档解压总量超过防御上限 " +
                        std::to_string(kMaxTotalUncompressedBytes / (1024U * 1024U)) +
                        " MiB（已累计 " + std::to_string(total_uncompressed) + " B，条目 " +
                        entry.name + " 声明 " + std::to_string(entry.uncompressed_size) +
                        " B），拒绝分配");
        }
        total_uncompressed += entry.uncompressed_size;

        if (static_cast<std::size_t>(local_offset) + kLocalHeaderFixedSize > size) {
            return fail("ZIP 条目 " + entry.name + " 的本地头偏移越界");
        }
        if (read_u32(data + local_offset) != kLocalHeaderSignature) {
            return fail("ZIP 条目 " + entry.name + " 的本地头签名错误，期望 0x04034b50");
        }
        const std::uint16_t local_name_length = read_u16(data + local_offset + 26);
        const std::uint16_t local_extra_length = read_u16(data + local_offset + 28);
        const std::size_t data_offset = static_cast<std::size_t>(local_offset) +
                                        kLocalHeaderFixedSize + local_name_length +
                                        local_extra_length;
        if (data_offset + entry.compressed_size > size) {
            return fail("ZIP 条目 " + entry.name +
                        " 的负载越界（data_offset=" + std::to_string(data_offset) +
                        "，compressed=" + std::to_string(entry.compressed_size) + "）");
        }

        if (entry.method == 0) {
            if (entry.compressed_size != entry.uncompressed_size) {
                return fail("ZIP 条目 " + entry.name + " 是 stored 但压缩/原始长度不一致（" +
                            std::to_string(entry.compressed_size) + " vs " +
                            std::to_string(entry.uncompressed_size) + "）");
            }
            entry.data.assign(data + data_offset, data + data_offset + entry.compressed_size);
        } else if (entry.method == 8) {
            auto inflated =
                inflate_raw(data + data_offset, entry.compressed_size, entry.uncompressed_size);
            if (!inflated.ok()) {
                return fail("ZIP 条目 " + entry.name + " 解压失败：" + inflated.error().message);
            }
            entry.data = std::move(inflated.value());
        } else {
            return Result<std::vector<ZipEntry>>::failure(
                make_error(ErrorCode::kNotSupported,
                           "ZIP 条目 " + entry.name + " 使用不支持的压缩方式 " +
                               std::to_string(entry.method) + "（只支持 stored=0 / deflate=8）"));
        }

        if (entry.data.size() != entry.uncompressed_size) {
            return fail("ZIP 条目 " + entry.name + " 解压后长度 " +
                        std::to_string(entry.data.size()) + " B 与目录记录 " +
                        std::to_string(entry.uncompressed_size) + " B 不一致");
        }
        const uLong actual_crc = crc32(0L, entry.data.empty() ? Z_NULL : entry.data.data(),
                                       static_cast<uInt>(entry.data.size()));
        if (static_cast<std::uint32_t>(actual_crc) != entry.crc32) {
            return fail("ZIP 条目 " + entry.name + " CRC-32 校验失败（记录 0x" +
                        std::to_string(entry.crc32) + "，实际 0x" +
                        std::to_string(static_cast<std::uint32_t>(actual_crc)) + "）");
        }

        entries.push_back(std::move(entry));
        cursor = next_cursor;
    }
    return Result<std::vector<ZipEntry>>::success(std::move(entries));
}

Result<ZipEntry> extract_first_file(const std::uint8_t* data, std::size_t size) {
    auto parsed = parse_zip(data, size);
    if (!parsed.ok()) {
        return fail_entry(parsed.error().message);
    }
    if (parsed.value().empty()) {
        return fail_entry("ZIP 归档里没有任何文件");
    }
    return Result<ZipEntry>::success(std::move(parsed.value().front()));
}

} // namespace diesel::platform::driver::hikvision::u3v
