#include "hikvision/u3v/manifest.hpp"

#include <algorithm>
#include <cstring>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "diesel/platform/result/error.hpp"

namespace diesel::platform::driver::hikvision::u3v {

namespace {

using Bytes = std::vector<std::uint8_t>;

std::uint32_t read_u32(const std::uint8_t* data) {
    return static_cast<std::uint32_t>(data[0]) |
           (static_cast<std::uint32_t>(data[1]) << 8) |
           (static_cast<std::uint32_t>(data[2]) << 16) |
           (static_cast<std::uint32_t>(data[3]) << 24);
}

std::uint64_t read_u64(const std::uint8_t* data) {
    std::uint64_t value = 0;
    for (int index = 7; index >= 0; --index) {
        value = (value << 8) | static_cast<std::uint64_t>(data[index]);
    }
    return value;
}

Result<Bytes> read_bytes(RegisterIo& io, std::uint64_t address, std::size_t size,
                         std::string_view what) {
    Bytes output;
    output.reserve(size);
    std::size_t offset = 0;
    while (offset < size) {
        const std::size_t chunk = std::min(kManifestReadChunkSize, size - offset);
        auto result = io.read(address + offset, chunk);
        if (!result.ok()) {
            return Result<Bytes>::failure(make_error(
                result.error().code,
                std::string(what) + "：读取 0x" + std::to_string(address + offset) +
                    " 失败（" + std::to_string(chunk) + " B）：" +
                    result.error().message));
        }
        if (result.value().size() != chunk) {
            return Result<Bytes>::failure(make_error(
                ErrorCode::kInvalidArgument,
                std::string(what) + "：0x" + std::to_string(address + offset) +
                    " 期望返回 " + std::to_string(chunk) + " B，实际 " +
                    std::to_string(result.value().size()) + " B"));
        }
        output.insert(output.end(), result.value().begin(), result.value().end());
        offset += chunk;
    }
    return Result<Bytes>::success(std::move(output));
}

Result<ManifestFile> parse_entry(const std::uint8_t* raw) {
    ManifestFile file;
    const std::uint32_t version = read_u32(raw);
    file.version_major = static_cast<std::uint8_t>(version >> 24);
    file.version_minor = static_cast<std::uint8_t>(version >> 16);
    file.version_subminor = static_cast<std::uint16_t>(version & 0xFFFFU);
    file.schema = read_u32(raw + 4);
    // USB3 Vision 规范：ManifestFileSchema 的 bits 10..15 是文件类型。
    file.schema_type = (file.schema >> 10) & 0x3FU;
    file.address = read_u64(raw + 8);
    file.size = read_u64(raw + 0x10);
    std::memcpy(file.hash.data(), raw + 0x18, file.hash.size());
    file.hash_algorithm = read_u64(raw + 0x28);

    if (file.size == 0) {
        return Result<ManifestFile>::failure(make_error(
            ErrorCode::kInvalidArgument, "manifest 条目的文件大小为 0，无法读取"));
    }
    if (file.size > kManifestMaxPayloadBytes) {
        return Result<ManifestFile>::failure(make_error(
            ErrorCode::kInvalidArgument,
            "manifest 条目大小 " + std::to_string(file.size) +
                " B 超过 16 MiB 上限（真机 ZIP 100,375 B / XML 1,119,900 B）"));
    }
    if (file.address > std::numeric_limits<std::uint64_t>::max() - file.size) {
        return Result<ManifestFile>::failure(make_error(
            ErrorCode::kInvalidArgument, "manifest 条目的地址 + 大小溢出 64 位"));
    }
    return Result<ManifestFile>::success(file);
}

/// 选择要用的条目：优先 ZIP，其次 raw XML。
Result<ManifestFile> select_file(const Manifest& manifest) {
    for (const auto& file : manifest.entries) {
        if (file.schema_type == kManifestSchemaTypeZip) {
            return Result<ManifestFile>::success(file);
        }
    }
    for (const auto& file : manifest.entries) {
        if (file.schema_type == kManifestSchemaTypeXml) {
            return Result<ManifestFile>::success(file);
        }
    }
    return Result<ManifestFile>::failure(make_error(
        ErrorCode::kNotSupported,
        "manifest 里没有可用的 GenICam 文件（既不是 ZIP 也不是 raw XML）"));
}

} // namespace

Result<Manifest> read_manifest(RegisterIo& io, std::uint64_t table_address) {
    Manifest manifest;
    auto header = io.read(table_address, kManifestTableHeaderSize);
    if (!header.ok()) {
        return Result<Manifest>::failure(make_error(
            header.error().code,
            "读取 manifest 表头（0x" + std::to_string(table_address) +
                "）失败：" + header.error().message));
    }
    if (header.value().size() != kManifestTableHeaderSize) {
        return Result<Manifest>::failure(make_error(
            ErrorCode::kInvalidArgument,
            "manifest 表头应返回 8 B，实际 " +
                std::to_string(header.value().size()) + " B"));
    }
    manifest.entry_count = read_u64(header.value().data());
    if (manifest.entry_count == 0) {
        return Result<Manifest>::failure(make_error(
            ErrorCode::kInvalidArgument, "manifest 表的条目数为 0，设备没有发布 GenICam 文件"));
    }
    if (manifest.entry_count > kManifestMaxEntries) {
        return Result<Manifest>::failure(make_error(
            ErrorCode::kInvalidArgument,
            "manifest 条目数 " + std::to_string(manifest.entry_count) +
                " 超过上限 32"));
    }

    manifest.entries.reserve(static_cast<std::size_t>(manifest.entry_count));
    for (std::uint64_t index = 0; index < manifest.entry_count; ++index) {
        const std::uint64_t entry_address =
            table_address + kManifestTableHeaderSize + index * kManifestEntrySize;
        auto raw = read_bytes(io, entry_address, kManifestEntrySize, "manifest 条目");
        if (!raw.ok()) {
            return Result<Manifest>::failure(raw.error());
        }
        auto parsed = parse_entry(raw.value().data());
        if (!parsed.ok()) {
            return Result<Manifest>::failure(parsed.error());
        }
        manifest.entries.push_back(parsed.value());
    }
    return Result<Manifest>::success(std::move(manifest));
}

Result<Bytes> read_manifest_payload(RegisterIo& io, const ManifestFile& file) {
    if (file.size > kManifestMaxPayloadBytes) {
        return Result<Bytes>::failure(make_error(
            ErrorCode::kInvalidArgument,
            "manifest 负载 " + std::to_string(file.size) + " B 超过 16 MiB 上限"));
    }
    if (file.size == 0) {
        return Result<Bytes>::failure(
            make_error(ErrorCode::kInvalidArgument, "manifest 负载大小为 0"));
    }
    return read_bytes(io, file.address, static_cast<std::size_t>(file.size),
                      "manifest 负载");
}

Result<GenicamArchive> read_genicam_archive(RegisterIo& io,
                                            std::uint64_t table_address) {
    auto manifest = read_manifest(io, table_address);
    if (!manifest.ok()) {
        return Result<GenicamArchive>::failure(manifest.error());
    }
    auto file = select_file(manifest.value());
    if (!file.ok()) {
        return Result<GenicamArchive>::failure(file.error());
    }
    auto payload = read_manifest_payload(io, file.value());
    if (!payload.ok()) {
        return Result<GenicamArchive>::failure(payload.error());
    }

    GenicamArchive archive;
    archive.manifest_file = file.value();
    if (file.value().is_zip()) {
        auto entry = extract_first_file(payload.value());
        if (!entry.ok()) {
            return Result<GenicamArchive>::failure(make_error(
                entry.error().code,
                "解包 manifest ZIP 失败：" + entry.error().message));
        }
        archive.entry = std::move(entry.value());
    } else {
        archive.entry.name.clear();
        archive.entry.method = 0;
        archive.entry.uncompressed_size =
            static_cast<std::uint32_t>(payload.value().size());
        archive.entry.compressed_size = archive.entry.uncompressed_size;
        archive.entry.data = std::move(payload.value());
    }
    return Result<GenicamArchive>::success(std::move(archive));
}

Result<std::string> read_genicam_xml(RegisterIo& io, std::uint64_t table_address) {
    auto archive = read_genicam_archive(io, table_address);
    if (!archive.ok()) {
        return Result<std::string>::failure(archive.error());
    }
    if (archive.value().entry.data.empty()) {
        return Result<std::string>::failure(make_error(
            ErrorCode::kInvalidArgument, "GenICam 文件内容为空"));
    }
    const auto& data = archive.value().entry.data;
    return Result<std::string>::success(
        std::string(reinterpret_cast<const char*>(data.data()), data.size()));
}

} // namespace diesel::platform::driver::hikvision::u3v
