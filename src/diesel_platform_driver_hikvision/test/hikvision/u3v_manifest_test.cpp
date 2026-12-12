#include <gtest/gtest.h>
#include <zlib.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "diesel/platform/result/error.hpp"
#include "hikvision/u3v/manifest.hpp"
#include "hikvision/u3v/register_io.hpp"
#include "hikvision/u3v/zip.hpp"

namespace diesel::platform::driver::hikvision::u3v {
namespace {

using Bytes = std::vector<std::uint8_t>;

constexpr std::uint64_t kTable = kManifestTableAddress;
constexpr std::uint64_t kZipAddress = 0x10000;
constexpr std::uint64_t kXmlAddress = 0x20000;
constexpr std::uint64_t kBigXmlAddress = 0x30000;

class SparseRegisterIo : public RegisterIo {
  public:
    Result<std::vector<std::uint8_t>> read(std::uint64_t address,
                                           std::size_t size) override {
        ++read_count;
        max_read_size = std::max(max_read_size, size);
        std::vector<std::uint8_t> output;
        output.reserve(size);
        for (std::size_t index = 0; index < size; ++index) {
            const auto found = memory.find(address + index);
            if (found == memory.end()) {
                return Result<std::vector<std::uint8_t>>::failure(make_error(
                    ErrorCode::kInternal,
                    "伪寄存器未初始化：0x" + std::to_string(address + index)));
            }
            output.push_back(found->second);
        }
        return Result<std::vector<std::uint8_t>>::success(std::move(output));
    }

    Result<void> write(std::uint64_t, const std::uint8_t*, std::size_t) override {
        return Result<void>::success();
    }

    void put_u32(std::uint64_t address, std::uint32_t value) {
        for (int index = 0; index < 4; ++index) {
            memory[address + static_cast<std::uint64_t>(index)] =
                static_cast<std::uint8_t>((value >> (8 * index)) & 0xFFU);
        }
    }
    void put_u64(std::uint64_t address, std::uint64_t value) {
        for (int index = 0; index < 8; ++index) {
            memory[address + static_cast<std::uint64_t>(index)] =
                static_cast<std::uint8_t>((value >> (8 * index)) & 0xFFU);
        }
    }
    void put_bytes(std::uint64_t address, const Bytes& data) {
        for (std::size_t index = 0; index < data.size(); ++index) {
            memory[address + index] = data[index];
        }
    }
    void put_text(std::uint64_t address, const std::string& text) {
        put_bytes(address, Bytes(text.begin(), text.end()));
    }

    std::map<std::uint64_t, std::uint8_t> memory;
    int read_count = 0;
    std::size_t max_read_size = 0;
};

void put_u16(Bytes& out, std::uint16_t value) {
    out.push_back(static_cast<std::uint8_t>(value & 0xFFU));
    out.push_back(static_cast<std::uint8_t>((value >> 8) & 0xFFU));
}
void put_u32(Bytes& out, std::uint32_t value) {
    for (int index = 0; index < 4; ++index) {
        out.push_back(static_cast<std::uint8_t>((value >> (8 * index)) & 0xFFU));
    }
}

/// 单文件 stored ZIP：local header + 数据 + central directory + EOCD。
Bytes build_stored_zip(const std::string& name, const std::string& payload) {
    const std::uint32_t crc = static_cast<std::uint32_t>(
        crc32(0L, reinterpret_cast<const Bytef*>(payload.data()),
              static_cast<uInt>(payload.size())));
    Bytes out;
    put_u32(out, 0x04034B50U);
    put_u16(out, 20);
    put_u16(out, 0);
    put_u16(out, 0); // stored
    put_u16(out, 0);
    put_u16(out, 0);
    put_u32(out, crc);
    put_u32(out, static_cast<std::uint32_t>(payload.size()));
    put_u32(out, static_cast<std::uint32_t>(payload.size()));
    put_u16(out, static_cast<std::uint16_t>(name.size()));
    put_u16(out, 0);
    out.insert(out.end(), name.begin(), name.end());
    out.insert(out.end(), payload.begin(), payload.end());

    const std::uint32_t central_offset = static_cast<std::uint32_t>(out.size());
    put_u32(out, 0x02014B50U);
    put_u16(out, 20);
    put_u16(out, 20);
    put_u16(out, 0);
    put_u16(out, 0);
    put_u16(out, 0);
    put_u16(out, 0);
    put_u32(out, crc);
    put_u32(out, static_cast<std::uint32_t>(payload.size()));
    put_u32(out, static_cast<std::uint32_t>(payload.size()));
    put_u16(out, static_cast<std::uint16_t>(name.size()));
    put_u16(out, 0);
    put_u16(out, 0);
    put_u16(out, 0);
    put_u16(out, 0);
    put_u32(out, 0);
    put_u32(out, 0);
    out.insert(out.end(), name.begin(), name.end());

    put_u32(out, 0x06054B50U);
    put_u16(out, 0);
    put_u16(out, 0);
    put_u16(out, 1);
    put_u16(out, 1);
    put_u32(out, static_cast<std::uint32_t>(out.size()) - central_offset);
    put_u32(out, central_offset);
    put_u16(out, 0);
    return out;
}

void put_entry(SparseRegisterIo& io, std::uint64_t address, std::uint32_t version,
               std::uint32_t schema, std::uint64_t file_address,
               std::uint64_t size, std::uint8_t hash_fill,
               std::uint64_t hash_algorithm) {
    io.put_u32(address, version);
    io.put_u32(address + 4, schema);
    io.put_u64(address + 8, file_address);
    io.put_u64(address + 0x10, size);
    for (std::uint64_t index = 0; index < 16; ++index) {
        io.memory[address + 0x18 + index] = hash_fill;
    }
    io.put_u64(address + 0x28, hash_algorithm);
    for (std::uint64_t index = 0x30; index < kManifestEntrySize; ++index) {
        io.memory[address + index] = 0;
    }
}

struct Fixture {
    SparseRegisterIo io;
    Bytes zip;
    std::string xml;

    void build_two_file_table() {
        zip = build_stored_zip("genicam.xml", "<RegisterDescription/>");
        xml = "<RegisterDescription ModelName=\"Fake\"/>";
        io.put_u64(kTable, 2);
        put_entry(io, kTable + 8, 0x01000000U, 0x0403U, kZipAddress,
                  static_cast<std::uint64_t>(zip.size()), 0x11, 1);
        put_entry(io, kTable + 8 + kManifestEntrySize, 0x02000305U, 0x0003U,
                  kXmlAddress, static_cast<std::uint64_t>(xml.size()), 0x22, 0);
        io.put_bytes(kZipAddress, zip);
        io.put_text(kXmlAddress, xml);
    }
};

TEST(u3vManifestTest, ReadsManifestEntriesAndDecodesFields) {
    Fixture fixture;
    fixture.build_two_file_table();
    auto manifest = read_manifest(fixture.io);
    ASSERT_TRUE(manifest.ok()) << manifest.error().message;
    ASSERT_EQ(manifest.value().entries.size(), 2U);

    const ManifestFile& zip_file = manifest.value().entries[0];
    EXPECT_EQ(zip_file.version_major, 1);
    EXPECT_EQ(zip_file.version_minor, 0);
    EXPECT_EQ(zip_file.version_subminor, 0);
    EXPECT_EQ(zip_file.schema_type, kManifestSchemaTypeZip);
    EXPECT_TRUE(zip_file.is_zip());
    EXPECT_EQ(zip_file.address, kZipAddress);
    EXPECT_EQ(zip_file.size, fixture.zip.size());
    EXPECT_EQ(zip_file.hash[0], 0x11);
    EXPECT_EQ(zip_file.hash[15], 0x11);
    EXPECT_EQ(zip_file.hash_algorithm, 1U);

    const ManifestFile& xml_file = manifest.value().entries[1];
    EXPECT_EQ(xml_file.version_major, 2);
    EXPECT_EQ(xml_file.version_subminor, 0x0305);
    EXPECT_EQ(xml_file.schema_type, kManifestSchemaTypeXml);
    EXPECT_FALSE(xml_file.is_zip());
}

TEST(u3vManifestTest, ReadsZipPayloadAndExtractsGenicamXml) {
    Fixture fixture;
    fixture.build_two_file_table();
    auto manifest = read_manifest(fixture.io);
    ASSERT_TRUE(manifest.ok()) << manifest.error().message;

    auto payload = read_manifest_payload(fixture.io, manifest.value().entries[0]);
    ASSERT_TRUE(payload.ok()) << payload.error().message;
    EXPECT_EQ(payload.value(), fixture.zip);

    auto archive = read_genicam_archive(fixture.io);
    ASSERT_TRUE(archive.ok()) << archive.error().message;
    EXPECT_TRUE(archive.value().manifest_file.is_zip());
    EXPECT_EQ(archive.value().entry.name, "genicam.xml");
    EXPECT_EQ(std::string(archive.value().entry.data.begin(),
                          archive.value().entry.data.end()),
              "<RegisterDescription/>");

    auto xml = read_genicam_xml(fixture.io);
    ASSERT_TRUE(xml.ok()) << xml.error().message;
    EXPECT_EQ(xml.value(), "<RegisterDescription/>");
}

TEST(u3vManifestTest, PrefersZipOverRawXml) {
    Fixture fixture;
    fixture.build_two_file_table();
    auto archive = read_genicam_archive(fixture.io);
    ASSERT_TRUE(archive.ok()) << archive.error().message;
    EXPECT_TRUE(archive.value().manifest_file.is_zip());
}

TEST(u3vManifestTest, ReadsRawXmlInChunksOfAtMost1500Bytes) {
    SparseRegisterIo io;
    const std::string xml =
        "<RegisterDescription ModelName=\"Chunked\"><!--" +
        std::string(4000, 'x') + "--></RegisterDescription>";
    ASSERT_GT(xml.size(), 1500U);
    io.put_u64(kTable, 1);
    put_entry(io, kTable + 8, 0x01000000U, 0x0003U, kBigXmlAddress,
              static_cast<std::uint64_t>(xml.size()), 0x33, 0);
    io.put_text(kBigXmlAddress, xml);

    auto manifest = read_manifest(io);
    ASSERT_TRUE(manifest.ok()) << manifest.error().message;
    io.read_count = 0;
    io.max_read_size = 0;
    auto payload = read_manifest_payload(io, manifest.value().entries.front());
    ASSERT_TRUE(payload.ok()) << payload.error().message;
    EXPECT_EQ(std::string(payload.value().begin(), payload.value().end()), xml);
    EXPECT_EQ(io.max_read_size, kManifestReadChunkSize);
    // 4000 B 负载按 1500 + 1500 + 1000 读三次。
    EXPECT_EQ(io.read_count, 3);

    auto parsed = read_genicam_xml(io);
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    EXPECT_EQ(parsed.value(), xml);
}

TEST(u3vManifestTest, RejectsEmptyOrOversizedEntryCount) {
    SparseRegisterIo empty;
    empty.put_u64(kTable, 0);
    auto zero = read_manifest(empty);
    EXPECT_FALSE(zero.ok());
    EXPECT_NE(zero.error().message.find("条目数为 0"), std::string::npos)
        << zero.error().message;

    SparseRegisterIo too_many;
    too_many.put_u64(kTable, kManifestMaxEntries + 1);
    auto many = read_manifest(too_many);
    EXPECT_FALSE(many.ok());
    EXPECT_NE(many.error().message.find("超过上限"), std::string::npos)
        << many.error().message;
}

TEST(u3vManifestTest, RejectsInvalidEntrySizeAndTruncatedTable) {
    SparseRegisterIo zero_size;
    zero_size.put_u64(kTable, 1);
    put_entry(zero_size, kTable + 8, 0x01000000U, 0x0403U, kZipAddress, 0, 0x11, 0);
    auto parsed = read_manifest(zero_size);
    EXPECT_FALSE(parsed.ok());
    EXPECT_NE(parsed.error().message.find("大小为 0"), std::string::npos)
        << parsed.error().message;

    SparseRegisterIo oversized;
    oversized.put_u64(kTable, 1);
    put_entry(oversized, kTable + 8, 0x01000000U, 0x0403U, kZipAddress,
              kManifestMaxPayloadBytes + 1, 0x11, 0);
    auto too_big = read_manifest(oversized);
    EXPECT_FALSE(too_big.ok());
    EXPECT_NE(too_big.error().message.find("16 MiB"), std::string::npos)
        << too_big.error().message;

    SparseRegisterIo truncated;
    truncated.put_u64(kTable, 1); // 没有 entry 64 B
    auto missing = read_manifest(truncated);
    EXPECT_FALSE(missing.ok());
    EXPECT_NE(missing.error().message.find("manifest 条目"), std::string::npos)
        << missing.error().message;
}

TEST(u3vManifestTest, RejectsCorruptZipPayload) {
    SparseRegisterIo io;
    Bytes corrupt(32, 0xAB);
    io.put_u64(kTable, 1);
    put_entry(io, kTable + 8, 0x01000000U, 0x0403U, kZipAddress,
              static_cast<std::uint64_t>(corrupt.size()), 0x11, 0);
    io.put_bytes(kZipAddress, corrupt);

    auto archive = read_genicam_archive(io);
    EXPECT_FALSE(archive.ok());
    EXPECT_NE(archive.error().message.find("解包"), std::string::npos)
        << archive.error().message;
}

TEST(u3vManifestTest, RejectsManifestWithoutUsableFile) {
    SparseRegisterIo io;
    io.put_u64(kTable, 1);
    // schema_type = 3，既不是 XML 也不是 ZIP。
    put_entry(io, kTable + 8, 0x01000000U, 0x0C03U, kZipAddress, 16, 0x11, 0);
    io.put_text(kZipAddress, "0123456789abcdef");

    auto archive = read_genicam_archive(io);
    EXPECT_FALSE(archive.ok());
    EXPECT_EQ(archive.error().code, ErrorCode::kNotSupported);
    EXPECT_NE(archive.error().message.find("GenICam"), std::string::npos)
        << archive.error().message;
}

} // namespace
} // namespace diesel::platform::driver::hikvision::u3v
