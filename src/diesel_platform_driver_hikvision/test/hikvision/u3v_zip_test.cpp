#include <gtest/gtest.h>

#include <zlib.h>

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "hikvision/u3v/zip.hpp"

namespace diesel::platform::driver::hikvision::u3v {
namespace {

using Bytes = std::vector<std::uint8_t>;

constexpr std::uint32_t kLocalSignature = 0x04034B50U;
constexpr std::uint32_t kCentralSignature = 0x02014B50U;
constexpr std::uint32_t kEocdSignature = 0x06054B50U;

void put_u16(Bytes& out, std::uint16_t value) {
    out.push_back(static_cast<std::uint8_t>(value & 0xFFU));
    out.push_back(static_cast<std::uint8_t>((value >> 8) & 0xFFU));
}

void put_u32(Bytes& out, std::uint32_t value) {
    for (int index = 0; index < 4; ++index) {
        out.push_back(static_cast<std::uint8_t>((value >> (8 * index)) & 0xFFU));
    }
}

std::uint32_t zip_crc(const Bytes& data) {
    return static_cast<std::uint32_t>(
        crc32(0L, data.empty() ? Z_NULL : data.data(), static_cast<uInt>(data.size())));
}

/// 用 zlib compress2 生成 zlib 流，再剥掉 2 B 头和 4 B Adler-32，得到 raw deflate。
Bytes raw_deflate(const Bytes& data) {
    uLongf bound = compressBound(static_cast<uLong>(data.size()));
    Bytes zlib_stream(bound, 0);
    const int rc =
        compress2(zlib_stream.data(), &bound, data.data(), static_cast<uLong>(data.size()), 6);
    EXPECT_EQ(rc, Z_OK);
    zlib_stream.resize(bound);
    EXPECT_GE(zlib_stream.size(), 6U);
    return Bytes(zlib_stream.begin() + 2, zlib_stream.end() - 4);
}

struct EntrySpec {
    std::string name;
    Bytes data;
    bool deflate = false;
    std::uint16_t override_method = 0;
    bool corrupt_crc = false;
};

/// 手写 ZIP：local header + data + central directory + EOCD。
Bytes build_zip(const std::vector<EntrySpec>& specs) {
    Bytes out;
    struct Record {
        std::string name;
        std::uint16_t method;
        std::uint32_t crc;
        std::uint32_t compressed_size;
        std::uint32_t uncompressed_size;
        std::uint32_t local_offset;
    };
    std::vector<Record> records;

    for (const auto& spec : specs) {
        Record record;
        record.name = spec.name;
        record.method = spec.deflate ? 8 : 0;
        if (spec.override_method != 0) {
            record.method = spec.override_method;
        }
        const Bytes compressed = spec.deflate ? raw_deflate(spec.data) : spec.data;
        record.crc = zip_crc(spec.data);
        if (spec.corrupt_crc) {
            record.crc ^= 0xFFFFFFFFU;
        }
        record.compressed_size = static_cast<std::uint32_t>(compressed.size());
        record.uncompressed_size = static_cast<std::uint32_t>(spec.data.size());
        record.local_offset = static_cast<std::uint32_t>(out.size());

        put_u32(out, kLocalSignature);
        put_u16(out, 20); // version needed
        put_u16(out, 0);  // flags
        put_u16(out, record.method);
        put_u16(out, 0); // time
        put_u16(out, 0); // date
        put_u32(out, record.crc);
        put_u32(out, record.compressed_size);
        put_u32(out, record.uncompressed_size);
        put_u16(out, static_cast<std::uint16_t>(record.name.size()));
        put_u16(out, 0); // extra length
        out.insert(out.end(), record.name.begin(), record.name.end());
        out.insert(out.end(), compressed.begin(), compressed.end());
        records.push_back(record);
    }

    const std::uint32_t central_offset = static_cast<std::uint32_t>(out.size());
    for (const auto& record : records) {
        put_u32(out, kCentralSignature);
        put_u16(out, 20); // version made by
        put_u16(out, 20); // version needed
        put_u16(out, 0);  // flags
        put_u16(out, record.method);
        put_u16(out, 0); // time
        put_u16(out, 0); // date
        put_u32(out, record.crc);
        put_u32(out, record.compressed_size);
        put_u32(out, record.uncompressed_size);
        put_u16(out, static_cast<std::uint16_t>(record.name.size()));
        put_u16(out, 0); // extra
        put_u16(out, 0); // comment
        put_u16(out, 0); // disk
        put_u16(out, 0); // internal attrs
        put_u32(out, 0); // external attrs
        put_u32(out, record.local_offset);
        out.insert(out.end(), record.name.begin(), record.name.end());
    }
    const std::uint32_t central_size = static_cast<std::uint32_t>(out.size()) - central_offset;

    put_u32(out, kEocdSignature);
    put_u16(out, 0); // disk
    put_u16(out, 0); // cd disk
    put_u16(out, static_cast<std::uint16_t>(records.size()));
    put_u16(out, static_cast<std::uint16_t>(records.size()));
    put_u32(out, central_size);
    put_u32(out, central_offset);
    put_u16(out, 0); // comment length
    return out;
}

Bytes text(const std::string& value) {
    return Bytes(value.begin(), value.end());
}

std::string as_text(const Bytes& bytes) {
    return std::string(bytes.begin(), bytes.end());
}

TEST(u3vZipTest, ParsesStoredEntry) {
    const Bytes archive = build_zip({{"genicam.xml", text("<RegisterDescription/>")}});
    auto parsed = parse_zip(archive.data(), archive.size());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    ASSERT_EQ(parsed.value().size(), 1U);
    EXPECT_EQ(parsed.value()[0].name, "genicam.xml");
    EXPECT_EQ(parsed.value()[0].method, 0);
    EXPECT_EQ(as_text(parsed.value()[0].data), "<RegisterDescription/>");
    EXPECT_EQ(parsed.value()[0].uncompressed_size, 22U);
}

TEST(u3vZipTest, ParsesDeflateEntry) {
    const std::string payload(4096, 'x');
    const Bytes archive = build_zip({{"genicam.xml", text(payload), true}});
    auto parsed = parse_zip(archive.data(), archive.size());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    ASSERT_EQ(parsed.value().size(), 1U);
    EXPECT_EQ(parsed.value()[0].method, 8);
    EXPECT_LT(parsed.value()[0].compressed_size, parsed.value()[0].uncompressed_size);
    EXPECT_EQ(as_text(parsed.value()[0].data), payload);
}

TEST(u3vZipTest, ParsesMultipleEntriesAndExtractsFirst) {
    const Bytes archive = build_zip(
        {{"first.xml", text("first"), false}, {"second.bin", text("second-second"), true}});
    auto parsed = parse_zip(archive.data(), archive.size());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    ASSERT_EQ(parsed.value().size(), 2U);
    EXPECT_EQ(parsed.value()[1].name, "second.bin");
    EXPECT_EQ(as_text(parsed.value()[1].data), "second-second");

    auto first = extract_first_file(archive.data(), archive.size());
    ASSERT_TRUE(first.ok()) << first.error().message;
    EXPECT_EQ(first.value().name, "first.xml");
    EXPECT_EQ(as_text(first.value().data), "first");
}

TEST(u3vZipTest, InflateRawRoundTrip) {
    const Bytes data = text("deflate payload for inflate_raw");
    const Bytes compressed = raw_deflate(data);
    auto inflated = inflate_raw(compressed.data(), compressed.size(), data.size());
    ASSERT_TRUE(inflated.ok()) << inflated.error().message;
    EXPECT_EQ(inflated.value(), data);
}

TEST(u3vZipTest, RejectsTruncatedArchive) {
    const Bytes archive = build_zip({{"a.xml", text("payload")}});
    auto truncated = archive;
    truncated.resize(truncated.size() - 8);
    auto parsed = parse_zip(truncated.data(), truncated.size());
    EXPECT_FALSE(parsed.ok());
    EXPECT_NE(parsed.error().message.find("EOCD"), std::string::npos) << parsed.error().message;
}

TEST(u3vZipTest, RejectsBadEocdSignature) {
    Bytes archive = build_zip({{"a.xml", text("payload")}});
    archive[archive.size() - 22] = 0;
    auto parsed = parse_zip(archive.data(), archive.size());
    EXPECT_FALSE(parsed.ok());
}

TEST(u3vZipTest, RejectsBadLocalHeader) {
    Bytes archive = build_zip({{"a.xml", text("payload")}});
    archive[0] = 0;
    auto parsed = parse_zip(archive.data(), archive.size());
    EXPECT_FALSE(parsed.ok());
    EXPECT_NE(parsed.error().message.find("本地头"), std::string::npos) << parsed.error().message;
}

TEST(u3vZipTest, RejectsUnsupportedMethod) {
    const Bytes archive =
        build_zip({{"a.xml", text("payload"), false, static_cast<std::uint16_t>(12)}});
    auto parsed = parse_zip(archive.data(), archive.size());
    EXPECT_FALSE(parsed.ok());
    EXPECT_EQ(parsed.error().code, ErrorCode::kNotSupported);
    EXPECT_NE(parsed.error().message.find("压缩方式"), std::string::npos) << parsed.error().message;
}

TEST(u3vZipTest, RejectsCrcMismatch) {
    const Bytes archive = build_zip({{"a.xml", text("payload"), false, 0, true}});
    auto parsed = parse_zip(archive.data(), archive.size());
    EXPECT_FALSE(parsed.ok());
    EXPECT_NE(parsed.error().message.find("CRC"), std::string::npos) << parsed.error().message;
}

TEST(u3vZipTest, RejectsEmptyInputAndEmptyArchive) {
    auto empty = parse_zip(nullptr, 0);
    EXPECT_FALSE(empty.ok());

    const Bytes archive = build_zip({});
    auto parsed = parse_zip(archive.data(), archive.size());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    EXPECT_TRUE(parsed.value().empty());

    auto first = extract_first_file(archive.data(), archive.size());
    EXPECT_FALSE(first.ok());
    EXPECT_NE(first.error().message.find("没有任何文件"), std::string::npos)
        << first.error().message;
}

TEST(u3vZipTest, RejectsTruncatedDeflateStream) {
    const Bytes data(2048, 'y');
    Bytes compressed = raw_deflate(data);
    compressed.resize(compressed.size() / 2);
    auto inflated = inflate_raw(compressed.data(), compressed.size(), data.size());
    EXPECT_FALSE(inflated.ok());
}

TEST(u3vZipTest, RejectsArchiveWhoseTotalUncompressedSizeExceedsAggregateLimit) {
    // 3 条 24 MiB 高可压缩负载：单条都低于 64 MiB 单文件上限，但整包合计 72 MiB。
    // 修复前 0.55 MB 左右的归档会解出 512 MB 以上；修复后必须在分配/解压前拒绝。
    std::vector<EntrySpec> specs;
    for (int index = 0; index < 3; ++index) {
        EntrySpec spec;
        spec.name = "bomb" + std::to_string(index) + ".xml";
        spec.data.assign(24U * 1024U * 1024U, 0x5A);
        spec.deflate = true;
        specs.push_back(std::move(spec));
    }
    const Bytes archive = build_zip(specs);
    specs.clear();
    specs.shrink_to_fit();
    // 输入本身很小，放大发生在解压阶段。
    ASSERT_LT(archive.size(), 1024U * 1024U);

    auto parsed = parse_zip(archive.data(), archive.size());
    EXPECT_FALSE(parsed.ok());
    EXPECT_NE(parsed.error().message.find("解压总量"), std::string::npos) << parsed.error().message;

    auto first = extract_first_file(archive.data(), archive.size());
    EXPECT_FALSE(first.ok());
}

TEST(u3vZipTest, KeepsMultipleSmallEntriesUnderAggregateLimit) {
    const Bytes archive = build_zip(
        {{"a.xml", text("alpha")}, {"b.bin", text("bravo"), true}, {"c.txt", text("charlie")}});
    auto parsed = parse_zip(archive.data(), archive.size());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    ASSERT_EQ(parsed.value().size(), 3U);
    EXPECT_EQ(parsed.value()[1].data, text("bravo"));
}

} // namespace
} // namespace diesel::platform::driver::hikvision::u3v
