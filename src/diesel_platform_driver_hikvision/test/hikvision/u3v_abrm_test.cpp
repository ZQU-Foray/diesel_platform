// ABRM 字段表与读取流程单测：用内存映射伪 RegisterIo，不接相机。

#include <gtest/gtest.h>

#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "hikvision/u3v/abrm.hpp"
#include "hikvision/u3v/protocol.hpp" // store_u32_le / store_u64_le
#include "hikvision/u3v/register_io.hpp"

namespace diesel::platform::driver::hikvision::u3v {
namespace {

/// 内存映射伪寄存器：按地址精确命中，未登记的地址视为不可读。
class FakeRegisterIo final : public RegisterIo {
  public:
    Result<std::vector<std::uint8_t>> read(std::uint64_t address, std::size_t size) override {
        ++read_calls;
        if (failed.count(address) != 0) {
            return make_error(ErrorCode::kDisconnected,
                              "伪设备读失败：地址 " + std::to_string(address));
        }
        const auto it = map.find(address);
        if (it == map.end()) {
            return make_error(ErrorCode::kDisconnected,
                              "伪设备无此地址：" + std::to_string(address));
        }
        std::vector<std::uint8_t> bytes = it->second;
        bytes.resize(size, 0);
        return bytes;
    }

    Result<void> write(std::uint64_t address, const std::uint8_t* data, std::size_t size) override {
        map[address].assign(data, data + size);
        return Result<void>::success();
    }

    std::map<std::uint64_t, std::vector<std::uint8_t>> map;
    std::set<std::uint64_t> failed;
    int read_calls = 0;
};

void put_u32(FakeRegisterIo& io, std::uint64_t address, std::uint32_t value) {
    std::vector<std::uint8_t> bytes(4, 0);
    store_u32_le(bytes.data(), value);
    io.map[address] = bytes;
}

void put_u64(FakeRegisterIo& io, std::uint64_t address, std::uint64_t value) {
    std::vector<std::uint8_t> bytes(8, 0);
    store_u64_le(bytes.data(), value);
    io.map[address] = bytes;
}

void put_fixed_string(FakeRegisterIo& io, std::uint64_t address, std::uint16_t size,
                      const std::string& text) {
    std::vector<std::uint8_t> bytes(size, 0);
    for (std::size_t index = 0; index < text.size() && index < bytes.size(); ++index) {
        bytes[index] = static_cast<std::uint8_t>(text[index]);
    }
    io.map[address] = bytes;
}

/// 填满一整套合法 ABRM（值取自 t1 报告里的 MV-CS016-10UC）。
FakeRegisterIo make_device() {
    FakeRegisterIo io;
    put_u32(io, kAbrmGencpVersionAddress, 0x00010001);
    put_fixed_string(io, kAbrmModelNameAddress, kAbrmModelNameSize, "MV-CS016-10UC");
    put_fixed_string(io, kAbrmFamilyNameAddress, kAbrmFamilyNameSize, "MV-CS");
    put_fixed_string(io, kAbrmSerialNumberAddress, kAbrmSerialNumberSize, "DB2967158");
    put_u32(io, kAbrmResponseTimeAddress, 300);
    put_u64(io, kAbrmManifestAddressAddress, 0x60000);
    put_u64(io, kAbrmSbrmAddressAddress, 0x50000);
    put_u32(io, kAbrmHeartbeatTimeoutAddress, 1000);
    return io;
}

TEST(u3vAbrm, FieldTableLayout) {
    const AbrmFieldSpec* fields = abrm_fields();
    ASSERT_NE(fields, nullptr);
    EXPECT_EQ(kAbrmFieldCount, 8U);

    std::set<std::uint64_t> addresses;
    for (std::size_t index = 0; index < kAbrmFieldCount; ++index) {
        EXPECT_NE(fields[index].name, nullptr);
        EXPECT_GT(fields[index].size, 0);
        EXPECT_TRUE(addresses.insert(fields[index].address).second);
    }

    const AbrmFieldSpec* model = find_abrm_field(AbrmFieldId::kModelName);
    ASSERT_NE(model, nullptr);
    EXPECT_EQ(model->address, 0x44U);
    EXPECT_EQ(model->size, 64U);
    EXPECT_TRUE(model->required);
    EXPECT_EQ(find_abrm_field(AbrmFieldId::kFamilyName)->address, 0x84U);
    EXPECT_EQ(find_abrm_field(AbrmFieldId::kSerialNumber)->address, 0x144U);
    EXPECT_EQ(find_abrm_field(AbrmFieldId::kManifestAddress)->address, 0x1d0U);
    EXPECT_EQ(find_abrm_field(AbrmFieldId::kSbrmAddress)->address, 0x1d8U);
    EXPECT_EQ(find_abrm_field(AbrmFieldId::kHeartbeatTimeout)->address, 0x1e8U);
}

TEST(u3vAbrm, ReadsFullTable) {
    FakeRegisterIo io = make_device();
    auto fields = read_abrm(io);
    ASSERT_TRUE(fields.ok());
    EXPECT_EQ(io.read_calls, 8);

    EXPECT_EQ(fields.value().gencp_version, 0x00010001U);
    EXPECT_EQ(fields.value().model_name, "MV-CS016-10UC");
    EXPECT_EQ(fields.value().family_name, "MV-CS");
    EXPECT_EQ(fields.value().serial_number, "DB2967158");
    EXPECT_EQ(fields.value().response_time_ms, 300U);
    EXPECT_EQ(fields.value().manifest_address, 0x60000U);
    EXPECT_EQ(fields.value().sbrm_address, 0x50000U);
    EXPECT_EQ(fields.value().heartbeat_timeout_ms, 1000U);
    EXPECT_TRUE(fields.value().unreadable_fields.empty());
}

TEST(u3vAbrm, OptionalFieldsFallBackToDefaults) {
    FakeRegisterIo io = make_device();
    // FamilyName / HeartbeatTimeout 在消费级机型上可能未实现。
    io.failed.insert(kAbrmFamilyNameAddress);
    io.failed.insert(kAbrmHeartbeatTimeoutAddress);
    io.failed.insert(kAbrmResponseTimeAddress);
    io.failed.insert(kAbrmManifestAddressAddress);
    io.failed.insert(kAbrmSbrmAddressAddress);

    auto fields = read_abrm(io);
    ASSERT_TRUE(fields.ok());
    EXPECT_EQ(fields.value().response_time_ms, kDefaultResponseTimeMs);
    EXPECT_EQ(fields.value().manifest_address, kDefaultManifestAddress);
    EXPECT_EQ(fields.value().sbrm_address, kDefaultSbrmAddress);
    EXPECT_TRUE(fields.value().family_name.empty());
    EXPECT_EQ(fields.value().heartbeat_timeout_ms, 0U);
    EXPECT_EQ(fields.value().unreadable_fields.size(), 5U);

    bool saw_family = false;
    for (const std::string& name : fields.value().unreadable_fields) {
        if (name.find("FamilyName") != std::string::npos) {
            saw_family = true;
        }
    }
    EXPECT_TRUE(saw_family);
}

TEST(u3vAbrm, MissingRequiredFieldReportsFieldAndAddress) {
    FakeRegisterIo io = make_device();
    io.failed.insert(kAbrmModelNameAddress);
    auto fields = read_abrm(io);
    ASSERT_FALSE(fields.ok());
    EXPECT_EQ(fields.error().code, ErrorCode::kDisconnected);
    EXPECT_NE(fields.error().message.find("ModelName"), std::string::npos);
    EXPECT_NE(fields.error().message.find("0x44"), std::string::npos);
}

TEST(u3vAbrm, EmptySerialNumberIsAnError) {
    FakeRegisterIo io = make_device();
    put_fixed_string(io, kAbrmSerialNumberAddress, kAbrmSerialNumberSize, "");
    auto fields = read_abrm(io);
    ASSERT_FALSE(fields.ok());
    EXPECT_EQ(fields.error().code, ErrorCode::kInternal);
    EXPECT_NE(fields.error().message.find("SerialNumber"), std::string::npos);
}

TEST(u3vAbrm, GencpVersionGate) {
    FakeRegisterIo io = make_device();
    put_u32(io, kAbrmGencpVersionAddress, 0x00010000);
    auto fields = read_abrm(io);
    ASSERT_FALSE(fields.ok());
    EXPECT_EQ(fields.error().code, ErrorCode::kNotSupported);
    // GenCP 1.0（0x00010000）按规范是 "1.0"。
    EXPECT_NE(fields.error().message.find("1.0"), std::string::npos);

    EXPECT_TRUE(gencp_version_supported(0x00010001));
    EXPECT_FALSE(gencp_version_supported(0x00010000));
    // 高 16 位 Major、低 16 位 Minor：真机 raw `01 00 01 00` = 0x00010001 = GenCP 1.1。
    EXPECT_EQ(gencp_version_string(0x00010001), "1.1");
    EXPECT_EQ(gencp_version_string(0x00020003), "2.3");
    EXPECT_EQ(gencp_version_string(0), "0.0");
}

TEST(u3vAbrm, ZeroManifestAndResponseFallBack) {
    FakeRegisterIo io = make_device();
    put_u32(io, kAbrmResponseTimeAddress, 0);
    put_u64(io, kAbrmManifestAddressAddress, 0);
    put_u64(io, kAbrmSbrmAddressAddress, 0);
    auto fields = read_abrm(io);
    ASSERT_TRUE(fields.ok());
    // 0 视为设备未声明，回退到规范默认值而不是把 0 传给上层。
    EXPECT_EQ(fields.value().response_time_ms, kDefaultResponseTimeMs);
    EXPECT_EQ(fields.value().manifest_address, kDefaultManifestAddress);
    EXPECT_EQ(fields.value().sbrm_address, kDefaultSbrmAddress);
}

} // namespace
} // namespace diesel::platform::driver::hikvision::u3v
