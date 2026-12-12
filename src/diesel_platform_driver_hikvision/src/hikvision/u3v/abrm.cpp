#include "hikvision/u3v/abrm.hpp"

#include <array>
#include <cstdio>
#include <string>
#include <utility>

#include "hikvision/u3v/protocol.hpp"

namespace diesel::platform::driver::hikvision::u3v {
namespace {

std::string hex_addr(std::uint64_t address) {
    std::array<char, 24> buffer{};
    std::snprintf(buffer.data(), buffer.size(), "0x%llx",
                  static_cast<unsigned long long>(address));
    return std::string(buffer.data());
}

/// 去掉 64 B 定长字符串字段尾部的 NUL、空格与换行。
std::string decode_fixed_string(const std::vector<std::uint8_t>& bytes) {
    std::size_t length = 0;
    while (length < bytes.size() && bytes[length] != 0) {
        ++length;
    }
    std::string text(reinterpret_cast<const char*>(bytes.data()), length);
    while (!text.empty() &&
           (text.back() == ' ' || text.back() == '\r' || text.back() == '\n' || text.back() == '\t')) {
        text.pop_back();
    }
    return text;
}

Error wrap_required_failure(const AbrmFieldSpec& field, const Error& cause) {
    return make_error(cause.code,
                      std::string("读取 ABRM 字段 ") + field.chinese_name + "（" +
                          field.name + " @ " + hex_addr(field.address) + "）失败：" +
                          cause.message,
                      cause.vendor_code);
}

} // namespace

const AbrmFieldSpec* abrm_fields() noexcept {
    static constexpr AbrmFieldSpec kFields[kAbrmFieldCount] = {
        {"GenCPVersion", "GenCP 版本", AbrmFieldId::kGencpVersion, kAbrmGencpVersionAddress,
         kAbrmGencpVersionSize, true},
        {"ModelName", "型号名", AbrmFieldId::kModelName, kAbrmModelNameAddress, kAbrmModelNameSize,
         true},
        {"FamilyName", "系列名", AbrmFieldId::kFamilyName, kAbrmFamilyNameAddress,
         kAbrmFamilyNameSize, false},
        {"SerialNumber", "序列号", AbrmFieldId::kSerialNumber, kAbrmSerialNumberAddress,
         kAbrmSerialNumberSize, true},
        {"MaxDeviceResponseTime", "最大响应时间", AbrmFieldId::kResponseTime,
         kAbrmResponseTimeAddress, kAbrmResponseTimeSize, false},
        {"ManifestTableAddress", "manifest 表地址", AbrmFieldId::kManifestAddress,
         kAbrmManifestAddressAddress, kAbrmManifestAddressSize, false},
        {"SBRMAddress", "SBRM 地址", AbrmFieldId::kSbrmAddress, kAbrmSbrmAddressAddress,
         kAbrmSbrmAddressSize, false},
        {"HeartbeatTimeout", "心跳超时", AbrmFieldId::kHeartbeatTimeout, kAbrmHeartbeatTimeoutAddress,
         kAbrmHeartbeatTimeoutSize, false},
    };
    return kFields;
}

const AbrmFieldSpec* find_abrm_field(AbrmFieldId id) noexcept {
    const AbrmFieldSpec* fields = abrm_fields();
    for (std::size_t index = 0; index < kAbrmFieldCount; ++index) {
        if (fields[index].id == id) {
            return &fields[index];
        }
    }
    return nullptr;
}

Result<AbrmFields> read_abrm(RegisterIo& io) {
    AbrmFields fields;
    // 规范默认值（t1 实测：MV-CS016-10UC 的 ResponseTime=300 ms、manifest=0x60000、
    // SBRM=0x50000）；字段不可读时保留默认值而不是把 0 传给上层。
    fields.response_time_ms = kDefaultResponseTimeMs;
    fields.manifest_address = kDefaultManifestAddress;
    fields.sbrm_address = kDefaultSbrmAddress;
    const AbrmFieldSpec* table = abrm_fields();

    for (std::size_t index = 0; index < kAbrmFieldCount; ++index) {
        const AbrmFieldSpec& spec = table[index];
        auto result = io.read(spec.address, spec.size);
        if (!result.ok()) {
            if (spec.required) {
                return wrap_required_failure(spec, result.error());
            }
            fields.unreadable_fields.push_back(std::string(spec.name) + "（" +
                                               hex_addr(spec.address) + "）");
            continue;
        }

        const std::vector<std::uint8_t>& bytes = result.value();
        if (bytes.size() != spec.size) {
            if (spec.required) {
                return make_error(ErrorCode::kInternal,
                                  std::string("读取 ABRM 字段 ") + spec.chinese_name + "（" +
                                      spec.name + " @ " + hex_addr(spec.address) + "）返回 " +
                                      std::to_string(bytes.size()) + " B，期望 " +
                                      std::to_string(spec.size) + " B");
            }
            fields.unreadable_fields.push_back(std::string(spec.name) + "（" +
                                               hex_addr(spec.address) + "）");
            continue;
        }

        switch (spec.id) {
            case AbrmFieldId::kGencpVersion: {
                fields.gencp_version = load_u32_le(bytes.data());
                if (!gencp_version_supported(fields.gencp_version)) {
                    return make_error(ErrorCode::kNotSupported,
                                      "设备 GenCP 版本 " +
                                          gencp_version_string(fields.gencp_version) +
                                          " 低于本实现要求的 " +
                                          gencp_version_string(kMinGencpVersion) +
                                          "，无法使用 U3VCP 读写寄存器");
                }
                break;
            }
            case AbrmFieldId::kModelName: {
                fields.model_name = decode_fixed_string(bytes);
                if (fields.model_name.empty()) {
                    return make_error(ErrorCode::kInternal,
                                      "ABRM ModelName（0x44）为空，设备可能未正确初始化");
                }
                break;
            }
            case AbrmFieldId::kFamilyName:
                fields.family_name = decode_fixed_string(bytes);
                break;
            case AbrmFieldId::kSerialNumber: {
                fields.serial_number = decode_fixed_string(bytes);
                if (fields.serial_number.empty()) {
                    return make_error(ErrorCode::kInternal,
                                      "ABRM SerialNumber（0x144）为空，无法唯一标识设备");
                }
                break;
            }
            case AbrmFieldId::kResponseTime: {
                const std::uint32_t response_time = load_u32_le(bytes.data());
                // 0 表示设备未声明；退回规范默认 300 ms（实测值），避免超时退化为 0。
                fields.response_time_ms =
                    response_time == 0 ? kDefaultResponseTimeMs : response_time;
                break;
            }
            case AbrmFieldId::kManifestAddress: {
                const std::uint64_t manifest = load_u64_le(bytes.data());
                // 0 表示设备未声明 manifest 地址：沿用规范默认 0x60000（t1 实测值）。
                if (manifest != 0) {
                    fields.manifest_address = manifest;
                }
                break;
            }
            case AbrmFieldId::kSbrmAddress: {
                const std::uint64_t sbrm = load_u64_le(bytes.data());
                if (sbrm != 0) {
                    fields.sbrm_address = sbrm;
                }
                break;
            }
            case AbrmFieldId::kHeartbeatTimeout:
                fields.heartbeat_timeout_ms = load_u32_le(bytes.data());
                break;
        }
    }

    return fields;
}

std::string gencp_version_string(std::uint32_t version) {
    // GenCP 把版本压进一个 u32：高字节 Major、次字节 Minor、低 16 位 SubMinor。
    // 真机 0x00010001 即 GenCP 0.1.1（见 t1 报告 0x0000 字段 raw `01 00 01 00`）。
    const std::uint32_t major = (version >> 24) & 0xff;
    const std::uint32_t minor = (version >> 16) & 0xff;
    const std::uint32_t subminor = version & 0xffff;
    return std::to_string(major) + "." + std::to_string(minor) + "." + std::to_string(subminor);
}

bool gencp_version_supported(std::uint32_t version) noexcept {
    return version >= kMinGencpVersion;
}

} // namespace diesel::platform::driver::hikvision::u3v
