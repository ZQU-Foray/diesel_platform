#include "hikvision/u3v/nodes.hpp"

#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "diesel/platform/result/error.hpp"

namespace diesel::platform::driver::hikvision::u3v {

namespace {

using Bytes = std::vector<std::uint8_t>;

// Gain 的斜率/偏移、FpsUnit 的寄存器与长度都来自 FeatureModel（XML 的
// FormulaTo/FormulaFrom、pVariable、Offset），这里不再保留任何换算常数。
// 读回重试轮数/间隔上限，挡住调用方传入离谱值。
constexpr int kMaxReadbackRounds = 1000;
constexpr std::chrono::milliseconds kMaxReadbackInterval{1000};

template <typename T> Result<T> fail(ErrorCode code, std::string message) {
    return Result<T>::failure(make_error(code, std::move(message)));
}

Result<void> fail_void(ErrorCode code, std::string message) {
    return Result<void>::failure(make_error(code, std::move(message)));
}

std::string describe(const NodeModel& node) {
    std::string text = "'" + node.name + "'";
    if (node.address_known) {
        text += "（地址 0x";
        const char digits[] = "0123456789abcdef";
        std::string address;
        std::uint64_t value = node.address;
        do {
            address.push_back(digits[value & 0xFU]);
            value >>= 4;
        } while (value != 0);
        text.append(address.rbegin(), address.rend());
        text += "）";
    }
    return text;
}

std::uint64_t length_bits(std::uint32_t length) {
    return static_cast<std::uint64_t>(length) * 8U;
}

std::uint64_t bit_mask(std::uint64_t bits) {
    if (bits >= 64) {
        return std::numeric_limits<std::uint64_t>::max();
    }
    return (std::uint64_t{1} << bits) - 1U;
}

bool valid_integer_length(std::uint32_t length) {
    return length == 1 || length == 2 || length == 4 || length == 8;
}

std::uint64_t read_unsigned(const Bytes& bytes, bool big_endian) {
    std::uint64_t value = 0;
    if (big_endian) {
        for (const std::uint8_t byte : bytes) {
            value = (value << 8) | byte;
        }
    } else {
        for (std::size_t index = bytes.size(); index-- > 0;) {
            value = (value << 8) | bytes[index];
        }
    }
    return value;
}

Bytes write_unsigned(std::uint64_t value, std::uint32_t length, bool big_endian) {
    Bytes bytes(length, 0);
    for (std::uint32_t index = 0; index < length; ++index) {
        const std::uint8_t byte = static_cast<std::uint8_t>(
            (value >> (8U * (big_endian ? length - 1 - index : index))) & 0xFFU);
        bytes[index] = byte;
    }
    return bytes;
}

std::int64_t sign_extend(std::uint64_t value, std::uint64_t bits) {
    if (bits == 0 || bits >= 64) {
        return static_cast<std::int64_t>(value);
    }
    const std::uint64_t sign = std::uint64_t{1} << (bits - 1);
    if ((value & sign) != 0) {
        value |= ~bit_mask(bits);
    }
    return static_cast<std::int64_t>(value);
}

/**
 * @brief 把寄存器原始字节解成整数（MaskedIntReg 会先取位段）。
 */
bool decode_integer(const NodeModel& node, const Bytes& bytes, std::int64_t& value,
                    std::string& why) {
    if (bytes.size() != node.length) {
        why = "读回长度 " + std::to_string(bytes.size()) + " B 与模型 " +
              std::to_string(node.length) + " B 不一致";
        return false;
    }
    if (!valid_integer_length(node.length)) {
        why = "整数寄存器长度 " + std::to_string(node.length) + " B 不受支持";
        return false;
    }
    std::uint64_t raw = read_unsigned(bytes, node.big_endian);
    if (node.masked) {
        const std::uint64_t width = static_cast<std::uint64_t>(node.mask_msb) - node.mask_lsb + 1U;
        if (width == 0 || width > length_bits(node.length)) {
            why = "MaskedIntReg 的位段超出寄存器长度";
            return false;
        }
        raw = (raw >> node.mask_lsb) & bit_mask(width);
        if (node.is_signed) {
            // Sign=Signed 表示位段本身是二补码有符号数，按位段宽度做符号扩展。
            value = sign_extend(raw, width);
        } else if (raw > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
            why = "MaskedIntReg 的无符号 64 位位段超出 int64 表示范围";
            return false;
        } else {
            value = static_cast<std::int64_t>(raw);
        }
        return true;
    }
    if (node.is_signed) {
        value = sign_extend(raw, length_bits(node.length));
        return true;
    }
    if (raw > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
        why = "无符号 64 位寄存器的值超出 int64 表示范围";
        return false;
    }
    value = static_cast<std::int64_t>(raw);
    return true;
}

/**
 * @brief 把整数编码成寄存器字节（不含 MaskedIntReg 的读改写）。
 */
bool encode_integer(const NodeModel& node, std::int64_t value, Bytes& bytes, std::string& why) {
    if (!valid_integer_length(node.length)) {
        why = "整数寄存器长度 " + std::to_string(node.length) + " B 不受支持";
        return false;
    }
    const std::uint64_t bits = length_bits(node.length);
    if (node.is_signed) {
        if (bits < 64) {
            const std::int64_t minimum = -(std::int64_t{1} << (bits - 1));
            const std::int64_t maximum = (std::int64_t{1} << (bits - 1)) - 1;
            if (value < minimum || value > maximum) {
                why = "值 " + std::to_string(value) + " 超出有符号 " + std::to_string(bits) +
                      " 位范围 [" + std::to_string(minimum) + ", " + std::to_string(maximum) + "]";
                return false;
            }
        }
    } else {
        if (value < 0) {
            why = "无符号寄存器不接受负值 " + std::to_string(value);
            return false;
        }
        const std::uint64_t unsigned_value = static_cast<std::uint64_t>(value);
        if (unsigned_value > bit_mask(bits)) {
            why = "值 " + std::to_string(value) + " 超出无符号 " + std::to_string(bits) + " 位范围";
            return false;
        }
    }
    bytes = write_unsigned(static_cast<std::uint64_t>(value) & bit_mask(bits), node.length,
                           node.big_endian);
    return true;
}

bool decode_float(const NodeModel& node, const Bytes& bytes, double& value, std::string& why) {
    if (bytes.size() != node.length) {
        why = "读回长度 " + std::to_string(bytes.size()) + " B 与模型 " +
              std::to_string(node.length) + " B 不一致";
        return false;
    }
    if (node.length == 4) {
        const std::uint32_t bits =
            static_cast<std::uint32_t>(read_unsigned(bytes, node.big_endian));
        float parsed = 0.0F;
        std::memcpy(&parsed, &bits, sizeof(parsed));
        value = static_cast<double>(parsed);
        return true;
    }
    if (node.length == 8) {
        const std::uint64_t bits = read_unsigned(bytes, node.big_endian);
        std::memcpy(&value, &bits, sizeof(value));
        return true;
    }
    why = "FloatReg 长度 " + std::to_string(node.length) + " B 不受支持（只支持 4/8）";
    return false;
}

bool encode_float(const NodeModel& node, double value, Bytes& bytes, std::string& why) {
    if (node.length == 4) {
        // 4 B 寄存器按 float 存储；先转 float 再取位，避免把 double 的 8 B 写进去。
        const float narrowed = static_cast<float>(value);
        std::uint32_t bits = 0;
        std::memcpy(&bits, &narrowed, sizeof(bits));
        bytes = write_unsigned(bits, 4, node.big_endian);
        return true;
    }
    if (node.length == 8) {
        std::uint64_t bits = 0;
        std::memcpy(&bits, &value, sizeof(bits));
        bytes = write_unsigned(bits, 8, node.big_endian);
        return true;
    }
    why = "FloatReg 长度 " + std::to_string(node.length) + " B 不受支持（只支持 4/8）";
    return false;
}

} // namespace

double gain_raw_to_db(const NodeModel& node, std::int64_t raw) {
    return node.gain_slope * (static_cast<double>(raw) - node.gain_offset);
}

std::int64_t gain_db_to_raw(const NodeModel& node, double db) {
    if (!(node.gain_slope > 0.0)) {
        return 0;
    }
    return static_cast<std::int64_t>(std::llround(db / node.gain_slope + node.gain_offset));
}

NodeAccess::NodeAccess(RegisterIo& io, const FeatureModel& model, NodeAccessOptions options)
    : io_(io), model_(model), options_(std::move(options)) {
    if (options_.readback_rounds <= 0) {
        options_.readback_rounds = 1;
    }
    if (options_.readback_rounds > kMaxReadbackRounds) {
        options_.readback_rounds = kMaxReadbackRounds;
    }
    if (options_.readback_interval < std::chrono::milliseconds::zero()) {
        options_.readback_interval = std::chrono::milliseconds::zero();
    }
    if (options_.readback_interval > kMaxReadbackInterval) {
        options_.readback_interval = kMaxReadbackInterval;
    }
    if (options_.readback_timeout < std::chrono::milliseconds::zero()) {
        options_.readback_timeout = std::chrono::milliseconds::zero();
    }
    if (!options_.sleep) {
        options_.sleep = [](std::chrono::milliseconds duration) {
            std::this_thread::sleep_for(duration);
        };
    }
}

const NodeModel* NodeAccess::find(std::string_view name) const {
    return model_.find(name);
}

const NodeModel* NodeAccess::require(std::string_view name) const {
    return model_.find(name);
}

Result<void> NodeAccess::check_readable(const NodeModel& node) const {
    if (!node.readable) {
        return fail_void(ErrorCode::kNotSupported,
                         "节点 " + describe(node) + " 不可读：GenICam AccessMode 为只写（WO）");
    }
    return Result<void>::success();
}

Result<void> NodeAccess::check_writable(const NodeModel& node) const {
    if (!node.writable) {
        return fail_void(ErrorCode::kNotSupported,
                         "节点 " + describe(node) + " 不可写：GenICam AccessMode 为只读（RO）");
    }
    return Result<void>::success();
}

Result<void> NodeAccess::check_address(const NodeModel& node) const {
    if (!node.address_known) {
        return fail_void(ErrorCode::kNotSupported,
                         "节点 " + describe(node) +
                             " 没有可用地址：XML 的地址链（Address/pAddress）无法静态解析");
    }
    if (node.length == 0) {
        return fail_void(ErrorCode::kNotSupported, "节点 " + describe(node) + " 的寄存器长度为 0");
    }
    if (node.address > std::numeric_limits<std::uint64_t>::max() - node.length) {
        return fail_void(ErrorCode::kInvalidArgument,
                         "节点 " + describe(node) + " 的地址 + 长度溢出 64 位");
    }
    return Result<void>::success();
}

Result<std::int64_t> NodeAccess::read_integer_raw(const NodeModel& node) {
    if (node.register_type != RegisterType::kInteger) {
        return fail<std::int64_t>(ErrorCode::kInvalidArgument,
                                  "节点 " + describe(node) + " 不是整数寄存器");
    }
    if (auto readable = check_readable(node); !readable.ok()) {
        return Result<std::int64_t>::failure(readable.error());
    }
    if (auto address = check_address(node); !address.ok()) {
        return Result<std::int64_t>::failure(address.error());
    }
    auto bytes = io_.read(node.address, node.length);
    if (!bytes.ok()) {
        return fail<std::int64_t>(bytes.error().code,
                                  "节点 " + describe(node) + " 读取失败：" + bytes.error().message);
    }
    std::int64_t value = 0;
    std::string why;
    if (!decode_integer(node, bytes.value(), value, why)) {
        return fail<std::int64_t>(ErrorCode::kInvalidArgument,
                                  "节点 " + describe(node) + " 解码失败：" + why);
    }
    return Result<std::int64_t>::success(value);
}

Result<void> NodeAccess::write_integer_raw(const NodeModel& node, std::int64_t value) {
    if (node.register_type != RegisterType::kInteger) {
        return fail_void(ErrorCode::kInvalidArgument, "节点 " + describe(node) + " 不是整数寄存器");
    }
    if (auto writable = check_writable(node); !writable.ok()) {
        return writable;
    }
    if (auto address = check_address(node); !address.ok()) {
        return address;
    }

    std::string why;
    Bytes bytes;
    if (node.masked) {
        // MaskedIntReg 是读改写：先读整寄存器，替换目标位段，其余位保持不变。
        auto current = io_.read(node.address, node.length);
        if (!current.ok()) {
            return fail_void(current.error().code, "节点 " + describe(node) +
                                                       " 读改写前读取失败：" +
                                                       current.error().message);
        }
        if (current.value().size() != node.length) {
            return fail_void(ErrorCode::kInvalidArgument,
                             "节点 " + describe(node) + " 读改写前读回长度不符");
        }
        const std::uint64_t width = static_cast<std::uint64_t>(node.mask_msb) - node.mask_lsb + 1U;
        if (width == 0 || width > length_bits(node.length)) {
            return fail_void(ErrorCode::kInvalidArgument,
                             "节点 " + describe(node) + " 的位段超出寄存器长度");
        }
        if (value < 0 || static_cast<std::uint64_t>(value) > bit_mask(width)) {
            return fail_void(ErrorCode::kInvalidArgument,
                             "节点 " + describe(node) + " 的值 " + std::to_string(value) +
                                 " 超出 " + std::to_string(width) + " 位位段范围");
        }
        const std::uint64_t raw = read_unsigned(current.value(), node.big_endian);
        const std::uint64_t mask = bit_mask(width) << node.mask_lsb;
        const std::uint64_t updated =
            (raw & ~mask) | ((static_cast<std::uint64_t>(value) << node.mask_lsb) & mask);
        bytes = write_unsigned(updated, node.length, node.big_endian);
    } else {
        if (!encode_integer(node, value, bytes, why)) {
            return fail_void(ErrorCode::kInvalidArgument,
                             "节点 " + describe(node) + " 写入值非法：" + why);
        }
    }

    auto written = io_.write(node.address, bytes);
    if (!written.ok()) {
        return fail_void(written.error().code,
                         "节点 " + describe(node) + " 写入失败：" + written.error().message);
    }
    return verify_integer(node, value);
}

Result<double> NodeAccess::read_real_raw(const NodeModel& node) {
    if (node.register_type != RegisterType::kFloat) {
        return fail<double>(ErrorCode::kInvalidArgument,
                            "节点 " + describe(node) + " 不是浮点寄存器");
    }
    if (auto readable = check_readable(node); !readable.ok()) {
        return Result<double>::failure(readable.error());
    }
    if (auto address = check_address(node); !address.ok()) {
        return Result<double>::failure(address.error());
    }
    auto bytes = io_.read(node.address, node.length);
    if (!bytes.ok()) {
        return fail<double>(bytes.error().code,
                            "节点 " + describe(node) + " 读取失败：" + bytes.error().message);
    }
    double value = 0.0;
    std::string why;
    if (!decode_float(node, bytes.value(), value, why)) {
        return fail<double>(ErrorCode::kInvalidArgument,
                            "节点 " + describe(node) + " 解码失败：" + why);
    }
    return Result<double>::success(value);
}

Result<void> NodeAccess::write_real_raw(const NodeModel& node, double value) {
    if (node.register_type != RegisterType::kFloat) {
        return fail_void(ErrorCode::kInvalidArgument, "节点 " + describe(node) + " 不是浮点寄存器");
    }
    if (auto writable = check_writable(node); !writable.ok()) {
        return writable;
    }
    if (auto address = check_address(node); !address.ok()) {
        return address;
    }
    Bytes bytes;
    std::string why;
    if (!encode_float(node, value, bytes, why)) {
        return fail_void(ErrorCode::kInvalidArgument,
                         "节点 " + describe(node) + " 写入值非法：" + why);
    }
    auto written = io_.write(node.address, bytes);
    if (!written.ok()) {
        return fail_void(written.error().code,
                         "节点 " + describe(node) + " 写入失败：" + written.error().message);
    }
    return verify_bytes(node, bytes);
}

Result<std::int64_t> NodeAccess::read_unit_register(const NodeModel& node) {
    if (!node.scale_register_known) {
        return fail<std::int64_t>(ErrorCode::kNotSupported,
                                  "节点 " + describe(node) +
                                      " 需要 FpsUnit 寄存器做帧率换算，但 XML 未给出");
    }
    const std::uint32_t length = node.scale_register_length;
    const bool length_ok = length == 1 || length == 2 || length == 4 || length == 8;
    if (!length_ok) {
        return fail<std::int64_t>(ErrorCode::kNotSupported, "节点 " + describe(node) + " 的 " +
                                                                node.scale_register + " 长度 " +
                                                                std::to_string(length) +
                                                                " B 不支持（只支持 1/2/4/8）");
    }
    auto bytes = io_.read(node.scale_register_address, length);
    if (!bytes.ok()) {
        return fail<std::int64_t>(
            bytes.error().code,
            "节点 " + describe(node) + " 读取 " + node.scale_register + "（FpsUnit，地址 0x" +
                std::to_string(node.scale_register_address) + "）失败：" + bytes.error().message);
    }
    if (bytes.value().size() != length) {
        return fail<std::int64_t>(ErrorCode::kInvalidArgument,
                                  "节点 " + describe(node) + " 的 " + node.scale_register +
                                      " 长度不是 " + std::to_string(length) + " B");
    }
    const std::uint64_t unit = read_unsigned(bytes.value(), false);
    if (unit == 0) {
        return fail<std::int64_t>(ErrorCode::kInvalidArgument, "节点 " + describe(node) + " 的 " +
                                                                   node.scale_register +
                                                                   " 为 0，无法换算帧率");
    }
    return Result<std::int64_t>::success(static_cast<std::int64_t>(unit));
}

Result<std::int64_t> NodeAccess::read_int(std::string_view name) {
    const NodeModel* node = require(name);
    if (node == nullptr) {
        return fail<std::int64_t>(ErrorCode::kInvalidArgument, "未知节点：" + std::string(name));
    }
    if (node->kind != NodeKind::kInteger) {
        return fail<std::int64_t>(ErrorCode::kInvalidArgument,
                                  "节点 " + describe(*node) +
                                      " 不是整数节点（不是 IntReg/Integer），拒绝按 int 读取");
    }
    if (node->has_constant) {
        return Result<std::int64_t>::success(node->constant);
    }
    return read_integer_raw(*node);
}

Result<void> NodeAccess::write_int(std::string_view name, std::int64_t value) {
    const NodeModel* node = require(name);
    if (node == nullptr) {
        return fail_void(ErrorCode::kInvalidArgument, "未知节点：" + std::string(name));
    }
    if (node->kind != NodeKind::kInteger) {
        return fail_void(ErrorCode::kInvalidArgument,
                         "节点 " + describe(*node) +
                             " 不是整数节点（不是 IntReg/Integer），拒绝按 int 写入");
    }
    if (node->has_constant) {
        return fail_void(ErrorCode::kNotSupported, "节点 " + describe(*node) + " 是常量，不可写");
    }
    return write_integer_raw(*node, value);
}

Result<double> NodeAccess::read_float(std::string_view name) {
    const NodeModel* node = require(name);
    if (node == nullptr) {
        return fail<double>(ErrorCode::kInvalidArgument, "未知节点：" + std::string(name));
    }
    if (node->kind != NodeKind::kFloat) {
        return fail<double>(ErrorCode::kInvalidArgument,
                            "节点 " + describe(*node) +
                                " 不是浮点节点（不是 FloatReg/Float），拒绝按 float 读取");
    }
    if (node->has_constant) {
        return Result<double>::success(static_cast<double>(node->constant));
    }
    if (auto readable = check_readable(*node); !readable.ok()) {
        return Result<double>::failure(readable.error());
    }
    if (!node->conversion_error.empty()) {
        return fail<double>(ErrorCode::kNotSupported,
                            "节点 " + describe(*node) + " 的换算不可用：" + node->conversion_error);
    }
    if (node->conversion == NodeConversion::kGainDecibel) {
        if (!node->gain_params_known || !(node->gain_slope > 0.0)) {
            return fail<double>(ErrorCode::kNotSupported,
                                "节点 " + describe(*node) + " 缺少可用的 Gain 斜率/偏移参数");
        }
        auto raw = read_integer_raw(*node);
        if (!raw.ok()) {
            return Result<double>::failure(raw.error());
        }
        return Result<double>::success(gain_raw_to_db(*node, raw.value()));
    }
    if (node->conversion == NodeConversion::kFrameRateHertz) {
        auto raw = read_integer_raw(*node);
        if (!raw.ok()) {
            return Result<double>::failure(raw.error());
        }
        if (node->frame_rate_fixed_scale_known && node->frame_rate_fixed_scale > 0.0) {
            return Result<double>::success(static_cast<double>(raw.value()) /
                                           node->frame_rate_fixed_scale);
        }
        auto unit = read_unit_register(*node);
        if (!unit.ok()) {
            return Result<double>::failure(unit.error());
        }
        return Result<double>::success(static_cast<double>(raw.value()) /
                                       static_cast<double>(unit.value()));
    }
    if (node->register_type == RegisterType::kFloat) {
        return read_real_raw(*node);
    }
    if (node->register_type == RegisterType::kInteger) {
        auto raw = read_integer_raw(*node);
        if (!raw.ok()) {
            return Result<double>::failure(raw.error());
        }
        // ExposureTime 这类 Float-over-IntReg：寄存器就是 µs 整数值。
        return Result<double>::success(static_cast<double>(raw.value()));
    }
    return fail<double>(ErrorCode::kNotSupported,
                        "节点 " + describe(*node) + " 是字符串寄存器，不能按 float 读取");
}

Result<void> NodeAccess::write_float(std::string_view name, double value) {
    const NodeModel* node = require(name);
    if (node == nullptr) {
        return fail_void(ErrorCode::kInvalidArgument, "未知节点：" + std::string(name));
    }
    if (node->kind != NodeKind::kFloat) {
        return fail_void(ErrorCode::kInvalidArgument,
                         "节点 " + describe(*node) +
                             " 不是浮点节点（不是 FloatReg/Float），拒绝按 float 写入");
    }
    if (node->has_constant) {
        return fail_void(ErrorCode::kNotSupported, "节点 " + describe(*node) + " 是常量，不可写");
    }
    if (auto writable = check_writable(*node); !writable.ok()) {
        return writable;
    }
    if (!std::isfinite(value)) {
        return fail_void(ErrorCode::kInvalidArgument,
                         "节点 " + describe(*node) + " 收到非有限浮点值");
    }

    if (!node->conversion_error.empty()) {
        return fail_void(ErrorCode::kNotSupported,
                         "节点 " + describe(*node) + " 的换算不可用：" + node->conversion_error);
    }
    if (node->conversion == NodeConversion::kGainDecibel) {
        if (!node->gain_params_known || !(node->gain_slope > 0.0)) {
            return fail_void(ErrorCode::kNotSupported,
                             "节点 " + describe(*node) + " 缺少可用的 Gain 斜率/偏移参数");
        }
        std::int64_t raw = gain_db_to_raw(*node, value);
        // 钳位范围来自 XML 的 pMin/pMax 寄存器（GainAbsMin/MaxInq_Reg，4 B 无符号小端）。
        std::int64_t lower = 0;
        bool has_lower = false;
        std::int64_t upper = 0;
        bool has_upper = false;
        if (node->min_register_known) {
            auto bytes = io_.read(node->min_register_address, 4);
            if (bytes.ok() && bytes.value().size() == 4) {
                lower = static_cast<std::int64_t>(read_unsigned(bytes.value(), false));
                has_lower = true;
            }
        }
        if (node->max_register_known) {
            auto bytes = io_.read(node->max_register_address, 4);
            if (bytes.ok() && bytes.value().size() == 4) {
                upper = static_cast<std::int64_t>(read_unsigned(bytes.value(), false));
                has_upper = true;
            }
        }
        if (has_lower && has_upper && lower <= upper) {
            raw = std::min(std::max(raw, lower), upper);
        } else if (has_lower) {
            raw = std::max(raw, lower);
        } else if (has_upper) {
            raw = std::min(raw, upper);
        }
        return write_integer_raw(*node, raw);
    }
    if (node->conversion == NodeConversion::kFrameRateHertz) {
        if (value < 0.0) {
            return fail_void(ErrorCode::kInvalidArgument,
                             "节点 " + describe(*node) + " 不接受负帧率 " + std::to_string(value));
        }
        if (node->frame_rate_fixed_scale_known && node->frame_rate_fixed_scale > 0.0) {
            return write_integer_raw(*node, static_cast<std::int64_t>(std::llround(
                                                value * node->frame_rate_fixed_scale)));
        }
        auto unit = read_unit_register(*node);
        if (!unit.ok()) {
            return Result<void>::failure(unit.error());
        }
        const std::int64_t raw =
            static_cast<std::int64_t>(std::llround(value * static_cast<double>(unit.value())));
        return write_integer_raw(*node, raw);
    }
    if (node->register_type == RegisterType::kFloat) {
        return write_real_raw(*node, value);
    }
    if (node->register_type == RegisterType::kInteger) {
        // ExposureTime 这类 Float-over-IntReg：按数值四舍五入后写整数寄存器。
        return write_integer_raw(*node, static_cast<std::int64_t>(std::llround(value)));
    }
    return fail_void(ErrorCode::kNotSupported,
                     "节点 " + describe(*node) + " 是字符串寄存器，不能按 float 写入");
}

Result<std::int64_t> NodeAccess::read_enum(std::string_view name) {
    const NodeModel* node = require(name);
    if (node == nullptr) {
        return fail<std::int64_t>(ErrorCode::kInvalidArgument, "未知节点：" + std::string(name));
    }
    if (node->kind != NodeKind::kEnumeration) {
        return fail<std::int64_t>(ErrorCode::kInvalidArgument,
                                  "节点 " + describe(*node) + " 不是枚举节点，拒绝按 enum 读取");
    }
    if (node->has_constant) {
        return Result<std::int64_t>::success(node->constant);
    }
    return read_integer_raw(*node);
}

Result<std::string> NodeAccess::read_enum_name(std::string_view name) {
    auto value = read_enum(name);
    if (!value.ok()) {
        return Result<std::string>::failure(value.error());
    }
    const NodeModel* node = require(name);
    const EnumEntry* entry = node != nullptr ? node->find_enum(value.value()) : nullptr;
    if (entry == nullptr) {
        return fail<std::string>(ErrorCode::kInvalidArgument,
                                 "节点 " + describe(*node) + " 的寄存器值 " +
                                     std::to_string(value.value()) + " 不在 XML 枚举表里");
    }
    return Result<std::string>::success(entry->name);
}

Result<void> NodeAccess::write_enum(std::string_view name, std::string_view entry_name) {
    const NodeModel* node = require(name);
    if (node == nullptr) {
        return fail_void(ErrorCode::kInvalidArgument, "未知节点：" + std::string(name));
    }
    if (node->kind != NodeKind::kEnumeration) {
        return fail_void(ErrorCode::kInvalidArgument,
                         "节点 " + describe(*node) + " 不是枚举节点，拒绝按 enum 写入");
    }
    const EnumEntry* entry = node->find_enum(entry_name);
    if (entry == nullptr) {
        return fail_void(ErrorCode::kInvalidArgument, "节点 " + describe(*node) + " 没有枚举项 '" +
                                                          std::string(entry_name) + "'");
    }
    return write_enum_value(name, entry->value);
}

Result<void> NodeAccess::write_enum_value(std::string_view name, std::int64_t value) {
    const NodeModel* node = require(name);
    if (node == nullptr) {
        return fail_void(ErrorCode::kInvalidArgument, "未知节点：" + std::string(name));
    }
    if (node->kind != NodeKind::kEnumeration) {
        return fail_void(ErrorCode::kInvalidArgument,
                         "节点 " + describe(*node) + " 不是枚举节点，拒绝按 enum 写入");
    }
    if (node->find_enum(value) == nullptr) {
        return fail_void(ErrorCode::kInvalidArgument, "节点 " + describe(*node) + " 没有值 " +
                                                          std::to_string(value) + " 对应的枚举项");
    }
    return write_integer_raw(*node, value);
}

Result<bool> NodeAccess::read_bool(std::string_view name) {
    const NodeModel* node = require(name);
    if (node == nullptr) {
        return fail<bool>(ErrorCode::kInvalidArgument, "未知节点：" + std::string(name));
    }
    if (node->kind != NodeKind::kBoolean) {
        return fail<bool>(ErrorCode::kInvalidArgument,
                          "节点 " + describe(*node) + " 不是布尔节点，拒绝按 bool 读取");
    }
    if (node->has_constant) {
        return Result<bool>::success(node->constant != 0);
    }
    auto raw = read_integer_raw(*node);
    if (!raw.ok()) {
        return Result<bool>::failure(raw.error());
    }
    return Result<bool>::success(raw.value() != 0);
}

Result<void> NodeAccess::write_bool(std::string_view name, bool value) {
    const NodeModel* node = require(name);
    if (node == nullptr) {
        return fail_void(ErrorCode::kInvalidArgument, "未知节点：" + std::string(name));
    }
    if (node->kind != NodeKind::kBoolean) {
        return fail_void(ErrorCode::kInvalidArgument,
                         "节点 " + describe(*node) + " 不是布尔节点，拒绝按 bool 写入");
    }
    return write_integer_raw(*node, value ? 1 : 0);
}

Result<std::string> NodeAccess::read_string(std::string_view name) {
    const NodeModel* node = require(name);
    if (node == nullptr) {
        return fail<std::string>(ErrorCode::kInvalidArgument, "未知节点：" + std::string(name));
    }
    if (node->kind != NodeKind::kString) {
        return fail<std::string>(ErrorCode::kInvalidArgument,
                                 "节点 " + describe(*node) + " 不是字符串节点，拒绝按 string 读取");
    }
    if (auto readable = check_readable(*node); !readable.ok()) {
        return Result<std::string>::failure(readable.error());
    }
    if (auto address = check_address(*node); !address.ok()) {
        return Result<std::string>::failure(address.error());
    }
    auto bytes = io_.read(node->address, node->length);
    if (!bytes.ok()) {
        return fail<std::string>(bytes.error().code,
                                 "节点 " + describe(*node) + " 读取失败：" + bytes.error().message);
    }
    if (bytes.value().size() != node->length) {
        return fail<std::string>(ErrorCode::kInvalidArgument,
                                 "节点 " + describe(*node) + " 读回长度 " +
                                     std::to_string(bytes.value().size()) + " B 与模型 " +
                                     std::to_string(node->length) + " B 不一致");
    }
    std::string text(reinterpret_cast<const char*>(bytes.value().data()), bytes.value().size());
    const std::size_t terminator = text.find('\0');
    if (terminator != std::string::npos) {
        text.resize(terminator);
    }
    while (!text.empty() && (text.back() == ' ' || text.back() == '\t')) {
        text.pop_back();
    }
    return Result<std::string>::success(std::move(text));
}

Result<void> NodeAccess::write_string(std::string_view name, std::string_view value) {
    const NodeModel* node = require(name);
    if (node == nullptr) {
        return fail_void(ErrorCode::kInvalidArgument, "未知节点：" + std::string(name));
    }
    if (node->kind != NodeKind::kString) {
        return fail_void(ErrorCode::kInvalidArgument,
                         "节点 " + describe(*node) + " 不是字符串节点，拒绝按 string 写入");
    }
    if (auto writable = check_writable(*node); !writable.ok()) {
        return writable;
    }
    if (auto address = check_address(*node); !address.ok()) {
        return address;
    }
    if (value.size() > node->length) {
        return fail_void(ErrorCode::kInvalidArgument, "节点 " + describe(*node) + " 的字符串长度 " +
                                                          std::to_string(value.size()) +
                                                          " B 超过寄存器 " +
                                                          std::to_string(node->length) + " B");
    }
    Bytes bytes(node->length, 0);
    std::memcpy(bytes.data(), value.data(), value.size());
    auto written = io_.write(node->address, bytes);
    if (!written.ok()) {
        return fail_void(written.error().code,
                         "节点 " + describe(*node) + " 写入失败：" + written.error().message);
    }
    return verify_bytes(*node, bytes);
}

Result<void> NodeAccess::execute(std::string_view name) {
    const NodeModel* node = require(name);
    if (node == nullptr) {
        return fail_void(ErrorCode::kInvalidArgument, "未知节点：" + std::string(name));
    }
    if (node->kind != NodeKind::kCommand) {
        return fail_void(ErrorCode::kInvalidArgument,
                         "节点 " + describe(*node) + " 不是命令节点，拒绝 execute");
    }
    if (auto writable = check_writable(*node); !writable.ok()) {
        return writable;
    }
    if (auto address = check_address(*node); !address.ok()) {
        return address;
    }
    Bytes bytes;
    std::string why;
    if (!encode_integer(*node, node->command_value, bytes, why)) {
        return fail_void(ErrorCode::kInvalidArgument,
                         "节点 " + describe(*node) + " 的 CommandValue 非法：" + why);
    }
    // 命令寄存器通常自清零，读回没有意义，这里只确认写入完成。
    auto written = io_.write(node->address, bytes);
    if (!written.ok()) {
        return fail_void(written.error().code,
                         "节点 " + describe(*node) + " 执行失败：" + written.error().message);
    }
    return Result<void>::success();
}

Result<void> NodeAccess::verify_integer(const NodeModel& node, std::int64_t expected) {
    const auto start = std::chrono::steady_clock::now();
    std::string last = "尚未读回";
    for (int round = 0; round < options_.readback_rounds; ++round) {
        auto bytes = io_.read(node.address, node.length);
        if (!bytes.ok()) {
            last = "读取失败：" + bytes.error().message;
        } else if (bytes.value().size() != node.length) {
            last = "读回长度 " + std::to_string(bytes.value().size()) + " B 不符";
        } else {
            std::int64_t current = 0;
            std::string why;
            if (decode_integer(node, bytes.value(), current, why)) {
                if (current == expected) {
                    return Result<void>::success();
                }
                last = "读回 " + std::to_string(current);
            } else {
                last = "解码失败：" + why;
            }
        }
        if (round + 1 >= options_.readback_rounds) {
            break;
        }
        if (std::chrono::steady_clock::now() - start >= options_.readback_timeout) {
            break;
        }
        options_.sleep(options_.readback_interval);
    }
    return fail_void(ErrorCode::kTimeout,
                     "节点 " + describe(node) + " 写入后读回校验失败：期望 " +
                         std::to_string(expected) + "，最后一次" + last + "（" +
                         std::to_string(options_.readback_rounds) + " 轮 / " +
                         std::to_string(options_.readback_timeout.count()) + " ms 内未生效）");
}

Result<void> NodeAccess::verify_bytes(const NodeModel& node, const Bytes& expected) {
    const auto start = std::chrono::steady_clock::now();
    std::string last = "尚未读回";
    for (int round = 0; round < options_.readback_rounds; ++round) {
        auto bytes = io_.read(node.address, node.length);
        if (!bytes.ok()) {
            last = "读取失败：" + bytes.error().message;
        } else if (bytes.value() == expected) {
            return Result<void>::success();
        } else {
            last = "读回字节与写入不一致（" + std::to_string(bytes.value().size()) + " B）";
        }
        if (round + 1 >= options_.readback_rounds) {
            break;
        }
        if (std::chrono::steady_clock::now() - start >= options_.readback_timeout) {
            break;
        }
        options_.sleep(options_.readback_interval);
    }
    return fail_void(ErrorCode::kTimeout,
                     "节点 " + describe(node) + " 写入后读回校验失败：" + last + "（" +
                         std::to_string(options_.readback_rounds) + " 轮 / " +
                         std::to_string(options_.readback_timeout.count()) + " ms 内未生效）");
}

} // namespace diesel::platform::driver::hikvision::u3v
