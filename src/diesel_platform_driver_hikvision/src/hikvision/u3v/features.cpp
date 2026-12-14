#include "hikvision/u3v/features.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "diesel/platform/result/error.hpp"

namespace diesel::platform::driver::hikvision::u3v {

const EnumEntry* NodeModel::find_enum(std::string_view entry_name) const {
    for (const auto& entry : enum_entries) {
        if (entry.name == entry_name) {
            return &entry;
        }
    }
    return nullptr;
}

const EnumEntry* NodeModel::find_enum(std::int64_t value) const {
    for (const auto& entry : enum_entries) {
        if (entry.value == value) {
            return &entry;
        }
    }
    return nullptr;
}

const NodeModel* FeatureModel::find(std::string_view node_name) const {
    for (const auto& node : nodes) {
        if (node.name == node_name) {
            return &node;
        }
    }
    return nullptr;
}

namespace {

using Bytes = std::vector<std::uint8_t>;

// 指针链最坏情况：Float → Converter → Int SwissKnife → IntReg → Integer 地址，
// 实测不超过 6 层；32 层足够，同时挡住损坏 XML 的递归环。
constexpr std::size_t kMaxResolveDepth = 32;
// 告警上限：真机 XML 有少量无法静态解析的节点，64 条足够诊断，避免 1 MB XML 刷屏。
constexpr std::size_t kMaxWarnings = 64;
// GenICam 寄存器缺省长度：普通寄存器 4 B（U3V 设备常见），字符串 64 B（DeviceUserID 规格）。
constexpr std::uint32_t kDefaultRegisterLength = 4;
constexpr std::uint32_t kDefaultStringLength = 64;

bool is_space(char value) {
    return value == ' ' || value == '\t' || value == '\r' || value == '\n';
}

std::string_view trim_view(std::string_view value) {
    while (!value.empty() && is_space(value.front())) {
        value.remove_prefix(1);
    }
    while (!value.empty() && is_space(value.back())) {
        value.remove_suffix(1);
    }
    return value;
}

bool parse_u64(std::string_view text, std::uint64_t& out) {
    text = trim_view(text);
    if (text.empty()) {
        return false;
    }
    int base = 10;
    if (text.size() > 2 && text[0] == '0' && (text[1] == 'x' || text[1] == 'X')) {
        base = 16;
        text.remove_prefix(2);
    }
    if (text.empty()) {
        return false;
    }
    std::uint64_t value = 0;
    for (const char character : text) {
        int digit = -1;
        if (character >= '0' && character <= '9') {
            digit = character - '0';
        } else if (base == 16 && character >= 'a' && character <= 'f') {
            digit = character - 'a' + 10;
        } else if (base == 16 && character >= 'A' && character <= 'F') {
            digit = character - 'A' + 10;
        }
        if (digit < 0 || digit >= base) {
            return false;
        }
        if (value >
            (std::numeric_limits<std::uint64_t>::max() - static_cast<std::uint64_t>(digit)) /
                static_cast<std::uint64_t>(base)) {
            return false;
        }
        value = value * static_cast<std::uint64_t>(base) + static_cast<std::uint64_t>(digit);
    }
    out = value;
    return true;
}

bool parse_i64(std::string_view text, std::int64_t& out) {
    text = trim_view(text);
    bool negative = false;
    if (!text.empty() && (text.front() == '+' || text.front() == '-')) {
        negative = text.front() == '-';
        text.remove_prefix(1);
    }
    std::uint64_t magnitude = 0;
    if (!parse_u64(text, magnitude)) {
        return false;
    }
    if (negative) {
        const std::uint64_t limit =
            static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()) + 1U;
        if (magnitude > limit) {
            return false;
        }
        if (magnitude == limit) {
            out = std::numeric_limits<std::int64_t>::min();
        } else {
            out = -static_cast<std::int64_t>(magnitude);
        }
    } else {
        if (magnitude > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
            return false;
        }
        out = static_cast<std::int64_t>(magnitude);
    }
    return true;
}

bool parse_double(std::string_view text, double& out) {
    text = trim_view(text);
    if (text.empty()) {
        return false;
    }
    const std::string copy(text);
    char* end = nullptr;
    const double parsed = std::strtod(copy.c_str(), &end);
    if (end == nullptr || *end != '\0') {
        return false;
    }
    out = parsed;
    return true;
}

/// @brief 去掉公式里的全部空白，便于按固定形态匹配。
std::string strip_spaces(std::string_view text) {
    std::string out;
    out.reserve(text.size());
    for (const char character : text) {
        if (!std::isspace(static_cast<unsigned char>(character))) {
            out.push_back(character);
        }
    }
    return out;
}

/// @brief 从 @p position 起解析一个浮点字面量，返回结束位置。
bool parse_double_at(std::string_view text, std::size_t position, double& out, std::size_t& end) {
    if (position >= text.size()) {
        return false;
    }
    const std::string copy(text.substr(position));
    char* parsed_end = nullptr;
    const double parsed = std::strtod(copy.c_str(), &parsed_end);
    if (parsed_end == nullptr || parsed_end == copy.c_str()) {
        return false;
    }
    end = position + static_cast<std::size_t>(parsed_end - copy.c_str());
    out = parsed;
    return true;
}

/**
 * @brief 解析 GenICam Converter 的 Gain 公式，得到斜率。
 *
 * 设备实测形态（Hikrobot GainAbsVal_Float）：
 * - `FormulaTo   = FROM / 0.0359 + OFFSET`
 * - `FormulaFrom = (0.0359 * (TO - OFFSET))`
 * 两条公式的斜率必须一致，否则返回 false；OFFSET 必须由 pVariable 绑定到常量。
 */
bool parse_gain_formula(std::string_view formula_to, std::string_view formula_from,
                        std::string_view offset_alias, double& slope) {
    const std::string to = strip_spaces(formula_to);
    const std::string from = strip_spaces(formula_from);
    const std::string prefix = "FROM/";
    if (to.compare(0, prefix.size(), prefix) != 0) {
        return false;
    }
    double slope_to = 0.0;
    std::size_t end = 0;
    if (!parse_double_at(to, prefix.size(), slope_to, end)) {
        return false;
    }
    const std::string rest = to.substr(end);
    if (offset_alias.empty()) {
        if (!rest.empty()) {
            return false;
        }
    } else if (rest != "+" + std::string(offset_alias)) {
        return false;
    }
    std::string body = from;
    if (body.size() >= 2 && body.front() == '(' && body.back() == ')') {
        body = body.substr(1, body.size() - 2);
    }
    const std::size_t star = body.find('*');
    if (star == std::string::npos) {
        return false;
    }
    double slope_from = 0.0;
    std::size_t factor_end = 0;
    if (!parse_double_at(body, 0, slope_from, factor_end) || factor_end != star) {
        return false;
    }
    std::string right = body.substr(star + 1);
    if (right.size() >= 2 && right.front() == '(' && right.back() == ')') {
        right = right.substr(1, right.size() - 2);
    }
    const std::string expected = offset_alias.empty() ? "TO" : "TO-" + std::string(offset_alias);
    if (right != expected) {
        return false;
    }
    if (!(slope_to > 0.0) || !(slope_from > 0.0)) {
        return false;
    }
    const double tolerance = 1e-9 * std::max(std::fabs(slope_to), std::fabs(slope_from));
    if (std::fabs(slope_to - slope_from) > tolerance) {
        return false;
    }
    slope = slope_from;
    return true;
}

/// @brief 匹配 `FormulaTo=FROM*VAR` 且 `FormulaFrom=TO/VAR` 的帧率形态。
bool matches_frame_rate_variable(std::string_view formula_to, std::string_view formula_from,
                                 std::string_view variable) {
    const std::string to = strip_spaces(formula_to);
    const std::string from = strip_spaces(formula_from);
    const std::string name(variable);
    return to == "FROM*" + name && from == "TO/" + name;
}

/**
 * @brief 解析没有 pVariable 的固定比例帧率公式，如 `FROM * 1000` / `TO / 1000`。
 *
 * 审计 P1-3 指出不同机型可能用固定分母而不是 FpsUnit 寄存器；这里把比例
 * 提取出来，避免退化成“直接把浮点值写进换算寄存器”。
 */
bool parse_fixed_frame_rate_formula(std::string_view formula_to, std::string_view formula_from,
                                    double& scale) {
    const std::string to = strip_spaces(formula_to);
    const std::string from = strip_spaces(formula_from);
    const std::string prefix = "FROM*";
    if (to.compare(0, prefix.size(), prefix) != 0 || from.compare(0, 3, "TO/") != 0) {
        return false;
    }
    double scale_to = 0.0;
    double scale_from = 0.0;
    std::size_t to_end = 0;
    std::size_t from_end = 0;
    if (!parse_double_at(to, prefix.size(), scale_to, to_end) || to_end != to.size() ||
        !parse_double_at(from, 3, scale_from, from_end) || from_end != from.size()) {
        return false;
    }
    if (!(scale_to > 0.0) || !(scale_from > 0.0)) {
        return false;
    }
    const double tolerance = 1e-9 * std::max(std::fabs(scale_to), std::fabs(scale_from));
    if (std::fabs(scale_to - scale_from) > tolerance) {
        return false;
    }
    scale = scale_from;
    return true;
}

/// 节点名在 Name 属性上（不是子元素），告警里统一用它，避免出现空名字。
std::string element_name(const XmlElement& element) {
    const std::string* name = element.attribute("Name");
    return name != nullptr && !name->empty() ? *name : std::string("<unnamed>");
}

bool is_register_tag(std::string_view tag) {
    return tag == "Register" || tag == "IntReg" || tag == "FloatReg" || tag == "StringReg" ||
           tag == "MaskedIntReg" || tag == "StructReg";
}

bool is_feature_tag(std::string_view tag) {
    return tag == "Integer" || tag == "Float" || tag == "Boolean" || tag == "Enumeration" ||
           tag == "String" || tag == "Command";
}

bool is_converter_tag(std::string_view tag) {
    return tag == "Converter" || tag == "IntConverter" || tag == "SwissKnife" ||
           tag == "IntSwissKnife";
}

bool is_indexed_tag(std::string_view tag) {
    return is_register_tag(tag) || is_feature_tag(tag) || is_converter_tag(tag);
}

/// 访问权限，按位组合；GenICam 的 AccessMode 是 RO/WO/RW。
enum Access {
    kRead = 1,
    kWrite = 2,
    kReadWrite = 3,
};

Access parse_access(std::string_view text, Access fallback) {
    text = trim_view(text);
    if (text == "RO") {
        return kRead;
    }
    if (text == "WO") {
        return kWrite;
    }
    if (text == "RW") {
        return kReadWrite;
    }
    return fallback;
}

/// GenICam 里两种写法都常见：寄存器用 AccessMode，Hikrobot 的 feature 常用 ImposedAccessMode。
std::string access_text(const XmlElement& element) {
    std::string text = element.child_text("AccessMode");
    if (text.empty()) {
        text = element.child_text("ImposedAccessMode");
    }
    return text;
}

struct RegisterInfo {
    bool resolved = false; ///< 至少找到了叶节点（寄存器或常量）。
    bool constant = false; ///< 叶节点是常量（<Value>），没有寄存器。
    std::int64_t constant_value = 0;
    bool address_known = false;
    std::uint64_t address = 0;
    RegisterType type = RegisterType::kInteger;
    std::uint32_t length = kDefaultRegisterLength;
    bool is_signed = false;
    bool big_endian = false;
    bool masked = false;
    std::uint8_t mask_lsb = 0;
    std::uint8_t mask_msb = 31;
    Access access = kReadWrite;
    std::string terminal;

    bool has_min_register = false;
    std::uint64_t min_register_address = 0;
    std::string min_register;
    bool has_max_register = false;
    std::uint64_t max_register_address = 0;
    std::string max_register;
};

struct AddressPart {
    bool known = false;
    std::uint64_t value = 0;
    std::string reason;
};

// XML 公式来自设备，属于不可信输入：INT64_MIN / -1 与有符号加/减/乘溢出在 C++ 里都是
// 未定义行为（UBSan 能直接抓到）。这里统一按二补码 64 位回绕求值——内部全程用 uint64
// 运算，再用 memcpy 按位解释回 int64，与 GenICam 参考实现里 C 整数运算的实际结果一致，
// 同时保证畸形公式不会变成进程级 UB。
std::uint64_t bits_from_int64(std::int64_t value) {
    std::uint64_t bits = 0;
    static_assert(sizeof(bits) == sizeof(value), "int64 与 uint64 必须同宽");
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

std::int64_t int64_from_bits(std::uint64_t bits) {
    std::int64_t value = 0;
    static_assert(sizeof(bits) == sizeof(value), "int64 与 uint64 必须同宽");
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

std::int64_t wrap_add(std::int64_t lhs, std::int64_t rhs) {
    return int64_from_bits(bits_from_int64(lhs) + bits_from_int64(rhs));
}

std::int64_t wrap_sub(std::int64_t lhs, std::int64_t rhs) {
    return int64_from_bits(bits_from_int64(lhs) - bits_from_int64(rhs));
}

std::int64_t wrap_mul(std::int64_t lhs, std::int64_t rhs) {
    return int64_from_bits(bits_from_int64(lhs) * bits_from_int64(rhs));
}

std::int64_t wrap_neg(std::int64_t value) {
    return int64_from_bits(std::uint64_t{0} - bits_from_int64(value));
}

// 算术右移的显式实现：C++20 之前负数右移是实现定义行为，这里按二补码符号扩展固定下来。
std::int64_t shift_right_arithmetic(std::int64_t value, unsigned amount) {
    if (amount == 0) {
        return value;
    }
    const std::uint64_t bits = bits_from_int64(value);
    if (value >= 0) {
        return int64_from_bits(bits >> amount);
    }
    const std::uint64_t sign_fill = ~std::uint64_t{0} << (64U - amount);
    return int64_from_bits((bits >> amount) | sign_fill);
}

/**
 * @brief 整数表达式求值器（仅地址计算所需）。
 *
 * 支持：十进制/0x 字面量、变量、括号、一元 + - ~、* / %、+ -、<< >>、&、^、|。
 * 不支持浮点与函数调用：GenICam 的 pAddress 公式（如 `INDEX * 4`）只用这些。
 */
class IntExpression {
  public:
    IntExpression(std::string_view expression, const std::map<std::string, std::int64_t>& variables)
        : expression_(expression), variables_(variables) {
    }

    bool evaluate(std::int64_t& result, std::string& error) {
        skip_space();
        if (!parse_or(result)) {
            error = error_;
            return false;
        }
        skip_space();
        if (position_ != expression_.size()) {
            error = "公式尾部有多余字符：" + std::string(expression_.substr(position_));
            return false;
        }
        return true;
    }

  private:
    void skip_space() {
        while (position_ < expression_.size() && is_space(expression_[position_])) {
            ++position_;
        }
    }

    bool match(std::string_view token) {
        if (expression_.substr(position_, token.size()) == token) {
            position_ += token.size();
            return true;
        }
        return false;
    }

    bool fail(std::string message) {
        if (error_.empty()) {
            error_ = std::move(message);
        }
        return false;
    }

    bool parse_or(std::int64_t& value) {
        if (!parse_xor(value)) {
            return false;
        }
        for (;;) {
            skip_space();
            if (!match("|")) {
                return true;
            }
            std::int64_t rhs = 0;
            if (!parse_xor(rhs)) {
                return false;
            }
            value = value | rhs;
        }
    }

    bool parse_xor(std::int64_t& value) {
        if (!parse_and(value)) {
            return false;
        }
        for (;;) {
            skip_space();
            if (!match("^")) {
                return true;
            }
            std::int64_t rhs = 0;
            if (!parse_and(rhs)) {
                return false;
            }
            value = value ^ rhs;
        }
    }

    bool parse_and(std::int64_t& value) {
        if (!parse_shift(value)) {
            return false;
        }
        for (;;) {
            skip_space();
            if (!match("&")) {
                return true;
            }
            std::int64_t rhs = 0;
            if (!parse_shift(rhs)) {
                return false;
            }
            value = value & rhs;
        }
    }

    bool parse_shift(std::int64_t& value) {
        if (!parse_add(value)) {
            return false;
        }
        for (;;) {
            skip_space();
            if (match("<<")) {
                std::int64_t rhs = 0;
                if (!parse_add(rhs)) {
                    return false;
                }
                if (rhs < 0 || rhs > 63) {
                    return fail("位移量超出 0..63");
                }
                value = static_cast<std::int64_t>(static_cast<std::uint64_t>(value)
                                                  << static_cast<unsigned>(rhs));
            } else if (match(">>")) {
                std::int64_t rhs = 0;
                if (!parse_add(rhs)) {
                    return false;
                }
                if (rhs < 0 || rhs > 63) {
                    return fail("位移量超出 0..63");
                }
                value = shift_right_arithmetic(value, static_cast<unsigned>(rhs));
            } else {
                return true;
            }
        }
    }

    bool parse_add(std::int64_t& value) {
        if (!parse_mul(value)) {
            return false;
        }
        for (;;) {
            skip_space();
            if (match("+")) {
                std::int64_t rhs = 0;
                if (!parse_mul(rhs)) {
                    return false;
                }
                value = wrap_add(value, rhs);
            } else if (match("-")) {
                std::int64_t rhs = 0;
                if (!parse_mul(rhs)) {
                    return false;
                }
                value = wrap_sub(value, rhs);
            } else {
                return true;
            }
        }
    }

    bool parse_mul(std::int64_t& value) {
        if (!parse_unary(value)) {
            return false;
        }
        for (;;) {
            skip_space();
            if (match("*")) {
                std::int64_t rhs = 0;
                if (!parse_unary(rhs)) {
                    return false;
                }
                value = wrap_mul(value, rhs);
            } else if (match("/")) {
                std::int64_t rhs = 0;
                if (!parse_unary(rhs)) {
                    return false;
                }
                if (rhs == 0) {
                    return fail("公式除以 0");
                }
                if (value == std::numeric_limits<std::int64_t>::min() && rhs == -1) {
                    // INT64_MIN / -1 数学上溢出，按二补码回绕为 INT64_MIN。
                    value = std::numeric_limits<std::int64_t>::min();
                } else {
                    value /= rhs;
                }
            } else if (match("%")) {
                std::int64_t rhs = 0;
                if (!parse_unary(rhs)) {
                    return false;
                }
                if (rhs == 0) {
                    return fail("公式取模 0");
                }
                if (value == std::numeric_limits<std::int64_t>::min() && rhs == -1) {
                    // INT64_MIN % -1 同样溢出，数学结果为 0。
                    value = 0;
                } else {
                    value %= rhs;
                }
            } else {
                return true;
            }
        }
    }

    bool parse_unary(std::int64_t& value) {
        skip_space();
        if (match("+")) {
            return parse_unary(value);
        }
        if (match("-")) {
            if (!parse_unary(value)) {
                return false;
            }
            value = wrap_neg(value);
            return true;
        }
        if (match("~")) {
            if (!parse_unary(value)) {
                return false;
            }
            value = ~value;
            return true;
        }
        return parse_primary(value);
    }

    bool parse_primary(std::int64_t& value) {
        skip_space();
        if (position_ >= expression_.size()) {
            return fail("公式意外结束");
        }
        if (match("(")) {
            if (!parse_or(value)) {
                return false;
            }
            skip_space();
            if (!match(")")) {
                return fail("公式缺少右括号");
            }
            return true;
        }
        const char first = expression_[position_];
        if (first >= '0' && first <= '9') {
            const std::size_t begin = position_;
            if (first == '0' && position_ + 1 < expression_.size() &&
                (expression_[position_ + 1] == 'x' || expression_[position_ + 1] == 'X')) {
                position_ += 2;
                while (position_ < expression_.size() &&
                       std::isxdigit(static_cast<unsigned char>(expression_[position_])) != 0) {
                    ++position_;
                }
            } else {
                while (position_ < expression_.size() && expression_[position_] >= '0' &&
                       expression_[position_] <= '9') {
                    ++position_;
                }
            }
            std::uint64_t parsed = 0;
            if (!parse_u64(expression_.substr(begin, position_ - begin), parsed) ||
                parsed > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
                return fail("公式里的整数字面量非法");
            }
            value = static_cast<std::int64_t>(parsed);
            return true;
        }
        if ((first >= 'A' && first <= 'Z') || (first >= 'a' && first <= 'z') || first == '_') {
            const std::size_t begin = position_;
            while (position_ < expression_.size()) {
                const char character = expression_[position_];
                if ((character >= 'A' && character <= 'Z') ||
                    (character >= 'a' && character <= 'z') ||
                    (character >= '0' && character <= '9') || character == '_') {
                    ++position_;
                } else {
                    break;
                }
            }
            const std::string variable(expression_.substr(begin, position_ - begin));
            const auto found = variables_.find(variable);
            if (found == variables_.end()) {
                return fail("公式引用了未知变量 " + variable);
            }
            value = found->second;
            return true;
        }
        return fail(std::string("公式里出现非法字符 '") + first + "'");
    }

    std::string_view expression_;
    const std::map<std::string, std::int64_t>& variables_;
    std::size_t position_ = 0;
    std::string error_;
};

/// @brief 由一份 XML 构建节点模型；解析状态集中在这里，便于统一告警与去重。
class ModelBuilder {
  public:
    explicit ModelBuilder(const XmlElement& root) : root_(root) {
        index_children(root_);
    }

    Result<FeatureModel> build() {
        FeatureModel model;
        if (const std::string* model_name = root_.attribute("ModelName")) {
            model.device_model = *model_name;
        }
        if (model.device_model.empty()) {
            model.device_model = root_.child_text("DeviceModelName");
        }
        for (const XmlElement* element : ordered_) {
            const std::string* name_attribute = element->attribute("Name");
            if (name_attribute == nullptr || name_attribute->empty()) {
                add_warning("节点 <" + element->name + "> 缺少 Name 属性，已跳过");
                continue;
            }
            const auto inserted = index_by_name_.find(*name_attribute);
            if (inserted == index_by_name_.end() || inserted->second != element) {
                continue; // 重名时只建模第一次出现的节点
            }
            NodeModel node;
            if (!build_node(*element, node)) {
                continue;
            }
            model.nodes.push_back(std::move(node));
        }

        // 先接管已收集的告警，再追加溢出汇总：反过来会把汇总覆盖掉（审计 P1-4）。
        model.warnings = std::move(warnings_);
        if (warning_overflow_ > 0) {
            model.warnings.push_back("另有 " + std::to_string(warning_overflow_) +
                                     " 条解析告警未显示");
        }
        if (model.nodes.empty()) {
            return Result<FeatureModel>::failure(make_error(
                ErrorCode::kInvalidArgument, "XML 中没有可识别的 GenICam 节点，拒绝建立空模型"));
        }
        return Result<FeatureModel>::success(std::move(model));
    }

  private:
    void add_warning(std::string message) {
        if (warnings_.size() < kMaxWarnings) {
            warnings_.push_back(std::move(message));
        } else {
            ++warning_overflow_;
        }
    }

    /// 只索引节点标签；EnumEntry/pVariable 等子元素不进入名字表。
    void index_children(const XmlElement& element) {
        for (const auto& child : element.children) {
            if (is_indexed_tag(child.name)) {
                const std::string* name = child.attribute("Name");
                if (name != nullptr && !name->empty()) {
                    const auto inserted = index_by_name_.emplace(*name, &child);
                    if (!inserted.second) {
                        add_warning("节点名重复：" + *name + "，只保留第一次出现的定义");
                    } else {
                        ordered_.push_back(&child);
                    }
                }
            } else {
                // SubDevice 之类容器：节点可能嵌在下面，继续向下索引（限深）。
                index_children(child);
            }
        }
    }

    const XmlElement* find_node(std::string_view node_name) const {
        const auto found = index_by_name_.find(std::string(trim_view(node_name)));
        return found == index_by_name_.end() ? nullptr : found->second;
    }

    bool push_visit(const XmlElement* element) {
        if (std::find(stack_.begin(), stack_.end(), element) != stack_.end()) {
            return false;
        }
        stack_.push_back(element);
        return true;
    }

    void pop_visit() {
        if (!stack_.empty()) {
            stack_.pop_back();
        }
    }

    /**
     * @brief 解析 `pAddress` 的一段：常量 Integer、或 IntSwissKnife 整数公式。
     */
    AddressPart resolve_address_part(const XmlElement* element, std::size_t depth) {
        AddressPart part;
        if (element == nullptr) {
            part.reason = "pAddress 指向不存在的节点";
            return part;
        }
        if (depth > kMaxResolveDepth) {
            part.reason = "地址公式嵌套过深";
            return part;
        }
        if (!push_visit(element)) {
            part.reason = "地址公式存在循环引用";
            return part;
        }

        if (element->name == "Integer" || element->name == "Boolean" ||
            element->name == "Enumeration") {
            std::string value_text = element->child_text("Value");
            if (!value_text.empty()) {
                std::uint64_t parsed = 0;
                if (parse_u64(value_text, parsed)) {
                    part.known = true;
                    part.value = parsed;
                } else {
                    part.reason = "常量 Value 无法解析为整数";
                }
            } else {
                const std::string target = element->child_text("pValue");
                if (!target.empty()) {
                    part = resolve_address_part(find_node(target), depth + 1);
                } else {
                    part.reason = "地址分量既没有 Value 也没有 pValue";
                }
            }
        } else if (element->name == "IntSwissKnife" || element->name == "SwissKnife") {
            std::int64_t result = 0;
            std::string error;
            if (evaluate_formula(*element, depth + 1, result, error)) {
                part.known = true;
                part.value = static_cast<std::uint64_t>(result);
            } else {
                part.reason = error;
            }
        } else if (is_register_tag(element->name)) {
            // 结构偏移链：pAddress 可以指向另一个寄存器，累加它的 Address。
            if (element->has_child("Address")) {
                std::uint64_t parsed = 0;
                if (parse_u64(element->child_text("Address"), parsed)) {
                    part.known = true;
                    part.value = parsed;
                } else {
                    part.reason = "寄存器 Address 无法解析";
                }
            } else {
                std::uint64_t sum = 0;
                bool known = false;
                for (const XmlElement* sub : element->children_named("pAddress")) {
                    const AddressPart resolved =
                        resolve_address_part(find_node(sub->text), depth + 1);
                    if (!resolved.known) {
                        part.reason = resolved.reason;
                        known = false;
                        break;
                    }
                    sum += resolved.value;
                    known = true;
                }
                if (known) {
                    part.known = true;
                    part.value = sum;
                } else if (part.reason.empty()) {
                    part.reason = "寄存器既没有 Address 也没有 pAddress";
                }
            }
        } else {
            part.reason = "不支持的地址分量标签 <" + element->name + ">";
        }

        pop_visit();
        return part;
    }

    bool evaluate_formula(const XmlElement& element, std::size_t depth, std::int64_t& result,
                          std::string& error) {
        std::map<std::string, std::int64_t> variables;
        for (const XmlElement* variable : element.children_named("pVariable")) {
            std::string variable_name;
            const std::string* attribute = variable->attribute("Name");
            if (attribute != nullptr && !attribute->empty()) {
                variable_name = *attribute;
            } else {
                variable_name = std::string(trim_view(variable->text));
            }
            const std::string target_name = std::string(trim_view(variable->text));
            if (variable_name.empty() || target_name.empty()) {
                error = "pVariable 缺少变量名或目标节点";
                return false;
            }
            std::int64_t value = 0;
            if (!resolve_constant(find_node(target_name), depth + 1, value, error)) {
                return false;
            }
            variables[variable_name] = value;
        }

        const std::string formula = element.child_text("Formula");
        if (formula.empty()) {
            error = "IntSwissKnife 缺少 Formula";
            return false;
        }
        IntExpression expression(formula, variables);
        return expression.evaluate(result, error);
    }

    /**
     * @brief 解析常量节点（Integer/Enumeration/Boolean 的 Value，或 IntSwissKnife 公式）。
     *
     * 只用于地址公式变量与常量节点，不涉及寄存器读取。
     */
    bool resolve_constant(const XmlElement* element, std::size_t depth, std::int64_t& result,
                          std::string& error) {
        if (element == nullptr) {
            error = "常量节点不存在";
            return false;
        }
        if (depth > kMaxResolveDepth) {
            error = "常量解析嵌套过深";
            return false;
        }
        if (!push_visit(element)) {
            error = "常量解析存在循环引用";
            return false;
        }

        bool ok = false;
        const std::string value_text = element->child_text("Value");
        if (!value_text.empty()) {
            ok = parse_i64(value_text, result);
            if (!ok) {
                error = "Value 无法解析：" + value_text;
            }
        } else if (element->name == "IntSwissKnife" || element->name == "SwissKnife") {
            ok = evaluate_formula(*element, depth + 1, result, error);
        } else {
            const std::string target = element->child_text("pValue");
            if (!target.empty()) {
                ok = resolve_constant(find_node(target), depth + 1, result, error);
            } else {
                error = "节点 " + element_name(*element) + " 不是常量";
            }
        }

        pop_visit();
        return ok;
    }

    /**
     * @brief 沿 pValue/转换器指针链解析到最终寄存器。
     */
    bool resolve_register(const XmlElement* element, std::size_t depth, RegisterInfo& info) {
        if (element == nullptr) {
            return false;
        }
        if (depth > kMaxResolveDepth) {
            add_warning("节点 " + element_name(*element) + " 的指针链超过 32 层");
            return false;
        }
        if (!push_visit(element)) {
            add_warning("节点 " + element_name(*element) + " 的指针链存在循环引用");
            return false;
        }

        bool ok = false;
        if (is_register_tag(element->name)) {
            ok = resolve_leaf_register(*element, depth, info);
        } else if (is_feature_tag(element->name) || is_converter_tag(element->name)) {
            const std::string target_name = element->child_text("pValue");
            if (!target_name.empty()) {
                const XmlElement* target = find_node(target_name);
                RegisterInfo target_info;
                if (resolve_register(target, depth + 1, target_info)) {
                    info = std::move(target_info);
                    ok = true;
                    // Gain 这类 feature 的 pMin/pMax 写在 Integer 上、不在终端 IntReg 上，
                    // 必须在这里补一次，否则运行时拿不到 dB 钳位范围。
                    const std::string min_name = element->child_text("pMin");
                    if (!min_name.empty()) {
                        RegisterInfo min_info;
                        if (resolve_register(find_node(min_name), depth + 1, min_info) &&
                            !min_info.constant && min_info.address_known) {
                            info.min_register = min_name;
                            info.has_min_register = true;
                            info.min_register_address = min_info.address;
                        }
                    }
                    const std::string max_name = element->child_text("pMax");
                    if (!max_name.empty()) {
                        RegisterInfo max_info;
                        if (resolve_register(find_node(max_name), depth + 1, max_info) &&
                            !max_info.constant && max_info.address_known) {
                            info.max_register = max_name;
                            info.has_max_register = true;
                            info.max_register_address = max_info.address;
                        }
                    }
                } else {
                    add_warning("节点 " + element_name(*element) + " 的 pValue 目标 " +
                                target_name + " 无法解析");
                }
            } else if (element->name == "Integer" || element->name == "Enumeration" ||
                       element->name == "Boolean") {
                // 注意：这里不能调用 resolve_constant(element)，因为当前元素已经在
                // push_visit 栈上，会被误判成循环引用；直接读 Value 即可。
                // Enumeration/Boolean 同样支持 <Value> 常量（GenICam 里常见：枚举常量
                // 用来标记换算表位置，布尔常量用来固定某条通路）。
                std::int64_t constant = 0;
                const std::string value_text = element->child_text("Value");
                if (parse_i64(value_text, constant)) {
                    info.resolved = true;
                    info.constant = true;
                    info.constant_value = constant;
                    const std::string* name = element->attribute("Name");
                    info.terminal = name != nullptr ? *name : std::string();
                    ok = true;
                } else {
                    add_warning("常量节点 " + element_name(*element) + " 的 Value 无法解析：" +
                                value_text);
                }
            } else if (element->has_child("Address")) {
                // 少数 XML 直接在 feature 上写 Address（String 常见）。
                RegisterInfo leaf;
                leaf.terminal = element_name(*element);
                leaf.type =
                    element->name == "String" ? RegisterType::kString : RegisterType::kInteger;
                leaf.length =
                    element->name == "String" ? kDefaultStringLength : kDefaultRegisterLength;
                std::uint64_t address = 0;
                if (parse_u64(element->child_text("Address"), address)) {
                    leaf.address = address;
                    leaf.address_known = true;
                    leaf.resolved = true;
                    leaf.access = parse_access(access_text(*element), kReadWrite);
                    info = std::move(leaf);
                    ok = true;
                }
            }
        }

        pop_visit();
        return ok;
    }

    /// 解析真正的寄存器元素（IntReg/FloatReg/StringReg/Register/MaskedIntReg）。
    bool resolve_leaf_register(const XmlElement& element, std::size_t depth, RegisterInfo& info) {
        const std::string* name = element.attribute("Name");
        info.resolved = true;
        info.terminal = name != nullptr ? *name : std::string();
        info.access = parse_access(access_text(element), kReadWrite);

        if (element.name == "FloatReg") {
            info.type = RegisterType::kFloat;
        } else if (element.name == "StringReg") {
            info.type = RegisterType::kString;
        } else {
            info.type = RegisterType::kInteger;
        }

        if (element.name == "StringReg") {
            info.length = kDefaultStringLength;
        }
        const std::string length_text = element.child_text("Length");
        if (!length_text.empty()) {
            std::uint64_t length = 0;
            if (parse_u64(length_text, length) && length > 0 &&
                length <= std::numeric_limits<std::uint32_t>::max()) {
                info.length = static_cast<std::uint32_t>(length);
            } else {
                add_warning("寄存器 " + info.terminal + " 的 Length 非法：" + length_text);
            }
        }

        info.is_signed = element.child_text("Sign") == "Signed";
        const std::string endian = element.child_text("Endianess");
        const std::string endian_alt = element.child_text("Endianness");
        info.big_endian = (endian == "BigEndian" || endian_alt == "BigEndian");

        if (element.name == "MaskedIntReg") {
            info.masked = true;
            std::uint64_t lsb = 0;
            std::uint64_t msb = 31;
            parse_u64(element.child_text("LSB"), lsb);
            parse_u64(element.child_text("MSB"), msb);
            if (lsb <= msb && msb < 64) {
                info.mask_lsb = static_cast<std::uint8_t>(lsb);
                info.mask_msb = static_cast<std::uint8_t>(msb);
            } else {
                info.masked = false;
                add_warning("MaskedIntReg " + info.terminal +
                            " 的 LSB/MSB 超出 0..63，按整寄存器处理");
            }
        }

        std::uint64_t address = 0;
        bool address_known = false;
        if (element.has_child("Address")) {
            if (parse_u64(element.child_text("Address"), address)) {
                address_known = true;
            } else {
                add_warning("寄存器 " + info.terminal + " 的 Address 无法解析");
            }
        } else {
            const auto parts = element.children_named("pAddress");
            if (!parts.empty()) {
                address_known = true;
                for (const XmlElement* part : parts) {
                    AddressPart resolved = resolve_address_part(find_node(part->text), depth + 1);
                    if (!resolved.known) {
                        address_known = false;
                        add_warning("寄存器 " + info.terminal + " 的地址分量无法解析：" +
                                    resolved.reason);
                        break;
                    }
                    if (address > std::numeric_limits<std::uint64_t>::max() - resolved.value) {
                        address_known = false;
                        add_warning("寄存器 " + info.terminal + " 的地址求和高出 64 位");
                        break;
                    }
                    address += resolved.value;
                }
            }
        }
        info.address = address;
        info.address_known = address_known;
        if (!address_known) {
            add_warning("寄存器 " + info.terminal + " 没有可静态解析的地址");
        }

        // pMin/pMax 指向可读寄存器：Gain 的 dB 钳位需要读它拿到 raw 范围。
        const std::string min_name = element.child_text("pMin");
        if (!min_name.empty()) {
            info.min_register = min_name;
            RegisterInfo min_info;
            if (resolve_register(find_node(min_name), depth + 1, min_info) && !min_info.constant &&
                min_info.address_known) {
                info.has_min_register = true;
                info.min_register_address = min_info.address;
            }
        }
        const std::string max_name = element.child_text("pMax");
        if (!max_name.empty()) {
            info.max_register = max_name;
            RegisterInfo max_info;
            if (resolve_register(find_node(max_name), depth + 1, max_info) && !max_info.constant &&
                max_info.address_known) {
                info.has_max_register = true;
                info.max_register_address = max_info.address;
            }
        }
        return true;
    }

    /// @brief 记录“XML 声称需要换算但参数无法推导”，并告警（不得静默用默认值）。
    void mark_conversion_missing(NodeModel& node, std::string reason) {
        node.conversion = NodeConversion::kNone;
        node.conversion_error = reason;
        add_warning("节点 " + node.name + " 的换算参数无法从 XML 推导：" + reason);
    }

    /**
     * @brief 识别 FpsUnit 换算（AcquisitionFrameRate 专用）。
     *
     * 设备 XML 里 AcquisitionFrameRate 的 pValue 是 Converter：
     * `FormulaTo = FROM * FPSUNIT`、`FormulaFrom = TO / FPSUNIT`，
     * FPSUNIT 是 `pVariable` 指向的只读寄存器（FpsUnit_Reg）。
     * 因此 `register_raw = 帧率 × FpsUnit`，换算时必须在运行时读该寄存器。
     *
     * 机型也可能把比例写成常数（`FROM * 1000`）：此时把常数存进模型，
     * 不再要求必须有 FpsUnit 寄存器；两种形态都不匹配时记录 conversion_error。
     */
    void detect_frame_rate_conversion(const XmlElement& element, NodeModel& node) {
        if (element.name != "Float") {
            return;
        }
        const std::string converter_name = element.child_text("pValue");
        const XmlElement* converter = find_node(converter_name);
        if (converter == nullptr || converter->name != "Converter") {
            return;
        }
        const std::string formula_to = converter->child_text("FormulaTo");
        const std::string formula_from = converter->child_text("FormulaFrom");
        const auto variables = converter->children_named("pVariable");
        if (variables.empty()) {
            // 固定比例形态只对帧率节点生效：ExposureTime 也有 `FROM * 1`
            // 之类的单位换算，不能把它误当成帧率。
            if (node.unit != "Fps") {
                return;
            }
            double scale = 0.0;
            if (parse_fixed_frame_rate_formula(formula_to, formula_from, scale)) {
                node.conversion = NodeConversion::kFrameRateHertz;
                node.frame_rate_fixed_scale_known = true;
                node.frame_rate_fixed_scale = scale;
                return;
            }
            if (node.unit == "Fps") {
                mark_conversion_missing(
                    node, "帧率转换器既没有 FpsUnit 变量，也不是 FROM*常数/TO/常数 形态");
            }
            return;
        }
        for (const XmlElement* variable : variables) {
            const std::string variable_name = variable->attribute("Name") != nullptr
                                                  ? *variable->attribute("Name")
                                                  : std::string(trim_view(variable->text));
            if (variable_name.empty() ||
                !matches_frame_rate_variable(formula_to, formula_from, variable_name)) {
                continue;
            }
            const std::string register_name = std::string(trim_view(variable->text));
            RegisterInfo unit_info;
            if (!resolve_register(find_node(register_name), 0, unit_info) || unit_info.constant ||
                !unit_info.address_known) {
                continue;
            }
            const bool length_ok = unit_info.length == 1 || unit_info.length == 2 ||
                                   unit_info.length == 4 || unit_info.length == 8;
            if (!length_ok) {
                continue;
            }
            node.conversion = NodeConversion::kFrameRateHertz;
            node.scale_register = register_name;
            node.scale_register_address = unit_info.address;
            node.scale_register_length = unit_info.length;
            node.scale_register_known = true;
            return;
        }
        if (node.unit == "Fps") {
            mark_conversion_missing(node, "帧率转换器的 FpsUnit 变量未绑定到可解析的整数寄存器");
        }
    }

    /**
     * @brief 从 XML 的 Gain Converter 推导 dB ↔ raw 换算参数。
     *
     * 设备实测：`GainAbsVal_Float` 的 FormulaTo=`FROM / 0.0359 + OFFSET`、
     * FormulaFrom=`0.0359 * (TO - OFFSET)`，OFFSET 由 pVariable 指向常量
     * `GainValOffset=64`。这里把斜率与偏移都存进模型，`NodeAccess` 只使用模型
     * 参数，不再写死 0.0359/64；公式缺失时记录 conversion_error 并告警。
     */
    void detect_gain_conversion(const XmlElement& element, NodeModel& node) {
        if (element.name != "Float") {
            return;
        }
        const bool scaled_integer_gain =
            node.unit == "dB" && node.register_type == RegisterType::kInteger;
        const std::string converter_name = element.child_text("pValue");
        const XmlElement* converter = find_node(converter_name);
        if (converter == nullptr || converter->name != "Converter") {
            if (scaled_integer_gain) {
                mark_conversion_missing(node, "Unit=dB 的整数寄存器节点没有 Converter 公式");
            }
            return;
        }
        const std::string formula_to = converter->child_text("FormulaTo");
        const std::string formula_from = converter->child_text("FormulaFrom");
        std::string offset_alias;
        std::string offset_target;
        for (const XmlElement* variable : converter->children_named("pVariable")) {
            if (variable->attribute("Name") != nullptr &&
                *variable->attribute("Name") == "OFFSET") {
                offset_alias = "OFFSET";
                offset_target = std::string(trim_view(variable->text));
            }
        }
        double slope = 0.0;
        if (!parse_gain_formula(formula_to, formula_from, offset_alias, slope)) {
            if (scaled_integer_gain) {
                mark_conversion_missing(
                    node, "FormulaTo/FormulaFrom 不是 FROM/斜率+OFFSET 与 斜率*(TO-OFFSET)");
            }
            return;
        }
        double offset = 0.0;
        if (!offset_alias.empty()) {
            RegisterInfo offset_info;
            const XmlElement* offset_node = find_node(offset_target);
            if (offset_node == nullptr || !resolve_register(offset_node, 0, offset_info) ||
                !offset_info.constant) {
                mark_conversion_missing(node, "OFFSET 变量 " + offset_target + " 不是常量");
                return;
            }
            offset = static_cast<double>(offset_info.constant_value);
        }
        node.conversion = NodeConversion::kGainDecibel;
        node.gain_params_known = true;
        node.gain_slope = slope;
        node.gain_offset = offset;
    }

    bool fill_common(const XmlElement& element, const RegisterInfo& info, NodeModel& node) {
        if (info.resolved) {
            node.address_known = info.address_known;
            node.address = info.address;
            node.register_type = info.type;
            node.length = info.length;
            node.is_signed = info.is_signed;
            node.big_endian = info.big_endian;
            node.masked = info.masked;
            node.mask_lsb = info.mask_lsb;
            node.mask_msb = info.mask_msb;
            node.terminal_register = info.terminal;
            node.has_constant = info.constant;
            node.constant = info.constant_value;
            node.min_register = info.min_register;
            node.min_register_address = info.min_register_address;
            node.min_register_known = info.has_min_register;
            node.max_register = info.max_register;
            node.max_register_address = info.max_register_address;
            node.max_register_known = info.has_max_register;

            Access access = info.access;
            const std::string imposed_access = access_text(element);
            if (!imposed_access.empty()) {
                access = parse_access(imposed_access, access);
            }
            node.readable = (access & kRead) != 0;
            // 常量节点没有寄存器，但读取应返回 <Value> 解析出的常量值（GenICam 语义）。
            node.writable = (access & kWrite) != 0 && !info.constant;
        } else {
            node.address_known = false;
            node.readable = false;
            node.writable = false;
        }

        // 静态量程/步进（节点自身单位）。
        const std::string min_text = element.child_text("Min");
        if (!min_text.empty() && parse_double(min_text, node.min_value)) {
            node.has_min = true;
        }
        const std::string max_text = element.child_text("Max");
        if (!max_text.empty() && parse_double(max_text, node.max_value)) {
            node.has_max = true;
        }
        const std::string inc_text = element.child_text("Inc");
        if (!inc_text.empty() && parse_double(inc_text, node.increment)) {
            node.has_increment = true;
        }
        return true;
    }

    bool build_node(const XmlElement& element, NodeModel& node) {
        const std::string* name = element.attribute("Name");
        if (name == nullptr) {
            return false;
        }
        node.name = *name;
        node.display_name = element.child_text("DisplayName");
        if (node.display_name.empty()) {
            node.display_name = node.name;
        }
        node.unit = element.child_text("Unit");
        node.description = element.child_text("Description");
        if (node.description.empty()) {
            node.description = element.child_text("ToolTip");
        }

        RegisterInfo info;
        const bool resolved = resolve_register(&element, 0, info);

        if (is_register_tag(element.name)) {
            if (element.name == "FloatReg") {
                node.kind = NodeKind::kFloat;
            } else if (element.name == "StringReg") {
                node.kind = NodeKind::kString;
            } else {
                node.kind = NodeKind::kInteger;
            }
            fill_common(element, info, node);
        } else if (element.name == "Integer") {
            node.kind = NodeKind::kInteger;
            fill_common(element, info, node);
        } else if (element.name == "Float") {
            node.kind = NodeKind::kFloat;
            fill_common(element, info, node);
            detect_gain_conversion(element, node);
            detect_frame_rate_conversion(element, node);
        } else if (element.name == "Boolean") {
            node.kind = NodeKind::kBoolean;
            fill_common(element, info, node);
        } else if (element.name == "Enumeration") {
            node.kind = NodeKind::kEnumeration;
            fill_common(element, info, node);
            for (const XmlElement* entry : element.children_named("EnumEntry")) {
                const std::string* entry_name = entry->attribute("Name");
                if (entry_name == nullptr || entry_name->empty()) {
                    add_warning("枚举 " + node.name + " 里有缺少 Name 的 EnumEntry");
                    continue;
                }
                EnumEntry parsed;
                parsed.name = *entry_name;
                std::string entry_value = entry->child_text("Value");
                if (entry_value.empty()) {
                    entry_value = std::string(trim_view(entry->text));
                }
                if (!parse_i64(entry_value, parsed.value)) {
                    add_warning("枚举 " + node.name + " 的项 " + parsed.name +
                                " 的值无法解析，已跳过");
                    continue;
                }
                node.enum_entries.push_back(std::move(parsed));
            }
        } else if (element.name == "String") {
            node.kind = NodeKind::kString;
            fill_common(element, info, node);
            if (node.register_type != RegisterType::kString) {
                node.register_type = RegisterType::kString;
            }
        } else if (element.name == "Command") {
            node.kind = NodeKind::kCommand;
            // Command 的 pCommandValue 指向命令寄存器；没有该链时保持不可用。
            const std::string target = element.child_text("pCommandValue");
            if (!target.empty()) {
                RegisterInfo command_info;
                if (resolve_register(find_node(target), 0, command_info) &&
                    command_info.address_known) {
                    node.address_known = true;
                    node.address = command_info.address;
                    node.length = command_info.length;
                    node.register_type = RegisterType::kInteger;
                    node.terminal_register = command_info.terminal;
                    node.writable = true;
                    node.readable = false;
                }
            }
            const std::string command_value = element.child_text("CommandValue");
            if (!command_value.empty()) {
                std::int64_t parsed = 1;
                if (parse_i64(command_value, parsed)) {
                    node.command_value = parsed;
                } else {
                    add_warning("命令 " + node.name + " 的 CommandValue 无法解析");
                }
            }
            // 命令节点即使没有寄存器也允许建模，便于上层识别（写时会报 kNotSupported）。
            if (!node.address_known) {
                add_warning("命令 " + node.name + " 的 pCommandValue 无法解析");
            }
        } else if (is_converter_tag(element.name)) {
            // 转换器本身不是对外节点，跳过。
            return false;
        } else {
            return false;
        }

        if (!resolved && !is_register_tag(element.name) && element.name != "Command") {
            // 保留节点，但明确标记不可用；NodeAccess 会返回可读错误。
            node.readable = false;
            node.writable = false;
        }
        return true;
    }

    const XmlElement& root_;
    std::map<std::string, const XmlElement*> index_by_name_;
    std::vector<const XmlElement*> ordered_;
    std::vector<const XmlElement*> stack_;
    std::vector<std::string> warnings_;
    std::size_t warning_overflow_ = 0;
};

} // namespace

Result<FeatureModel> build_feature_model(const XmlElement& root) {
    if (root.name != "RegisterDescription") {
        return Result<FeatureModel>::failure(
            make_error(ErrorCode::kInvalidArgument,
                       "XML 根元素是 <" + root.name + ">，不是 GenICam 的 <RegisterDescription>"));
    }
    ModelBuilder builder(root);
    return builder.build();
}

} // namespace diesel::platform::driver::hikvision::u3v
