#include "hikvision/u3v/xml.hpp"

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <string_view>
#include <utility>

#include "diesel/platform/result/error.hpp"

namespace diesel::platform::driver::hikvision::u3v {

const std::string* XmlElement::attribute(std::string_view attribute_name) const {
    for (const auto& item : attributes) {
        if (item.name == attribute_name) {
            return &item.value;
        }
    }
    return nullptr;
}

const XmlElement* XmlElement::child(std::string_view child_name) const {
    for (const auto& item : children) {
        if (item.name == child_name) {
            return &item;
        }
    }
    return nullptr;
}

std::vector<const XmlElement*> XmlElement::children_named(
    std::string_view child_name) const {
    std::vector<const XmlElement*> matches;
    for (const auto& item : children) {
        if (item.name == child_name) {
            matches.push_back(&item);
        }
    }
    return matches;
}

bool XmlElement::has_child(std::string_view child_name) const {
    return child(child_name) != nullptr;
}

namespace {

bool is_xml_space(char value) {
    return value == ' ' || value == '\t' || value == '\r' || value == '\n';
}

std::string trim_copy(std::string_view value) {
    std::size_t begin = 0;
    std::size_t end = value.size();
    while (begin < end && is_xml_space(value[begin])) {
        ++begin;
    }
    while (end > begin && is_xml_space(value[end - 1])) {
        --end;
    }
    return std::string(value.substr(begin, end - begin));
}

bool is_name_start(char value) {
    return (value >= 'A' && value <= 'Z') || (value >= 'a' && value <= 'z') ||
           value == '_' || value == ':';
}

bool is_name_char(char value) {
    return is_name_start(value) || (value >= '0' && value <= '9') || value == '-' ||
           value == '.';
}

void append_utf8(std::string& target, std::uint32_t code_point) {
    if (code_point <= 0x7FU) {
        target.push_back(static_cast<char>(code_point));
    } else if (code_point <= 0x7FFU) {
        target.push_back(static_cast<char>(0xC0U | (code_point >> 6)));
        target.push_back(static_cast<char>(0x80U | (code_point & 0x3FU)));
    } else if (code_point <= 0xFFFFU) {
        target.push_back(static_cast<char>(0xE0U | (code_point >> 12)));
        target.push_back(static_cast<char>(0x80U | ((code_point >> 6) & 0x3FU)));
        target.push_back(static_cast<char>(0x80U | (code_point & 0x3FU)));
    } else {
        target.push_back(static_cast<char>(0xF0U | (code_point >> 18)));
        target.push_back(static_cast<char>(0x80U | ((code_point >> 12) & 0x3FU)));
        target.push_back(static_cast<char>(0x80U | ((code_point >> 6) & 0x3FU)));
        target.push_back(static_cast<char>(0x80U | (code_point & 0x3FU)));
    }
}

// GenICam XML 的嵌套深度实测不到 30 层；128 层足够，同时挡住恶意深嵌套导致的栈溢出。
constexpr std::size_t kMaxDepth = 128;
// 实体名长度上限（`&#x10FFFF;` 也只有 10 字符），超过直接判非法。
constexpr std::size_t kMaxEntityLength = 12;

class Parser {
  public:
    explicit Parser(std::string_view text) : text_(text) {
    }

    Result<XmlElement> parse_document() {
        if (text_.size() >= 3 && static_cast<unsigned char>(text_[0]) == 0xEFU &&
            static_cast<unsigned char>(text_[1]) == 0xBBU &&
            static_cast<unsigned char>(text_[2]) == 0xBFU) {
            position_ = 3;
        }
        if (!skip_misc()) {
            return failure();
        }
        if (at_end()) {
            return fail("XML 文档为空，缺少根元素");
        }
        if (peek() != '<') {
            return fail("根元素之前出现非空白文本");
        }
        XmlElement root;
        if (!parse_element(0, root)) {
            return failure();
        }
        if (!skip_misc()) {
            return failure();
        }
        if (!at_end()) {
            return fail("根元素 </" + root.name + "> 之后还有多余内容");
        }
        return Result<XmlElement>::success(std::move(root));
    }

  private:
    bool at_end() const {
        return position_ >= text_.size();
    }

    char peek(std::size_t ahead = 0) const {
        return position_ + ahead < text_.size() ? text_[position_ + ahead] : '\0';
    }

    bool starts_with(std::string_view literal) const {
        return text_.substr(position_, literal.size()) == literal;
    }

    void skip_ws() {
        while (!at_end() && is_xml_space(text_[position_])) {
            ++position_;
        }
    }

    Result<XmlElement> failure() const {
        return Result<XmlElement>::failure(
            make_error(ErrorCode::kInvalidArgument, error_));
    }

    Result<XmlElement> fail(const std::string& message) {
        if (error_.empty()) {
            error_ = message + "（字节偏移 " + std::to_string(position_) + "）";
        }
        return failure();
    }

    bool fail_bool(const std::string& message) {
        if (error_.empty()) {
            error_ = message + "（字节偏移 " + std::to_string(position_) + "）";
        }
        return false;
    }

    /// 跳过 XML 声明、注释、DOCTYPE 与空白；返回 false 表示结构损坏。
    bool skip_misc() {
        for (;;) {
            skip_ws();
            if (starts_with("<?")) {
                const std::size_t end = text_.find("?>", position_ + 2);
                if (end == std::string_view::npos) {
                    return fail_bool("处理指令 <? 未以 ?> 结束");
                }
                position_ = end + 2;
                continue;
            }
            if (starts_with("<!--")) {
                const std::size_t end = text_.find("-->", position_ + 4);
                if (end == std::string_view::npos) {
                    return fail_bool("注释 <!-- 未以 --> 结束");
                }
                position_ = end + 3;
                continue;
            }
            if (starts_with("<!DOCTYPE")) {
                if (!skip_doctype()) {
                    return false;
                }
                continue;
            }
            return true;
        }
    }

    /// DOCTYPE 可能带内部子集（[ ... ]），这里只做配平扫描，不解析语义。
    bool skip_doctype() {
        position_ += 9; // strlen("<!DOCTYPE")
        int bracket_depth = 0;
        char quote = '\0';
        while (!at_end()) {
            const char value = text_[position_++];
            if (quote != '\0') {
                if (value == quote) {
                    quote = '\0';
                }
                continue;
            }
            if (value == '"' || value == '\'') {
                quote = value;
            } else if (value == '[') {
                ++bracket_depth;
            } else if (value == ']') {
                if (bracket_depth > 0) {
                    --bracket_depth;
                }
            } else if (value == '>' && bracket_depth == 0) {
                return true;
            }
        }
        return fail_bool("DOCTYPE 未以 > 结束");
    }

    /// 读取名字（字母/数字/_/-/./:），失败返回 false。
    bool parse_name(std::string& out) {
        if (at_end() || !is_name_start(peek())) {
            return fail_bool("这里需要一个 XML 名字");
        }
        const std::size_t begin = position_;
        while (!at_end() && is_name_char(peek())) {
            ++position_;
        }
        out.assign(text_.substr(begin, position_ - begin));
        return true;
    }

    /// 去掉命名空间前缀：`ns:Child` → `Child`。GenICam 通常用默认命名空间。
    static std::string strip_prefix(const std::string& name) {
        const std::size_t colon = name.rfind(':');
        if (colon != std::string::npos && colon + 1 < name.size()) {
            return name.substr(colon + 1);
        }
        return name;
    }

    bool decode_entities(std::string_view raw, std::string& out) {
        std::size_t cursor = 0;
        while (cursor < raw.size()) {
            const char value = raw[cursor];
            if (value != '&') {
                out.push_back(value);
                ++cursor;
                continue;
            }
            const std::size_t semicolon = raw.find(';', cursor + 1);
            if (semicolon == std::string_view::npos ||
                semicolon - cursor > kMaxEntityLength) {
                return fail_bool("XML 实体缺少分号或过长");
            }
            const std::string_view entity =
                raw.substr(cursor + 1, semicolon - cursor - 1);
            if (entity == "amp") {
                out.push_back('&');
            } else if (entity == "lt") {
                out.push_back('<');
            } else if (entity == "gt") {
                out.push_back('>');
            } else if (entity == "quot") {
                out.push_back('"');
            } else if (entity == "apos") {
                out.push_back('\'');
            } else if (!entity.empty() && entity[0] == '#') {
                std::string digits;
                int base = 10;
                if (entity.size() > 2 && (entity[1] == 'x' || entity[1] == 'X')) {
                    digits = std::string(entity.substr(2));
                    base = 16;
                } else {
                    digits = std::string(entity.substr(1));
                }
                if (digits.empty()) {
                    return fail_bool("数字字符引用为空");
                }
                char* end = nullptr;
                const unsigned long parsed =
                    std::strtoul(digits.c_str(), &end, base);
                if (end == nullptr || *end != '\0' || parsed == 0 ||
                    parsed > 0x10FFFFUL ||
                    (parsed >= 0xD800UL && parsed <= 0xDFFFUL)) {
                    return fail_bool("非法数字字符引用 &" + std::string(entity) + ";");
                }
                append_utf8(out, static_cast<std::uint32_t>(parsed));
            } else {
                return fail_bool("未知 XML 实体 &" + std::string(entity) + ";");
            }
            cursor = semicolon + 1;
        }
        return true;
    }

    bool parse_attribute_value(std::string& out) {
        const char quote = peek();
        if (quote != '"' && quote != '\'') {
            return fail_bool("属性值必须用单引号或双引号包围");
        }
        ++position_;
        const std::size_t begin = position_;
        while (!at_end() && peek() != quote) {
            if (peek() == '<') {
                return fail_bool("属性值里不允许出现 '<'");
            }
            ++position_;
        }
        if (at_end()) {
            return fail_bool("属性值缺少结束引号");
        }
        const std::string_view raw = text_.substr(begin, position_ - begin);
        ++position_; // 跳过结束引号
        return decode_entities(raw, out);
    }

    bool parse_element(std::size_t depth, XmlElement& out) {
        if (depth >= kMaxDepth) {
            return fail_bool("XML 嵌套超过 128 层，拒绝解析");
        }
        if (peek() != '<') {
            return fail_bool("这里需要一个元素");
        }
        ++position_;
        std::string raw_name;
        if (!parse_name(raw_name)) {
            return false;
        }
        out.name = strip_prefix(raw_name);

        for (;;) {
            skip_ws();
            if (at_end()) {
                return fail_bool("元素 <" + out.name + "> 在属性区提前结束");
            }
            if (peek() == '/') {
                ++position_;
                if (peek() != '>') {
                    return fail_bool("自闭合元素 <" + out.name + "> 缺少 '>'");
                }
                ++position_;
                return true;
            }
            if (peek() == '>') {
                ++position_;
                break;
            }
            std::string attribute_name;
            if (!parse_name(attribute_name)) {
                return false;
            }
            skip_ws();
            if (peek() != '=') {
                return fail_bool("属性 " + attribute_name + " 缺少 '='");
            }
            ++position_;
            skip_ws();
            std::string attribute_value;
            if (!parse_attribute_value(attribute_value)) {
                return false;
            }
            XmlAttribute attribute;
            attribute.name = std::move(attribute_name);
            attribute.value = std::move(attribute_value);
            out.attributes.push_back(std::move(attribute));
        }

        std::string text;
        for (;;) {
            if (at_end()) {
                return fail_bool("元素 <" + out.name + "> 未闭合");
            }
            if (peek() == '<') {
                if (starts_with("</")) {
                    position_ += 2;
                    std::string closing_name;
                    if (!parse_name(closing_name)) {
                        return false;
                    }
                    skip_ws();
                    if (peek() != '>') {
                        return fail_bool("结束标签 </" + closing_name + "> 缺少 '>'");
                    }
                    ++position_;
                    if (strip_prefix(closing_name) != out.name) {
                        return fail_bool("结束标签 </" + strip_prefix(closing_name) +
                                         "> 与开始标签 <" + out.name + "> 不匹配");
                    }
                    out.text = std::move(text);
                    return true;
                }
                if (starts_with("<![CDATA[")) {
                    position_ += 9;
                    const std::size_t end = text_.find("]]>", position_);
                    if (end == std::string_view::npos) {
                        return fail_bool("CDATA 未以 ]]> 结束");
                    }
                    text.append(text_.substr(position_, end - position_));
                    position_ = end + 3;
                    continue;
                }
                if (starts_with("<!--")) {
                    const std::size_t end = text_.find("-->", position_ + 4);
                    if (end == std::string_view::npos) {
                        return fail_bool("注释 <!-- 未以 --> 结束");
                    }
                    position_ = end + 3;
                    continue;
                }
                if (starts_with("<?")) {
                    const std::size_t end = text_.find("?>", position_ + 2);
                    if (end == std::string_view::npos) {
                        return fail_bool("处理指令 <? 未以 ?> 结束");
                    }
                    position_ = end + 2;
                    continue;
                }
                if (starts_with("<!")) {
                    return fail_bool("元素内容里出现不支持 <! 声明");
                }
                XmlElement child;
                if (!parse_element(depth + 1, child)) {
                    return false;
                }
                out.children.push_back(std::move(child));
                continue;
            }

            const std::size_t begin = position_;
            while (!at_end() && peek() != '<') {
                ++position_;
            }
            if (!decode_entities(text_.substr(begin, position_ - begin), text)) {
                return false;
            }
        }
    }

    std::string_view text_;
    std::size_t position_ = 0;
    std::string error_;
};

} // namespace

std::string XmlElement::child_text(std::string_view child_name) const {
    const XmlElement* element = child(child_name);
    if (element == nullptr) {
        return std::string();
    }
    return trim_copy(element->text);
}

Result<XmlElement> parse_xml(std::string_view text) {
    Parser parser(text);
    return parser.parse_document();
}

} // namespace diesel::platform::driver::hikvision::u3v
