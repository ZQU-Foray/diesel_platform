#pragma once

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "diesel/platform/result/result.hpp"

namespace diesel::platform::driver::hikvision::u3v {

/// @brief XML 属性（名字保留原样，含命名空间前缀）。
struct XmlAttribute {
    std::string name;  ///< 属性名。
    std::string value; ///< 属性值，实体已解码。
};

/**
 * @brief 够用级 XML 元素树。
 *
 * GenICam 的 RegisterDescription 只用元素、属性和文本，不需要 DTD/命名空间
 * 语义，因此这里是一个最小实现：
 * - 保留元素名（去掉命名空间前缀）、属性、直接文本与子元素；
 * - 已解码 `&amp;`/`&lt;`/`&gt;`/`&quot;`/`&apos;`/`&#…;`/`&#x…;` 实体；
 * - 跳过注释、处理指令、DOCTYPE，CDATA 内容并入文本；
 * - 非法输入返回可读错误（带字节偏移），不会崩溃。
 *
 * 文本按原样保存（不 trim）；取值时用 `child_text()` 或自行 trim。
 */
struct XmlElement {
    std::string name;                            ///< 元素名（已去掉前缀）。
    std::vector<XmlAttribute> attributes;        ///< 属性表，按出现顺序。
    std::string text;                            ///< 直接文本（已解码，按原样）。
    std::vector<XmlElement> children;            ///< 子元素，按文档顺序。

    /// @brief 查找属性；不存在返回 nullptr。
    const std::string* attribute(std::string_view attribute_name) const;

    /// @brief 查找第一个同名子元素；不存在返回 nullptr。
    const XmlElement* child(std::string_view child_name) const;

    /// @brief 返回所有同名子元素（GenICam 的 pAddress 可以有多个）。
    std::vector<const XmlElement*> children_named(std::string_view child_name) const;

    /// @brief 是否存在同名子元素。
    bool has_child(std::string_view child_name) const;

    /// @brief 第一个同名子元素的文本，已去掉首尾空白；不存在返回空串。
    std::string child_text(std::string_view child_name) const;
};

/**
 * @brief 解析 XML 文档，返回根元素。
 *
 * @param text 完整 XML 文本（UTF-8，可带 BOM）。
 * @return 根元素；结构错误（标签不匹配、属性缺引号、未知实体、多余内容等）
 *         返回 `kInvalidArgument`，message 带字节偏移。
 */
Result<XmlElement> parse_xml(std::string_view text);

} // namespace diesel::platform::driver::hikvision::u3v
