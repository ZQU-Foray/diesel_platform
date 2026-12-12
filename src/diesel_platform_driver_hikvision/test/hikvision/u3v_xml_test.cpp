#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "hikvision/u3v/xml.hpp"

namespace diesel::platform::driver::hikvision::u3v {
namespace {

const XmlElement* find(const XmlElement& root, const std::string& name) {
    return root.child(name);
}

TEST(u3vXmlTest, ParsesElementsAttributesAndText) {
    const std::string document = R"(<?xml version="1.0" encoding="utf-8"?>
<!-- 注释应被跳过 -->
<RegisterDescription model="Hikrobot" Vendor="X">
    <IntReg Name="Width" AccessMode='RW'>
        <Address>0x1000</Address>
        <Length>4</Length>
    </IntReg>
    <Float Name="Gain" unit="dB"/>
</RegisterDescription>)";
    auto parsed = parse_xml(document);
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    const XmlElement& root = parsed.value();
    EXPECT_EQ(root.name, "RegisterDescription");
    ASSERT_NE(root.attribute("model"), nullptr);
    EXPECT_EQ(*root.attribute("model"), "Hikrobot");
    ASSERT_NE(root.attribute("Vendor"), nullptr);
    EXPECT_EQ(*root.attribute("Vendor"), "X");
    EXPECT_EQ(root.children.size(), 2U);

    const XmlElement* width = find(root, "IntReg");
    ASSERT_NE(width, nullptr);
    ASSERT_NE(width->attribute("AccessMode"), nullptr);
    EXPECT_EQ(*width->attribute("AccessMode"), "RW");
    EXPECT_EQ(width->child_text("Address"), "0x1000");
    EXPECT_EQ(width->child_text("Length"), "4");
    const XmlElement* gain = find(root, "Float");
    ASSERT_NE(gain, nullptr);
    ASSERT_NE(gain->attribute("unit"), nullptr);
    EXPECT_EQ(*gain->attribute("unit"), "dB");
}

TEST(u3vXmlTest, HandlesEntitiesAndCdata) {
    const std::string document = "<root a=\"1 &amp; 2\" b='&lt;tag&gt;'>"
                                 "A&amp;B &quot;quoted&quot; &#65;&#x42;"
                                 "<cdata><![CDATA[<raw>&not-parsed</raw>]]></cdata>"
                                 "<![CDATA[<raw2>&also-not-parsed</raw2>]]>"
                                 "</root>";
    auto parsed = parse_xml(document);
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    ASSERT_NE(parsed.value().attribute("a"), nullptr);
    EXPECT_EQ(*parsed.value().attribute("a"), "1 & 2");
    ASSERT_NE(parsed.value().attribute("b"), nullptr);
    EXPECT_EQ(*parsed.value().attribute("b"), "<tag>");
    const XmlElement* cdata = parsed.value().child("cdata");
    ASSERT_NE(cdata, nullptr);
    EXPECT_EQ(cdata->text, "<raw>&not-parsed</raw>");
    EXPECT_EQ(parsed.value().text, "A&B \"quoted\" AB<raw2>&also-not-parsed</raw2>");
}

TEST(u3vXmlTest, HandlesNamespacesAndBom) {
    std::string document = "\xEF\xBB\xBF";
    document += "<?xml version=\"1.0\"?><gen:Root xmlns:gen=\"urn:g\">"
                "<gen:Child v=\"1\">text</gen:Child></gen:Root>";
    auto parsed = parse_xml(document);
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    EXPECT_EQ(parsed.value().name, "Root");
    const XmlElement* child = parsed.value().child("Child");
    ASSERT_NE(child, nullptr);
    ASSERT_NE(child->attribute("v"), nullptr);
    EXPECT_EQ(*child->attribute("v"), "1");
    EXPECT_EQ(child->text, "text");
}

TEST(u3vXmlTest, ManyChildrenAndNamedLookup) {
    std::string document = "<Root>";
    for (int index = 0; index < 5; ++index) {
        document += "<pAddress>0x" + std::to_string(index) + "</pAddress>";
    }
    document += "<Other>1</Other></Root>";
    auto parsed = parse_xml(document);
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    const auto addresses = parsed.value().children_named("pAddress");
    ASSERT_EQ(addresses.size(), 5U);
    EXPECT_EQ(addresses[4]->text, "0x4");
    EXPECT_TRUE(parsed.value().has_child("Other"));
    EXPECT_FALSE(parsed.value().has_child("Missing"));
    EXPECT_EQ(parsed.value().child_text("Missing"), "");
}

TEST(u3vXmlTest, RejectsMalformedDocumentsWithoutCrashing) {
    const std::vector<std::string> documents = {
        "",
        "<root>",
        "<root></other>",
        "<root attribute=1></root>",
        "<root>&unknown;</root>",
        "<root></root><extra/>",
        "<root><a/><b></root>",
        "<root a=\"1></root>",
        "<root><!-- unclosed comment </root>",
        "<root><![CDATA[unclosed</root>",
    };
    for (const auto& document : documents) {
        auto parsed = parse_xml(document);
        EXPECT_FALSE(parsed.ok()) << "应拒绝：" << document;
    }
}

TEST(u3vXmlTest, RejectsTooDeepNesting) {
    std::string document;
    for (int index = 0; index < 200; ++index) {
        document += "<n>";
    }
    document += "x";
    for (int index = 0; index < 200; ++index) {
        document += "</n>";
    }
    auto parsed = parse_xml(document);
    EXPECT_FALSE(parsed.ok());
    EXPECT_NE(parsed.error().message.find("嵌套"), std::string::npos) << parsed.error().message;
}

} // namespace
} // namespace diesel::platform::driver::hikvision::u3v
