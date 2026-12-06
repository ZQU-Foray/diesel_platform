#include <gtest/gtest.h>

#include <string>
#include <utility>

#include "diesel/platform/config/config.hpp"

namespace diesel::platform::config {
namespace {

param::ParamSpec make_spec(std::string name, param::ParamType type,
                           param::ParamValue default_value) {
    param::ParamSpec spec;
    spec.name = std::move(name);
    spec.type = type;
    spec.default_value = std::move(default_value);
    return spec;
}

param::ParamSchema make_schema() {
    param::ParamSchema schema;

    param::ParamSpec width =
        make_spec("camera.width", param::ParamType::kInt, param::ParamValue(640));
    width.minimum = param::ParamValue(1);
    width.maximum = param::ParamValue(4096);
    width.description = "image width";
    width.unit = "px";
    EXPECT_TRUE(schema.add(std::move(width)).ok());

    EXPECT_TRUE(
        schema.add(make_spec("camera.serial", param::ParamType::kString, param::ParamValue("")))
            .ok());

    EXPECT_TRUE(
        schema.add(make_spec("camera.enabled", param::ParamType::kBool, param::ParamValue(true)))
            .ok());

    param::ParamSpec mode =
        make_spec("camera.mode", param::ParamType::kString, param::ParamValue("idle"));
    mode.allowed_values = {param::ParamValue("idle"), param::ParamValue("run")};
    mode.hot_reloadable = false;
    EXPECT_TRUE(schema.add(std::move(mode)).ok());

    return schema;
}

ConfigSnapshot make_snapshot() {
    ConfigSnapshot snapshot;
    snapshot.values.emplace("camera.width", param::ParamValue(1280));
    snapshot.values.emplace("camera.serial", param::ParamValue("DA123"));
    snapshot.values.emplace("camera.enabled", param::ParamValue(true));
    snapshot.values.emplace("camera.mode", param::ParamValue("run"));
    snapshot.provenance.emplace("camera.width", "shared.yaml");
    return snapshot;
}

TEST(ConfigExporterTest, DumpContainsValuesAndSources) {
    const std::string dump = ConfigExporter::dump(make_snapshot());

    EXPECT_NE(dump.find("camera.width: 1280  # shared.yaml"), std::string::npos);
    EXPECT_NE(dump.find("camera.serial: \"DA123\""), std::string::npos);
    EXPECT_NE(dump.find("camera.enabled: true"), std::string::npos);
}

TEST(ConfigExporterTest, MarkdownContainsSchemaDetails) {
    const std::string markdown = ConfigExporter::schema_markdown(make_schema());

    EXPECT_NE(markdown.find("`camera.width`"), std::string::npos);
    EXPECT_NE(markdown.find("int"), std::string::npos);
    EXPECT_NE(markdown.find("[1, 4096]"), std::string::npos);
    EXPECT_NE(markdown.find("image width [px]"), std::string::npos);
    EXPECT_NE(markdown.find("否"), std::string::npos);
}

TEST(ConfigExporterTest, JsonSchemaContainsTypesBoundsAndEnum) {
    const std::string json = ConfigExporter::schema_json(make_schema());

    EXPECT_NE(json.find("\"$schema\""), std::string::npos);
    EXPECT_NE(json.find("\"$id\""), std::string::npos);
    EXPECT_NE(json.find("\"type\": \"integer\""), std::string::npos);
    EXPECT_NE(json.find("\"minimum\": 1"), std::string::npos);
    EXPECT_NE(json.find("\"maximum\": 4096"), std::string::npos);
    EXPECT_NE(json.find("\"enum\": [\"idle\", \"run\"]"), std::string::npos);
    EXPECT_NE(json.find("\"type\": \"boolean\""), std::string::npos);
}

TEST(ConfigExporterTest, JsonSchemaIsNestedNotDotted) {
    // B3-5：旧导出的 `properties` 全是点分键（"camera.width"），编辑器无法用它
    // 校验嵌套 YAML；现在必须是嵌套结构，点分键不得出现在 `properties` 里。
    const std::string json = ConfigExporter::schema_json(make_schema());

    EXPECT_EQ(json.find("\"camera.width\""), std::string::npos);
    EXPECT_NE(json.find("\"camera\": {"), std::string::npos);
    EXPECT_NE(json.find("\"width\": {"), std::string::npos);
    EXPECT_NE(json.find("\"properties\": {\n        \"width\""), std::string::npos);
}

TEST(ConfigExporterTest, JsonSchemaDeclaresIncludeAndRejectsUnknownKeys) {
    const std::string json = ConfigExporter::schema_json(make_schema());

    EXPECT_NE(json.find("\"required\": [\"include\"]"), std::string::npos);
    EXPECT_NE(json.find("\"oneOf\""), std::string::npos);
    EXPECT_NE(json.find("{\"type\": \"array\", \"items\": {\"type\": \"string\"}}"),
              std::string::npos);
    // 嵌套结构不能靠 additionalProperties 传播：annotations 不会跨子 schema 传播，
    // 只有 unevaluatedProperties 能同时容纳「点分混排键」与「保留 include」。
    EXPECT_EQ(json.find("\"additionalProperties\""), std::string::npos);
    EXPECT_NE(json.find("\"unevaluatedProperties\": false"), std::string::npos);
    // 文档必须明确职责边界（B3-5：不得含糊）。
    EXPECT_NE(json.find("运行期校验以"), std::string::npos);
}

TEST(ConfigExporterTest, JsonSchemaMarksLeafTypesInsideAllOf) {
    // 路径既是参数又是父节点时（如 `a` 与 `a.b` 并存），叶子约束放进 allOf，
    // 避免 `type` 出现两次这种非法 JSON。
    param::ParamSchema schema;
    param::ParamSpec parent;
    parent.name = "a";
    parent.type = param::ParamType::kInt;
    parent.default_value = param::ParamValue(1);
    ASSERT_TRUE(schema.add(parent).ok());
    param::ParamSpec child;
    child.name = "a.b";
    child.type = param::ParamType::kBool;
    child.default_value = param::ParamValue(true);
    ASSERT_TRUE(schema.add(child).ok());

    const std::string json = ConfigExporter::schema_json(schema);
    EXPECT_NE(json.find("\"allOf\""), std::string::npos);
    const std::string duplicate = "\"type\": \"integer\",\n      \"default\": 1";
    EXPECT_NE(json.find(duplicate), std::string::npos);
    EXPECT_NE(json.find("\"b\": {"), std::string::npos);
}

TEST(ConfigToolTest, ExportsThroughFacade) {
    const ConfigSnapshot snapshot = make_snapshot();

    EXPECT_EQ(ConfigTool::dump(snapshot), ConfigExporter::dump(snapshot));
    EXPECT_EQ(ConfigTool::schema_markdown(make_schema()),
              ConfigExporter::schema_markdown(make_schema()));
    EXPECT_EQ(ConfigTool::schema_json(make_schema()), ConfigExporter::schema_json(make_schema()));
}

} // namespace
} // namespace diesel::platform::config
