#include <gtest/gtest.h>

#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "diesel/platform/config/config.hpp"
#include "temp_config.hpp"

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
    EXPECT_TRUE(schema.add(std::move(width)).ok());

    EXPECT_TRUE(
        schema.add(make_spec("camera.serial", param::ParamType::kString, param::ParamValue("")))
            .ok());

    param::ParamSpec exposure =
        make_spec("camera.exposure_us", param::ParamType::kDouble, param::ParamValue(1000.0));
    exposure.minimum = param::ParamValue(1.0);
    exposure.maximum = param::ParamValue(1000000.0);
    EXPECT_TRUE(schema.add(std::move(exposure)).ok());

    EXPECT_TRUE(
        schema.add(make_spec("camera.enabled", param::ParamType::kBool, param::ParamValue(true)))
            .ok());

    EXPECT_TRUE(schema
                    .add(make_spec("lidar.host_ip", param::ParamType::kString,
                                   param::ParamValue("127.0.0.1")))
                    .ok());

    param::ParamSpec port =
        make_spec("lidar.port", param::ParamType::kInt, param::ParamValue(56301));
    port.minimum = param::ParamValue(1);
    port.maximum = param::ParamValue(65535);
    EXPECT_TRUE(schema.add(std::move(port)).ok());

    param::ParamSpec mode =
        make_spec("camera.mode", param::ParamType::kString, param::ParamValue("idle"));
    mode.allowed_values = {param::ParamValue("idle"), param::ParamValue("run")};
    EXPECT_TRUE(schema.add(std::move(mode)).ok());

    return schema;
}

std::string filename_of(const std::string* source) {
    return std::filesystem::path(*source).filename().string();
}

TEST(ConfigResolverTest, LoadsSingleLayerAndFillsDefaults) {
    test::TempConfigDir directory;
    const auto file = directory.write("shared.yaml", R"(
camera:
  width: 1280
  serial: "DA123"
lidar:
  host_ip: "192.168.1.5"
)");

    ConfigDocument document;
    document.add_layer("shared", file);

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    const param::ParamResult result = resolver.load(document, env, snapshot);

    ASSERT_TRUE(result.ok()) << result.to_string();
    EXPECT_EQ(snapshot.values.at("camera.width").as_int(), 1280);
    EXPECT_EQ(snapshot.values.at("camera.serial").as_string(), "DA123");
    EXPECT_EQ(snapshot.values.at("lidar.host_ip").as_string(), "192.168.1.5");
    EXPECT_DOUBLE_EQ(snapshot.values.at("camera.exposure_us").as_double(), 1000.0);
    EXPECT_TRUE(snapshot.values.at("camera.enabled").as_bool());
    EXPECT_EQ(snapshot.values.at("lidar.port").as_int(), 56301);

    ASSERT_NE(snapshot.source("camera.width"), nullptr);
    EXPECT_EQ(filename_of(snapshot.source("camera.width")), "shared.yaml");
    EXPECT_EQ(snapshot.source("camera.exposure_us"), nullptr);
}

TEST(ConfigResolverTest, LaterLayerOverridesEarlier) {
    test::TempConfigDir directory;
    const auto shared = directory.write("shared.yaml", "camera:\n  width: 640\n");
    const auto robot = directory.write("robot.yaml", "camera:\n  width: 1920\n");

    ConfigDocument document;
    document.add_layer("shared", shared);
    document.add_layer("robot", robot);

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());

    EXPECT_EQ(snapshot.values.at("camera.width").as_int(), 1920);
    ASSERT_NE(snapshot.source("camera.width"), nullptr);
    EXPECT_EQ(filename_of(snapshot.source("camera.width")), "robot.yaml");
}

TEST(ConfigResolverTest, IncludeResolvesRelativePaths) {
    test::TempConfigDir directory;
    directory.write("base.yaml",
                    "camera:\n  width: 800\n  serial: \"base\"\nlidar:\n  port: 12345\n");
    const auto root = directory.write("root.yaml", "include: base.yaml\ncamera:\n  width: 1024\n");

    ConfigDocument document;
    document.add_layer("root", root);

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());

    EXPECT_EQ(snapshot.values.at("camera.width").as_int(), 1024);
    EXPECT_EQ(snapshot.values.at("camera.serial").as_string(), "base");
    EXPECT_EQ(snapshot.values.at("lidar.port").as_int(), 12345);
    EXPECT_EQ(filename_of(snapshot.source("camera.width")), "root.yaml");
    EXPECT_EQ(filename_of(snapshot.source("camera.serial")), "base.yaml");
}

TEST(ConfigResolverTest, IncludeSequenceIsAppliedInOrder) {
    test::TempConfigDir directory;
    directory.write("a.yaml", "camera:\n  width: 700\n");
    directory.write("b.yaml", "camera:\n  width: 800\n");
    const auto root = directory.write("root.yaml", "include:\n  - a.yaml\n  - b.yaml\n");

    ConfigDocument document;
    document.add_layer("root", root);

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());

    EXPECT_EQ(snapshot.values.at("camera.width").as_int(), 800);
    EXPECT_EQ(filename_of(snapshot.source("camera.width")), "b.yaml");
}

TEST(ConfigResolverTest, DetectsIncludeCycle) {
    test::TempConfigDir directory;
    directory.write("a.yaml", "include: b.yaml\n");
    const auto a = directory.write("a.yaml", "include: b.yaml\n");
    directory.write("b.yaml", "include: a.yaml\n");

    ConfigDocument document;
    document.add_layer("a", a);

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    const param::ParamResult result = resolver.load(document, env, snapshot);

    ASSERT_FALSE(result.ok());
    bool found_cycle = false;
    for (const auto& error : result.errors()) {
        if (error.message.find("cycle") != std::string::npos) {
            found_cycle = true;
        }
    }
    EXPECT_TRUE(found_cycle);
}

TEST(ConfigResolverTest, SubstitutesEnvironmentVariables) {
    test::TempConfigDir directory;
    const auto file = directory.write(
        "shared.yaml", "camera:\n  serial: \"${CAM_SERIAL}\"\n  width: \"${CAM_WIDTH}\"\n");

    MapEnvProvider env;
    env.set("CAM_SERIAL", "DA999");
    env.set("CAM_WIDTH", "1280");

    ConfigDocument document;
    document.add_layer("shared", file);

    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());

    EXPECT_EQ(snapshot.values.at("camera.serial").as_string(), "DA999");
    EXPECT_EQ(snapshot.values.at("camera.width").as_int(), 1280);
}

TEST(ConfigResolverTest, UndefinedEnvironmentVariableFails) {
    test::TempConfigDir directory;
    const auto file = directory.write("shared.yaml", "camera:\n  serial: \"${MISSING_VAR}\"\n");

    const MapEnvProvider env;
    ConfigDocument document;
    document.add_layer("shared", file);

    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    const param::ParamResult result = resolver.load(document, env, snapshot);

    ASSERT_FALSE(result.ok());
    bool found_variable = false;
    for (const auto& error : result.errors()) {
        if (error.message.find("MISSING_VAR") != std::string::npos) {
            found_variable = true;
        }
    }
    EXPECT_TRUE(found_variable);
}

TEST(ConfigResolverTest, AppliesEnvironmentOverrideLayer) {
    test::TempConfigDir directory;
    const auto file = directory.write("shared.yaml", "camera:\n  width: 640\n");

    MapEnvProvider env;
    env.set("DIESEL_CAMERA_WIDTH", "1920");

    ConfigDocument document;
    document.add_layer("shared", file);

    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());

    EXPECT_EQ(snapshot.values.at("camera.width").as_int(), 1920);
    ASSERT_NE(snapshot.source("camera.width"), nullptr);
    EXPECT_EQ(*snapshot.source("camera.width"), "env:DIESEL_CAMERA_WIDTH");

    ConfigDocument without_env = document;
    without_env.enable_env_layer = false;
    ConfigSnapshot no_env_snapshot;
    ASSERT_TRUE(resolver.load(without_env, env, no_env_snapshot).ok());
    EXPECT_EQ(no_env_snapshot.values.at("camera.width").as_int(), 640);
}

TEST(ConfigResolverTest, RejectsUnknownKey) {
    test::TempConfigDir directory;
    const auto file = directory.write("shared.yaml", "camera:\n  unknown: 1\n");

    ConfigDocument document;
    document.add_layer("shared", file);

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    const param::ParamResult result = resolver.load(document, env, snapshot);

    ASSERT_FALSE(result.ok());
    EXPECT_EQ(result.errors().front().code, param::ParamErrorCode::kUnknownParam);
}

TEST(ConfigResolverTest, RejectsTypeMismatch) {
    test::TempConfigDir directory;
    const auto file = directory.write("shared.yaml", "camera:\n  width: wide\n");

    ConfigDocument document;
    document.add_layer("shared", file);

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    const param::ParamResult result = resolver.load(document, env, snapshot);

    ASSERT_FALSE(result.ok());
    EXPECT_EQ(result.errors().front().code, param::ParamErrorCode::kTypeMismatch);
}

TEST(ConfigResolverTest, RequiredLayerMissingFailsButOptionalLayerIsSkipped) {
    test::TempConfigDir directory;
    const auto missing = directory.path() / "missing.yaml";

    ConfigDocument required_document;
    required_document.add_layer("missing", missing, true);

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    EXPECT_FALSE(resolver.load(required_document, env, snapshot).ok());

    ConfigDocument optional_document;
    optional_document.add_layer("missing", missing, false);
    ConfigSnapshot optional_snapshot;
    EXPECT_TRUE(resolver.load(optional_document, env, optional_snapshot).ok());
    EXPECT_EQ(optional_snapshot.values.at("camera.width").as_int(), 640);
}

TEST(ConfigResolverTest, DetectsDuplicateFlatAndNestedKeys) {
    test::TempConfigDir directory;
    const auto file = directory.write("shared.yaml", "camera:\n  width: 640\ncamera.width: 1280\n");

    ConfigDocument document;
    document.add_layer("shared", file);

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    const param::ParamResult result = resolver.load(document, env, snapshot);

    ASSERT_FALSE(result.ok());
    bool found_duplicate = false;
    for (const auto& error : result.errors()) {
        if (error.code == param::ParamErrorCode::kDuplicateParam) {
            found_duplicate = true;
        }
    }
    EXPECT_TRUE(found_duplicate);
}

TEST(ConfigResolverTest, WidensIntToDouble) {
    test::TempConfigDir directory;
    const auto file = directory.write("shared.yaml", "camera:\n  exposure_us: 2000\n");

    ConfigDocument document;
    document.add_layer("shared", file);

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());

    EXPECT_EQ(snapshot.values.at("camera.exposure_us").type(), param::ParamType::kDouble);
    EXPECT_DOUBLE_EQ(snapshot.values.at("camera.exposure_us").as_double(), 2000.0);
}

TEST(ConfigResolverTest, RejectsUnrecognizedEnvironmentVariables) {
    test::TempConfigDir directory;
    const auto file = directory.write("shared.yaml", "camera:\n  width: 640\n");

    MapEnvProvider env;
    env.set("DIESEL_CAMRA_WIDTH", "1920"); // 拼写错误：schema 中没有 camra 分支。
    env.set("PATH", "/usr/bin");           // 无前缀，不属于本配置栈。

    ConfigDocument document;
    document.add_layer("shared", file);

    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    const param::ParamResult result = resolver.load(document, env, snapshot);

    ASSERT_FALSE(result.ok());
    ASSERT_EQ(result.errors().size(), 1u);
    EXPECT_EQ(result.errors().front().code, param::ParamErrorCode::kUnknownParam);
    EXPECT_NE(result.errors().front().message.find("DIESEL_CAMRA_WIDTH"), std::string::npos);
    EXPECT_NE(result.errors().front().message.find("not declared in schema"), std::string::npos);
}

TEST(ConfigResolverTest, AcceptsPrefixOnlyVariablesWithoutSuffix) {
    test::TempConfigDir directory;
    const auto file = directory.write("shared.yaml", "camera:\n  width: 640\n");

    MapEnvProvider env;
    // 只有前缀、没有后缀不是任何参数的环境变量名，不能报未知键。
    env.set("DIESEL_", "ignored");
    env.set("DIESEL_CAMERA_WIDTH", "1280");

    ConfigDocument document;
    document.add_layer("shared", file);

    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());
    EXPECT_EQ(snapshot.values.at("camera.width").as_int(), 1280);
}

TEST(ConfigResolverTest, RecordsSupersededSourcesAcrossFiles) {
    test::TempConfigDir directory;
    const auto top = directory.write("shared.yaml", "include: sub_edge.yaml\ncamera:\n  width: 640\n");
    directory.write("sub_edge.yaml", "camera:\n  width: 1280\n");

    ConfigDocument document;
    document.add_layer("shared", top);

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());

    // include 在前、正文在后：顶层文件的值最终生效，被覆盖者是被包含文件。
    EXPECT_EQ(snapshot.values.at("camera.width").as_int(), 640);
    ASSERT_EQ(snapshot.superseded.size(), 1u);
    EXPECT_EQ(snapshot.superseded.front().name, "camera.width");
    EXPECT_EQ(filename_of(&snapshot.superseded.front().source), "sub_edge.yaml");
    EXPECT_EQ(snapshot.superseded.front().layer, "shared");
}

TEST(ConfigResolverTest, DiagnosePolicyRejectsCrossFileRedefinition) {
    test::TempConfigDir directory;
    const auto top = directory.write("shared.yaml", "include: sub_edge.yaml\ncamera:\n  width: 640\n");
    directory.write("sub_edge.yaml", "camera:\n  width: 1280\n");

    ConfigDocument document;
    document.add_layer("shared", top);
    document.conflicts = ConflictPolicy::kDiagnose;

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    const param::ParamResult result = resolver.load(document, env, snapshot);

    ASSERT_FALSE(result.ok());
    bool found_duplicate = false;
    for (const auto& error : result.errors()) {
        if (error.code == param::ParamErrorCode::kDuplicateParam && error.name == "camera.width") {
            found_duplicate = true;
        }
    }
    EXPECT_TRUE(found_duplicate);
}

TEST(ConfigResolverTest, DiagnosePolicyAllowsCrossLayerOverride) {
    test::TempConfigDir directory;
    const auto shared = directory.write("shared.yaml", "camera:\n  width: 640\n");
    const auto robot = directory.write("robot.yaml", "camera:\n  width: 1280\n");

    ConfigDocument document;
    document.add_layer("shared", shared);
    document.add_layer("robot", robot, true);
    document.conflicts = ConflictPolicy::kDiagnose;

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());
    EXPECT_EQ(snapshot.values.at("camera.width").as_int(), 1280);
    EXPECT_EQ(snapshot.superseded.size(), 1u);
}

TEST(ConfigResolverTest, DiagnosePolicyDoesNotFlagDiamondInclude) {
    test::TempConfigDir directory;
    const auto top =
        directory.write("shared.yaml", "include:\n  - a.yaml\n  - b.yaml\n");
    directory.write("a.yaml", "include: common.yaml\n");
    directory.write("b.yaml", "include: common.yaml\n");
    directory.write("common.yaml", "lidar:\n  host_ip: \"10.0.0.2\"\n");

    ConfigDocument document;
    document.add_layer("shared", top);
    document.conflicts = ConflictPolicy::kDiagnose;

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    // 菱形共享的 common.yaml 用自己的值覆盖自己，不是跨文件重定义。
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());
    EXPECT_EQ(snapshot.values.at("lidar.host_ip").as_string(), "10.0.0.2");
}

TEST(ConfigResolverTest, DiagnosePolicyIgnoresNonConflictingSameFileKeys) {
    test::TempConfigDir directory;
    const auto top =
        directory.write("shared.yaml", "include: extra.yaml\ncamera:\n  width: 640\n");
    directory.write("extra.yaml", "lidar:\n  port: 57000\n");

    ConfigDocument document;
    document.add_layer("shared", top);
    document.conflicts = ConflictPolicy::kDiagnose;

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    // 同文件内重复键由文件级重复检查负责；kDiagnose 只针对跨文件重复，
    // 这里要求它不误报。
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());
    EXPECT_EQ(snapshot.values.at("lidar.port").as_int(), 57000);
}

TEST(ConfigResolverTest, ReportsAmbiguousEnvironmentVariable) {
    param::ParamSchema schema;
    EXPECT_TRUE(schema
                    .add(make_spec("a.b_c", param::ParamType::kInt, param::ParamValue(1)))
                    .ok());
    EXPECT_TRUE(schema
                    .add(make_spec("a_b.c", param::ParamType::kInt, param::ParamValue(2)))
                    .ok());

    test::TempConfigDir directory;
    const auto file = directory.write("shared.yaml", "a:\n  b_c: 5\n");

    MapEnvProvider env;
    env.set("DIESEL_A_B_C", "77");

    ConfigDocument document;
    document.add_layer("shared", file);

    const ConfigResolver resolver(schema);
    ConfigSnapshot snapshot;
    const param::ParamResult result = resolver.load(document, env, snapshot);

    ASSERT_FALSE(result.ok());
    ASSERT_EQ(result.errors().size(), 1u);
    EXPECT_EQ(result.errors().front().code, param::ParamErrorCode::kInvalidSchema);
    const std::string& message = result.errors().front().message;
    EXPECT_NE(message.find("DIESEL_A_B_C"), std::string::npos);
    EXPECT_NE(message.find("a.b_c"), std::string::npos);
    EXPECT_NE(message.find("a_b.c"), std::string::npos);
}

TEST(ConfigResolverTest, AmbiguousPairAcceptedWhenVariableAbsent) {
    param::ParamSchema schema;
    EXPECT_TRUE(schema
                    .add(make_spec("a.b_c", param::ParamType::kInt, param::ParamValue(1)))
                    .ok());
    EXPECT_TRUE(schema
                    .add(make_spec("a_b.c", param::ParamType::kInt, param::ParamValue(2)))
                    .ok());

    test::TempConfigDir directory;
    const auto file = directory.write("shared.yaml", "a:\n  b_c: 5\na_b:\n  c: 6\n");

    const MapEnvProvider env;
    ConfigDocument document;
    document.add_layer("shared", file);

    const ConfigResolver resolver(schema);
    ConfigSnapshot snapshot;
    // 未设置该变量时不构成歧义，两个参数各自从文件取值。
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());
    EXPECT_EQ(snapshot.values.at("a.b_c").as_int(), 5);
    EXPECT_EQ(snapshot.values.at("a_b.c").as_int(), 6);
}

TEST(ConfigResolverTest, RecordsEnvironmentOverridesInSuperseded) {
    test::TempConfigDir directory;
    const auto file = directory.write("shared.yaml", "camera:\n  width: 640\n");

    MapEnvProvider env;
    env.set("DIESEL_CAMERA_WIDTH", "1920");

    ConfigDocument document;
    document.add_layer("shared", file);

    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());

    ASSERT_EQ(snapshot.superseded.size(), 1u);
    EXPECT_EQ(snapshot.superseded.front().name, "camera.width");
    EXPECT_EQ(filename_of(&snapshot.superseded.front().source), "shared.yaml");
    EXPECT_EQ(snapshot.superseded.front().layer, "env:DIESEL_CAMERA_WIDTH");
}

TEST(ConfigResolverTest, RejectsIncludeChainsDeeperThanLimit) {
    test::TempConfigDir directory;
    // include 路径相对"当前文件所在目录"解析，因此链文件放在根目录。
    directory.write("f0.yaml", "include: f1.yaml\n");
    directory.write("f1.yaml", "include: f2.yaml\n");
    directory.write("f2.yaml", "include: f3.yaml\n");
    directory.write("f3.yaml", "camera:\n  width: 1280\n");

    ConfigDocument document;
    document.add_layer("deep", directory.path() / "f0.yaml");
    // 深度：f0=1、f1=2、f2=3、f3=4；上限 3 时在 f3 报错。
    document.max_include_depth = 3;

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    const param::ParamResult result = resolver.load(document, env, snapshot);

    ASSERT_FALSE(result.ok());
    bool found_source_failure = false;
    for (const auto& error : result.errors()) {
        if (error.code == param::ParamErrorCode::kSourceFailure) {
            found_source_failure = true;
            EXPECT_NE(error.message.find("include depth exceeds limit"), std::string::npos);
        }
    }
    EXPECT_TRUE(found_source_failure);
}

TEST(ConfigResolverTest, AcceptsIncludeChainWithinLimit) {
    test::TempConfigDir directory;
    directory.write("f0.yaml", "include: f1.yaml\n");
    directory.write("f1.yaml", "include: f2.yaml\n");
    directory.write("f2.yaml", "camera:\n  width: 1280\n");

    ConfigDocument document;
    document.add_layer("deep", directory.path() / "f0.yaml");
    document.max_include_depth = 3;

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    ASSERT_TRUE(resolver.load(document, env, snapshot).ok());
    EXPECT_EQ(snapshot.values.at("camera.width").as_int(), 1280);
}

TEST(ConfigResolverTest, DefaultDepthLimitRejectsSelfGrownChainWithoutCrashing) {
    test::TempConfigDir directory;
    // 1000 层链：远超默认上限 32，必须报错而不是递归到栈溢出。
    constexpr int kChainLength = 1000;
    for (int index = 0; index < kChainLength; ++index) {
        const std::string next = "f" + std::to_string(index + 1) + ".yaml";
        directory.write("f" + std::to_string(index) + ".yaml", "include: " + next + "\n");
    }
    directory.write("f" + std::to_string(kChainLength) + ".yaml", "camera:\n  width: 1\n");

    ConfigDocument document;
    document.add_layer("chain", directory.path() / "f0.yaml");

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    const param::ParamResult result = resolver.load(document, env, snapshot);

    ASSERT_FALSE(result.ok());
    EXPECT_EQ(result.errors().front().code, param::ParamErrorCode::kSourceFailure);
    EXPECT_NE(result.errors().front().message.find("include depth exceeds limit 32"),
              std::string::npos);
}

TEST(ConfigResolverTest, RejectsIncludeFilesBeyondLimit) {
    test::TempConfigDir directory;
    directory.write("f0.yaml", "include:\n  - f1.yaml\n  - f2.yaml\n");
    directory.write("f1.yaml", "camera:\n  width: 640\n");
    directory.write("f2.yaml", "camera:\n  width: 1280\n");

    ConfigDocument document;
    document.add_layer("wide", directory.path() / "f0.yaml");
    // f0 占 1 个名额；上限 2 时 f2 超限。
    document.max_include_files = 2;

    const MapEnvProvider env;
    const ConfigResolver resolver(make_schema());
    ConfigSnapshot snapshot;
    const param::ParamResult result = resolver.load(document, env, snapshot);

    ASSERT_FALSE(result.ok());
    bool found_source_failure = false;
    for (const auto& error : result.errors()) {
        if (error.code == param::ParamErrorCode::kSourceFailure) {
            found_source_failure = true;
            EXPECT_NE(error.message.find("include file count exceeds limit"), std::string::npos);
        }
    }
    EXPECT_TRUE(found_source_failure);
}

TEST(ConfigToolTest, ValidateReturnsSnapshot) {
    test::TempConfigDir directory;
    const auto file = directory.write("shared.yaml", "camera:\n  width: 1280\n");

    ConfigDocument document;
    document.add_layer("shared", file);

    const MapEnvProvider env;
    const auto validation = ConfigTool::validate(make_schema(), document, env);

    ASSERT_TRUE(validation.result.ok());
    EXPECT_EQ(validation.snapshot.values.at("camera.width").as_int(), 1280);
}

} // namespace
} // namespace diesel::platform::config
