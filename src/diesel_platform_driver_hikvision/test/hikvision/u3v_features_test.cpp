#include <gtest/gtest.h>

#include <string>

#include "hikvision/u3v/features.hpp"
#include "hikvision/u3v/xml.hpp"

namespace diesel::platform::driver::hikvision::u3v {
namespace {

const char kFeatureXml[] = R"(<?xml version="1.0" encoding="utf-8"?>
<RegisterDescription ModelName="TestCam" Vendor="Hikrobot" ToolTip="unit test">
  <!-- 地址链：寄存器基址 + IntSwissKnife 偏移 -->
  <Integer Name="RegionSelector_Int">
    <Value>2</Value>
    <Min>0</Min>
    <Max>7</Max>
  </Integer>
  <IntReg Name="WidthBase">
    <Address>0x800</Address>
    <Length>4</Length>
    <AccessMode>RW</AccessMode>
  </IntReg>
  <IntSwissKnife Name="WidthOffset">
    <pVariable Name="INDEX">RegionSelector_Int</pVariable>
    <Formula>INDEX * 4</Formula>
  </IntSwissKnife>
  <IntReg Name="Width">
    <pAddress>WidthBase</pAddress>
    <pAddress>WidthOffset</pAddress>
    <Length>4</Length>
    <AccessMode>RW</AccessMode>
  </IntReg>

  <IntReg Name="PixelFormat_Reg">
    <Address>0x200</Address>
    <Length>4</Length>
    <AccessMode>RW</AccessMode>
  </IntReg>
  <Enumeration Name="PixelFormat">
    <DisplayName>Pixel Format</DisplayName>
    <ImposedAccessMode>RW</ImposedAccessMode>
    <pValue>PixelFormat_Reg</pValue>
    <EnumEntry Name="Mono8"><Value>0x01080001</Value></EnumEntry>
    <EnumEntry Name="BayerRG8"><Value>0x01080009</Value></EnumEntry>
  </Enumeration>

  <Converter Name="GainAbsVal_Float">
    <pVariable Name="OFFSET">GainValOffset</pVariable>
    <FormulaTo>FROM / 0.0359 + OFFSET</FormulaTo>
    <FormulaFrom>(0.0359 * (TO - OFFSET))</FormulaFrom>
    <pValue>Gain_Int</pValue>
  </Converter>
  <Integer Name="GainValOffset">
    <Value>64</Value>
  </Integer>
  <Integer Name="Gain_Int">
    <pValue>GainAbsVal_Reg</pValue>
    <pMin>GainAbsMinInq_Reg</pMin>
    <pMax>GainAbsMaxInq_Reg</pMax>
  </Integer>
  <IntReg Name="GainAbsVal_Reg">
    <Address>0x300</Address>
    <Length>4</Length>
    <AccessMode>RW</AccessMode>
    <Sign>Signed</Sign>
  </IntReg>
  <IntReg Name="GainAbsMinInq_Reg">
    <Address>0x310</Address>
    <Length>4</Length>
    <AccessMode>RO</AccessMode>
    <Sign>Unsigned</Sign>
  </IntReg>
  <IntReg Name="GainAbsMaxInq_Reg">
    <Address>0x314</Address>
    <Length>4</Length>
    <AccessMode>RO</AccessMode>
    <Sign>Unsigned</Sign>
  </IntReg>
  <Float Name="Gain">
    <DisplayName>Gain</DisplayName>
    <Unit>dB</Unit>
    <ImposedAccessMode>RW</ImposedAccessMode>
    <pValue>GainAbsVal_Float</pValue>
  </Float>

  <Converter Name="ExposureTimeUs_Float">
    <FormulaTo>FROM * 1</FormulaTo>
    <FormulaFrom>TO / 1</FormulaFrom>
    <pValue>ExposureTime_Int</pValue>
  </Converter>
  <Integer Name="ExposureTime_Int">
    <pValue>ExposureTime_Reg</pValue>
    <pMin>ExposureTimeMinInq_Reg</pMin>
    <pMax>ExposureTimeMaxInq_Reg</pMax>
  </Integer>
  <IntReg Name="ExposureTime_Reg">
    <Address>0x500</Address>
    <Length>4</Length>
    <AccessMode>RW</AccessMode>
  </IntReg>
  <IntReg Name="ExposureTimeMinInq_Reg">
    <Address>0x510</Address>
    <Length>4</Length>
    <AccessMode>RO</AccessMode>
  </IntReg>
  <IntReg Name="ExposureTimeMaxInq_Reg">
    <Address>0x514</Address>
    <Length>4</Length>
    <AccessMode>RO</AccessMode>
  </IntReg>
  <Float Name="ExposureTime">
    <DisplayName>Exposure Time</DisplayName>
    <Unit>us</Unit>
    <ImposedAccessMode>RW</ImposedAccessMode>
    <pValue>ExposureTimeUs_Float</pValue>
  </Float>

  <Converter Name="AcqFrameRateCtrlVal_Float">
    <pVariable Name="FPSUNIT">FpsUnit_Reg</pVariable>
    <FormulaTo>FROM * FPSUNIT</FormulaTo>
    <FormulaFrom>TO / FPSUNIT</FormulaFrom>
    <pValue>AcquisitionFrameRate_Reg</pValue>
  </Converter>
  <MaskedIntReg Name="AcquisitionFrameRate_Reg">
    <Address>0x900</Address>
    <Length>4</Length>
    <AccessMode>RW</AccessMode>
    <LSB>0</LSB>
    <MSB>29</MSB>
  </MaskedIntReg>
  <IntReg Name="FpsUnit_Reg">
    <Address>0xA00</Address>
    <Length>4</Length>
    <AccessMode>RO</AccessMode>
    <Sign>Unsigned</Sign>
  </IntReg>
  <Float Name="AcquisitionFrameRate">
    <DisplayName>Acquisition Frame Rate</DisplayName>
    <Unit>Fps</Unit>
    <ImposedAccessMode>RW</ImposedAccessMode>
    <pValue>AcqFrameRateCtrlVal_Float</pValue>
  </Float>

  <IntReg Name="Enable_Reg">
    <Address>0x700</Address>
    <Length>4</Length>
    <AccessMode>RW</AccessMode>
  </IntReg>
  <Boolean Name="AcquisitionFrameRateEnable">
    <DisplayName>Frame Rate Enable</DisplayName>
    <ImposedAccessMode>RW</ImposedAccessMode>
    <pValue>Enable_Reg</pValue>
  </Boolean>

  <StringReg Name="DeviceUserID_Reg">
    <Address>0xB00</Address>
    <Length>8</Length>
    <AccessMode>RW</AccessMode>
  </StringReg>
  <String Name="DeviceUserID">
    <DisplayName>Device User ID</DisplayName>
    <ImposedAccessMode>RW</ImposedAccessMode>
    <pValue>DeviceUserID_Reg</pValue>
  </String>

  <FloatReg Name="Temperature">
    <DisplayName>Temperature</DisplayName>
    <Address>0xC00</Address>
    <Length>4</Length>
    <AccessMode>RO</AccessMode>
  </FloatReg>

  <IntReg Name="TriggerCmd_Reg">
    <Address>0x600</Address>
    <Length>4</Length>
    <AccessMode>WO</AccessMode>
  </IntReg>
  <Command Name="TriggerSoftware">
    <DisplayName>Trigger Software</DisplayName>
    <ImposedAccessMode>WO</ImposedAccessMode>
    <pCommandValue>TriggerCmd_Reg</pCommandValue>
    <CommandValue>1</CommandValue>
  </Command>

  <IntReg Name="ReadOnly_Reg">
    <Address>0xD00</Address>
    <Length>4</Length>
    <AccessMode>RO</AccessMode>
  </IntReg>
</RegisterDescription>)";

class u3vFeaturesTest : public ::testing::Test {
  protected:
    void SetUp() override {
        auto document = parse_xml(kFeatureXml);
        ASSERT_TRUE(document.ok()) << document.error().message;
        auto parsed = build_feature_model(document.value());
        ASSERT_TRUE(parsed.ok()) << parsed.error().message;
        model = std::move(parsed.value());
    }

    FeatureModel model;
};

TEST_F(u3vFeaturesTest, ModelsDeviceMetadataAndNodeCount) {
    EXPECT_EQ(model.device_model, "TestCam");
    EXPECT_FALSE(model.nodes.empty());
    EXPECT_GE(model.nodes.size(), 10U);
}

TEST_F(u3vFeaturesTest, ResolvesRegisterAddressChainWithSwissKnifeOffset) {
    const NodeModel* width = model.find("Width");
    ASSERT_NE(width, nullptr);
    EXPECT_TRUE(width->address_known);
    EXPECT_EQ(width->address, 0x808U); // 0x800 + RegionSelector_Int(2) * 4
    EXPECT_EQ(width->length, 4U);
    EXPECT_EQ(width->register_type, RegisterType::kInteger);
    EXPECT_TRUE(width->readable);
    EXPECT_TRUE(width->writable);
}

TEST_F(u3vFeaturesTest, ModelsEnumerationEntriesAndDisplayName) {
    const NodeModel* pixel_format = model.find("PixelFormat");
    ASSERT_NE(pixel_format, nullptr);
    EXPECT_EQ(pixel_format->kind, NodeKind::kEnumeration);
    EXPECT_EQ(pixel_format->display_name, "Pixel Format");
    ASSERT_EQ(pixel_format->enum_entries.size(), 2U);
    const EnumEntry* mono = pixel_format->find_enum("Mono8");
    ASSERT_NE(mono, nullptr);
    EXPECT_EQ(mono->value, 0x01080001);
    const EnumEntry* bayer = pixel_format->find_enum(std::int64_t{0x01080009});
    ASSERT_NE(bayer, nullptr);
    EXPECT_EQ(bayer->name, "BayerRG8");
    EXPECT_TRUE(pixel_format->readable);
    EXPECT_TRUE(pixel_format->writable);
}

TEST_F(u3vFeaturesTest, ModelsGainConversionAndClampRegisters) {
    const NodeModel* gain = model.find("Gain");
    ASSERT_NE(gain, nullptr);
    EXPECT_EQ(gain->kind, NodeKind::kFloat);
    EXPECT_EQ(gain->unit, "dB");
    EXPECT_EQ(gain->conversion, NodeConversion::kGainDecibel);
    EXPECT_TRUE(gain->address_known);
    EXPECT_EQ(gain->address, 0x300U);
    EXPECT_TRUE(gain->is_signed);
    EXPECT_TRUE(gain->min_register_known);
    EXPECT_EQ(gain->min_register_address, 0x310U);
    EXPECT_TRUE(gain->max_register_known);
    EXPECT_EQ(gain->max_register_address, 0x314U);
    // 斜率/偏移必须来自 XML 公式与 GainValOffset 常量，而不是 .cpp 里的常数。
    EXPECT_TRUE(gain->gain_params_known);
    EXPECT_NEAR(gain->gain_slope, 0.0359, 1e-12);
    EXPECT_NEAR(gain->gain_offset, 64.0, 1e-12);
    EXPECT_TRUE(gain->conversion_error.empty());
}

TEST_F(u3vFeaturesTest, ModelsExposureTimeAsFloatOverInteger) {
    const NodeModel* exposure = model.find("ExposureTime");
    ASSERT_NE(exposure, nullptr);
    EXPECT_EQ(exposure->kind, NodeKind::kFloat);
    EXPECT_EQ(exposure->conversion, NodeConversion::kNone);
    EXPECT_EQ(exposure->register_type, RegisterType::kInteger);
    EXPECT_EQ(exposure->address, 0x500U);
    EXPECT_EQ(exposure->unit, "us");
}

TEST_F(u3vFeaturesTest, ModelsFrameRateWithFpsUnitAndMask) {
    const NodeModel* rate = model.find("AcquisitionFrameRate");
    ASSERT_NE(rate, nullptr);
    EXPECT_EQ(rate->kind, NodeKind::kFloat);
    EXPECT_EQ(rate->conversion, NodeConversion::kFrameRateHertz);
    EXPECT_TRUE(rate->scale_register_known);
    EXPECT_EQ(rate->scale_register_address, 0xA00U);
    EXPECT_EQ(rate->scale_register, "FpsUnit_Reg");
    EXPECT_EQ(rate->scale_register_length, 4U);
    EXPECT_FALSE(rate->frame_rate_fixed_scale_known);
    EXPECT_TRUE(rate->conversion_error.empty());
    EXPECT_TRUE(rate->masked);
    EXPECT_EQ(rate->mask_lsb, 0);
    EXPECT_EQ(rate->mask_msb, 29);
}

TEST_F(u3vFeaturesTest, ModelsBooleanStringCommandAndFloatRegister) {
    const NodeModel* enable = model.find("AcquisitionFrameRateEnable");
    ASSERT_NE(enable, nullptr);
    EXPECT_EQ(enable->kind, NodeKind::kBoolean);
    EXPECT_EQ(enable->address, 0x700U);

    const NodeModel* user_id = model.find("DeviceUserID");
    ASSERT_NE(user_id, nullptr);
    EXPECT_EQ(user_id->kind, NodeKind::kString);
    EXPECT_EQ(user_id->register_type, RegisterType::kString);
    EXPECT_EQ(user_id->address, 0xB00U);
    EXPECT_EQ(user_id->length, 8U);

    const NodeModel* temperature = model.find("Temperature");
    ASSERT_NE(temperature, nullptr);
    EXPECT_EQ(temperature->kind, NodeKind::kFloat);
    EXPECT_EQ(temperature->register_type, RegisterType::kFloat);
    EXPECT_FALSE(temperature->writable);

    const NodeModel* trigger = model.find("TriggerSoftware");
    ASSERT_NE(trigger, nullptr);
    EXPECT_EQ(trigger->kind, NodeKind::kCommand);
    EXPECT_EQ(trigger->address, 0x600U);
    EXPECT_EQ(trigger->command_value, 1);
    EXPECT_TRUE(trigger->writable);
}

TEST_F(u3vFeaturesTest, ModelsConstantAndReadOnlyNodes) {
    const NodeModel* offset = model.find("GainValOffset");
    ASSERT_NE(offset, nullptr);
    EXPECT_TRUE(offset->has_constant);
    EXPECT_EQ(offset->constant, 64);

    const NodeModel* read_only = model.find("ReadOnly_Reg");
    ASSERT_NE(read_only, nullptr);
    EXPECT_TRUE(read_only->readable);
    EXPECT_FALSE(read_only->writable);
}

TEST_F(u3vFeaturesTest, RejectsNonRegisterDescriptionRoot) {
    auto document = parse_xml("<Root><IntReg Name=\"X\"/></Root>");
    ASSERT_TRUE(document.ok()) << document.error().message;
    auto model_result = build_feature_model(document.value());
    EXPECT_FALSE(model_result.ok());
    EXPECT_NE(model_result.error().message.find("RegisterDescription"), std::string::npos);
}

namespace {

std::string substitute(std::string text, const std::string& token, const std::string& value) {
    std::size_t position = 0;
    while ((position = text.find(token, position)) != std::string::npos) {
        text.replace(position, token.size(), value);
        position += value.size();
    }
    return text;
}

std::string make_gain_xml(const std::string& slope, const std::string& offset) {
    std::string xml = R"(<?xml version="1.0" encoding="utf-8"?>
<RegisterDescription ModelName="GainCam">
  <Converter Name="GainAbsVal_Float">
    <pVariable Name="OFFSET">GainValOffset</pVariable>
    <FormulaTo>FROM / @SLOPE@ + OFFSET</FormulaTo>
    <FormulaFrom>(@SLOPE@ * (TO - OFFSET))</FormulaFrom>
    <pValue>Gain_Int</pValue>
  </Converter>
  <Integer Name="GainValOffset"><Value>@OFFSET@</Value></Integer>
  <Integer Name="Gain_Int"><pValue>GainAbsVal_Reg</pValue></Integer>
  <IntReg Name="GainAbsVal_Reg">
    <Address>0x300</Address><Length>4</Length><AccessMode>RW</AccessMode>
  </IntReg>
  <Float Name="Gain"><Unit>dB</Unit><ImposedAccessMode>RW</ImposedAccessMode>
    <pValue>GainAbsVal_Float</pValue>
  </Float>
</RegisterDescription>)";
    xml = substitute(std::move(xml), "@SLOPE@", slope);
    return substitute(std::move(xml), "@OFFSET@", offset);
}

} // namespace

TEST(u3vFeaturesFormulaTest, GainParametersFollowXmlFormula) {
    auto document = parse_xml(make_gain_xml("0.1", "32"));
    ASSERT_TRUE(document.ok()) << document.error().message;
    auto parsed = build_feature_model(document.value());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    const NodeModel* gain = parsed.value().find("Gain");
    ASSERT_NE(gain, nullptr);
    EXPECT_EQ(gain->conversion, NodeConversion::kGainDecibel);
    EXPECT_TRUE(gain->gain_params_known);
    EXPECT_NEAR(gain->gain_slope, 0.1, 1e-12);
    EXPECT_NEAR(gain->gain_offset, 32.0, 1e-12);
}

TEST(u3vFeaturesFormulaTest, GainWithoutFormulaIsFlaggedNotDefaulted) {
    const char* xml = R"(<?xml version="1.0" encoding="utf-8"?>
<RegisterDescription ModelName="NoFormulaCam">
  <IntReg Name="GainAbsVal_Reg">
    <Address>0x300</Address><Length>4</Length><AccessMode>RW</AccessMode>
  </IntReg>
  <Float Name="Gain"><Unit>dB</Unit><ImposedAccessMode>RW</ImposedAccessMode>
    <pValue>GainAbsVal_Reg</pValue>
  </Float>
</RegisterDescription>)";
    auto document = parse_xml(xml);
    ASSERT_TRUE(document.ok()) << document.error().message;
    auto parsed = build_feature_model(document.value());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    const NodeModel* gain = parsed.value().find("Gain");
    ASSERT_NE(gain, nullptr);
    EXPECT_EQ(gain->conversion, NodeConversion::kNone);
    EXPECT_FALSE(gain->gain_params_known);
    EXPECT_FALSE(gain->conversion_error.empty());
    ASSERT_FALSE(parsed.value().warnings.empty());
    EXPECT_NE(parsed.value().warnings.front().find("Gain"), std::string::npos);
}

TEST(u3vFeaturesFormulaTest, FixedFrameRateScaleIsParsedFromFormula) {
    const char* xml = R"(<?xml version="1.0" encoding="utf-8"?>
<RegisterDescription ModelName="FpsCam">
  <Converter Name="FpsConv">
    <FormulaTo>FROM * 1000</FormulaTo>
    <FormulaFrom>TO / 1000</FormulaFrom>
    <pValue>FpsReg</pValue>
  </Converter>
  <IntReg Name="FpsReg">
    <Address>0x900</Address><Length>4</Length><AccessMode>RW</AccessMode><Sign>Unsigned</Sign>
  </IntReg>
  <Float Name="AcquisitionFrameRate">
    <Unit>Fps</Unit><ImposedAccessMode>RW</ImposedAccessMode><pValue>FpsConv</pValue>
  </Float>
</RegisterDescription>)";
    auto document = parse_xml(xml);
    ASSERT_TRUE(document.ok()) << document.error().message;
    auto parsed = build_feature_model(document.value());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    const NodeModel* rate = parsed.value().find("AcquisitionFrameRate");
    ASSERT_NE(rate, nullptr);
    EXPECT_EQ(rate->conversion, NodeConversion::kFrameRateHertz);
    EXPECT_TRUE(rate->frame_rate_fixed_scale_known);
    EXPECT_NEAR(rate->frame_rate_fixed_scale, 1000.0, 1e-12);
    EXPECT_FALSE(rate->scale_register_known);
}

TEST(u3vFeaturesWarningTest, KeepsOverflowSummaryWhenMoreThanCapWarnings) {
    std::string xml = R"(<?xml version="1.0" encoding="utf-8"?><RegisterDescription>
  <IntReg Name="Keep"><Address>0x100</Address><Length>4</Length><AccessMode>RO</AccessMode></IntReg>)";
    for (int index = 0; index < 70; ++index) {
        // 有名字但缺 pValue 的节点，每个产生一条告警。
        xml += "<Integer Name=\"W" + std::to_string(index) + "\"></Integer>";
    }
    xml += "</RegisterDescription>";
    auto document = parse_xml(xml);
    ASSERT_TRUE(document.ok()) << document.error().message;
    auto parsed = build_feature_model(document.value());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    // 64 条正文 + 1 条溢出汇总；汇总不能被 std::move(warnings_) 覆盖掉。
    ASSERT_EQ(parsed.value().warnings.size(), 65U);
    EXPECT_NE(parsed.value().warnings.back().find("另有 6 条"), std::string::npos);
}

namespace {

FeatureModel build_model_or_fail(const char* xml) {
    auto document = parse_xml(xml);
    EXPECT_TRUE(document.ok()) << document.error().message;
    if (!document.ok()) {
        return {};
    }
    auto parsed = build_feature_model(document.value());
    EXPECT_TRUE(parsed.ok()) << parsed.error().message;
    if (!parsed.ok()) {
        return {};
    }
    return std::move(parsed.value());
}

bool has_warning(const FeatureModel& model, const std::string& needle) {
    for (const auto& warning : model.warnings) {
        if (warning.find(needle) != std::string::npos) {
            return true;
        }
    }
    return false;
}

} // namespace

TEST(u3vFeaturesFormulaTest, SignedOverflowWrapsToTwosComplementInsteadOfUndefinedBehavior) {
    // 这三个公式在 C++ 里都是未定义行为；GenICam 语义下按二补码 64 位回绕。
    const char* xml = R"(<?xml version="1.0" encoding="utf-8"?>
<RegisterDescription ModelName="WrapCam">
  <IntSwissKnife Name="AddOverflow"><Formula>9223372036854775807 + 1</Formula></IntSwissKnife>
  <IntSwissKnife Name="DivOverflow"><Formula>(-9223372036854775807 - 1) / -1</Formula></IntSwissKnife>
  <IntSwissKnife Name="MulOverflow"><Formula>9223372036854775807 * 2</Formula></IntSwissKnife>
  <IntReg Name="AddOverflow_Reg"><pAddress>AddOverflow</pAddress></IntReg>
  <IntReg Name="DivOverflow_Reg"><pAddress>DivOverflow</pAddress></IntReg>
  <IntReg Name="MulOverflow_Reg"><pAddress>MulOverflow</pAddress></IntReg>
</RegisterDescription>)";
    FeatureModel model = build_model_or_fail(xml);

    const NodeModel* add = model.find("AddOverflow_Reg");
    ASSERT_NE(add, nullptr);
    EXPECT_TRUE(add->address_known);
    EXPECT_EQ(add->address, 0x8000000000000000ULL); // INT64_MAX + 1 → INT64_MIN

    const NodeModel* div = model.find("DivOverflow_Reg");
    ASSERT_NE(div, nullptr);
    EXPECT_TRUE(div->address_known);
    EXPECT_EQ(div->address, 0x8000000000000000ULL); // INT64_MIN / -1 → INT64_MIN

    const NodeModel* mul = model.find("MulOverflow_Reg");
    ASSERT_NE(mul, nullptr);
    EXPECT_TRUE(mul->address_known);
    EXPECT_EQ(mul->address, 0xFFFFFFFFFFFFFFFEULL); // INT64_MAX * 2 → -2

    EXPECT_FALSE(has_warning(model, "无法解析"));
}

TEST(u3vFeaturesFormulaTest, RejectsDivisionByZeroAndOutOfRangeShiftWithoutCrash) {
    const char* xml = R"(<?xml version="1.0" encoding="utf-8"?>
<RegisterDescription ModelName="BadMathCam">
  <IntSwissKnife Name="DivZero"><Formula>1 / 0</Formula></IntSwissKnife>
  <IntSwissKnife Name="ModZero"><Formula>1 % 0</Formula></IntSwissKnife>
  <IntSwissKnife Name="ShiftTooLarge"><Formula>1 &lt;&lt; 64</Formula></IntSwissKnife>
  <IntSwissKnife Name="ShiftNegative"><Formula>1 &lt;&lt; -1</Formula></IntSwissKnife>
  <IntReg Name="DivZero_Reg"><pAddress>DivZero</pAddress></IntReg>
  <IntReg Name="ModZero_Reg"><pAddress>ModZero</pAddress></IntReg>
  <IntReg Name="ShiftTooLarge_Reg"><pAddress>ShiftTooLarge</pAddress></IntReg>
  <IntReg Name="ShiftNegative_Reg"><pAddress>ShiftNegative</pAddress></IntReg>
</RegisterDescription>)";
    FeatureModel model = build_model_or_fail(xml);

    for (const char* name :
         {"DivZero_Reg", "ModZero_Reg", "ShiftTooLarge_Reg", "ShiftNegative_Reg"}) {
        const NodeModel* node = model.find(name);
        ASSERT_NE(node, nullptr) << name;
        EXPECT_FALSE(node->address_known) << name;
    }
    EXPECT_TRUE(has_warning(model, "除以 0"));
    EXPECT_TRUE(has_warning(model, "取模 0"));
    EXPECT_TRUE(has_warning(model, "位移量超出 0..63"));
}

TEST(u3vFeaturesFormulaTest, ArithmeticRightShiftSignExtends) {
    const char* xml = R"(<?xml version="1.0" encoding="utf-8"?>
<RegisterDescription ModelName="ShiftCam">
  <IntSwissKnife Name="Shift"><Formula>(-16) >> 2</Formula></IntSwissKnife>
  <IntReg Name="Shift_Reg"><pAddress>Shift</pAddress></IntReg>
</RegisterDescription>)";
    FeatureModel model = build_model_or_fail(xml);
    const NodeModel* shifted = model.find("Shift_Reg");
    ASSERT_NE(shifted, nullptr);
    EXPECT_TRUE(shifted->address_known);
    EXPECT_EQ(shifted->address, 0xFFFFFFFFFFFFFFFCULL); // -16 >> 2 == -4（符号扩展）
}

} // namespace
} // namespace diesel::platform::driver::hikvision::u3v
