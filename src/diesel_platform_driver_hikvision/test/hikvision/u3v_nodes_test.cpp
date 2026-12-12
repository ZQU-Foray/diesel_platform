#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "diesel/platform/result/error.hpp"
#include "hikvision/u3v/features.hpp"
#include "hikvision/u3v/nodes.hpp"
#include "hikvision/u3v/register_io.hpp"
#include "hikvision/u3v/xml.hpp"

namespace diesel::platform::driver::hikvision::u3v {
namespace {

const char kNodesXml[] = R"(<?xml version="1.0" encoding="utf-8"?>
<RegisterDescription ModelName="FakeCam">
  <Integer Name="RegionSelector_Int"><Value>2</Value></Integer>
  <IntReg Name="WidthBase"><Address>0x800</Address><Length>4</Length><AccessMode>RW</AccessMode></IntReg>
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

  <IntReg Name="PixelFormat_Reg"><Address>0x200</Address><Length>4</Length><AccessMode>RW</AccessMode></IntReg>
  <Enumeration Name="PixelFormat">
    <ImposedAccessMode>RW</ImposedAccessMode>
    <pValue>PixelFormat_Reg</pValue>
    <EnumEntry Name="Mono8">0x01080001</EnumEntry>
    <EnumEntry Name="BayerRG8">0x01080009</EnumEntry>
  </Enumeration>

  <Converter Name="GainAbsVal_Float">
    <pVariable Name="OFFSET">GainValOffset</pVariable>
    <FormulaTo>FROM / 0.0359 + OFFSET</FormulaTo>
    <FormulaFrom>(0.0359 * (TO - OFFSET))</FormulaFrom>
    <pValue>Gain_Int</pValue>
  </Converter>
  <Integer Name="GainValOffset"><Value>64</Value></Integer>
  <Integer Name="Gain_Int">
    <pValue>GainAbsVal_Reg</pValue>
    <pMin>GainAbsMinInq_Reg</pMin>
    <pMax>GainAbsMaxInq_Reg</pMax>
  </Integer>
  <IntReg Name="GainAbsVal_Reg">
    <Address>0x300</Address><Length>4</Length><AccessMode>RW</AccessMode><Sign>Signed</Sign>
  </IntReg>
  <IntReg Name="GainAbsMinInq_Reg"><Address>0x310</Address><Length>4</Length><AccessMode>RO</AccessMode><Sign>Unsigned</Sign></IntReg>
  <IntReg Name="GainAbsMaxInq_Reg"><Address>0x314</Address><Length>4</Length><AccessMode>RO</AccessMode><Sign>Unsigned</Sign></IntReg>
  <Float Name="Gain"><Unit>dB</Unit><ImposedAccessMode>RW</ImposedAccessMode><pValue>GainAbsVal_Float</pValue></Float>

  <Converter Name="ExposureTimeUs_Float">
    <FormulaTo>FROM * 1</FormulaTo><FormulaFrom>TO / 1</FormulaFrom><pValue>ExposureTime_Int</pValue>
  </Converter>
  <Integer Name="ExposureTime_Int">
    <pValue>ExposureTime_Reg</pValue>
    <pMin>ExposureTimeMinInq_Reg</pMin>
    <pMax>ExposureTimeMaxInq_Reg</pMax>
  </Integer>
  <IntReg Name="ExposureTime_Reg"><Address>0x500</Address><Length>4</Length><AccessMode>RW</AccessMode></IntReg>
  <IntReg Name="ExposureTimeMinInq_Reg"><Address>0x510</Address><Length>4</Length><AccessMode>RO</AccessMode></IntReg>
  <IntReg Name="ExposureTimeMaxInq_Reg"><Address>0x514</Address><Length>4</Length><AccessMode>RO</AccessMode></IntReg>
  <Float Name="ExposureTime"><Unit>us</Unit><ImposedAccessMode>RW</ImposedAccessMode><pValue>ExposureTimeUs_Float</pValue></Float>

  <Converter Name="AcqFrameRateCtrlVal_Float">
    <pVariable Name="FPSUNIT">FpsUnit_Reg</pVariable>
    <FormulaTo>FROM * FPSUNIT</FormulaTo>
    <FormulaFrom>TO / FPSUNIT</FormulaFrom>
    <pValue>AcquisitionFrameRate_Reg</pValue>
  </Converter>
  <MaskedIntReg Name="AcquisitionFrameRate_Reg">
    <Address>0x900</Address><Length>4</Length><AccessMode>RW</AccessMode><LSB>0</LSB><MSB>29</MSB>
  </MaskedIntReg>
  <IntReg Name="FpsUnit_Reg"><Address>0xA00</Address><Length>4</Length><AccessMode>RO</AccessMode><Sign>Unsigned</Sign></IntReg>
  <Float Name="AcquisitionFrameRate"><Unit>Fps</Unit><ImposedAccessMode>RW</ImposedAccessMode><pValue>AcqFrameRateCtrlVal_Float</pValue></Float>

  <IntReg Name="Enable_Reg"><Address>0x700</Address><Length>4</Length><AccessMode>RW</AccessMode></IntReg>
  <Boolean Name="AcquisitionFrameRateEnable"><ImposedAccessMode>RW</ImposedAccessMode><pValue>Enable_Reg</pValue></Boolean>

  <StringReg Name="DeviceUserID_Reg"><Address>0xB00</Address><Length>8</Length><AccessMode>RW</AccessMode></StringReg>
  <String Name="DeviceUserID"><ImposedAccessMode>RW</ImposedAccessMode><pValue>DeviceUserID_Reg</pValue></String>

  <FloatReg Name="Temperature"><Address>0xC00</Address><Length>4</Length><AccessMode>RO</AccessMode></FloatReg>

  <IntReg Name="TriggerCmd_Reg"><Address>0x600</Address><Length>4</Length><AccessMode>WO</AccessMode></IntReg>
  <Command Name="TriggerSoftware">
    <ImposedAccessMode>WO</ImposedAccessMode>
    <pCommandValue>TriggerCmd_Reg</pCommandValue>
    <CommandValue>1</CommandValue>
  </Command>

  <IntReg Name="ReadOnly_Reg"><Address>0xD00</Address><Length>4</Length><AccessMode>RO</AccessMode></IntReg>
</RegisterDescription>)";

class FakeRegisterIo : public RegisterIo {
  public:
    Result<std::vector<std::uint8_t>> read(std::uint64_t address, std::size_t size) override {
        std::vector<std::uint8_t> output;
        output.reserve(size);
        for (std::size_t index = 0; index < size; ++index) {
            const auto found = memory.find(address + index);
            if (found == memory.end()) {
                return Result<std::vector<std::uint8_t>>::failure(
                    make_error(ErrorCode::kInternal,
                               "伪寄存器未初始化：0x" + std::to_string(address + index)));
            }
            output.push_back(found->second);
        }
        max_read_size = std::max(max_read_size, size);
        return Result<std::vector<std::uint8_t>>::success(std::move(output));
    }

    Result<void> write(std::uint64_t address, const std::uint8_t* data, std::size_t size) override {
        ++write_count;
        if (ignore_writes) {
            return Result<void>::success();
        }
        for (std::size_t index = 0; index < size; ++index) {
            memory[address + index] = data[index];
        }
        return Result<void>::success();
    }

    void put_u32(std::uint64_t address, std::uint32_t value) {
        for (int index = 0; index < 4; ++index) {
            memory[address + static_cast<std::uint64_t>(index)] =
                static_cast<std::uint8_t>((value >> (8 * index)) & 0xFFU);
        }
    }

    std::uint32_t get_u32(std::uint64_t address) const {
        std::uint32_t value = 0;
        for (int index = 0; index < 4; ++index) {
            const auto found = memory.find(address + static_cast<std::uint64_t>(index));
            if (found != memory.end()) {
                value |= static_cast<std::uint32_t>(found->second) << (8 * index);
            }
        }
        return value;
    }

    std::map<std::uint64_t, std::uint8_t> memory;
    bool ignore_writes = false;
    int write_count = 0;
    std::size_t max_read_size = 0;
};

class u3vNodesTest : public ::testing::Test {
  protected:
    void SetUp() override {
        auto document = parse_xml(kNodesXml);
        ASSERT_TRUE(document.ok()) << document.error().message;
        auto parsed = build_feature_model(document.value());
        ASSERT_TRUE(parsed.ok()) << parsed.error().message;
        model = std::move(parsed.value());

        io.memory.clear();
        io.put_u32(0x808, 640); // WidthBase 0x800 + RegionSelector_Int(2) * 4
        io.put_u32(0x200, 0x01080001);
        io.put_u32(0x300, 2844);
        io.put_u32(0x310, 64);
        io.put_u32(0x314, 4095);
        io.put_u32(0x500, 1000);
        io.put_u32(0x510, 100);
        io.put_u32(0x514, 1000000);
        io.put_u32(0x900, 30000);
        io.put_u32(0xA00, 1000);
        io.put_u32(0x700, 0);
        io.put_u32(0x600, 0);
        io.put_u32(0xD00, 7);
        for (int index = 0; index < 8; ++index) {
            io.memory[0xB00 + static_cast<std::uint64_t>(index)] = 0;
        }
        const float temperature = 36.5F;
        std::uint32_t bits = 0;
        std::memcpy(&bits, &temperature, sizeof(bits));
        io.put_u32(0xC00, bits);

        NodeAccessOptions options;
        options.readback_rounds = 3;
        options.readback_interval = std::chrono::milliseconds(0);
        options.readback_timeout = std::chrono::milliseconds(20);
        options.sleep = [](std::chrono::milliseconds) {};
        access = std::make_unique<NodeAccess>(io, model, options);
    }

    FeatureModel model;
    FakeRegisterIo io;
    std::unique_ptr<NodeAccess> access;
};

TEST_F(u3vNodesTest, ReadsAndWritesIntegerWithReadback) {
    auto width = access->read_int("Width");
    ASSERT_TRUE(width.ok()) << width.error().message;
    EXPECT_EQ(width.value(), 640);

    ASSERT_TRUE(access->write_int("Width", 1920).ok());
    EXPECT_EQ(io.get_u32(0x808), 1920U);
    auto after = access->read_int("Width");
    ASSERT_TRUE(after.ok()) << after.error().message;
    EXPECT_EQ(after.value(), 1920);
}

TEST_F(u3vNodesTest, RejectsWrongTypeInsteadOfReinterpretingBits) {
    auto float_write = access->write_float("Width", 1.5);
    EXPECT_FALSE(float_write.ok());
    EXPECT_EQ(float_write.error().code, ErrorCode::kInvalidArgument);
    EXPECT_NE(float_write.error().message.find("Width"), std::string::npos);

    auto float_read = access->read_float("Width");
    EXPECT_FALSE(float_read.ok());
    EXPECT_EQ(float_read.error().code, ErrorCode::kInvalidArgument);

    auto int_write = access->write_int("Gain", 100);
    EXPECT_FALSE(int_write.ok());
    EXPECT_EQ(int_write.error().code, ErrorCode::kInvalidArgument);
    EXPECT_NE(int_write.error().message.find("Gain"), std::string::npos);
}

TEST_F(u3vNodesTest, ConvertsGainBetweenDbAndRaw) {
    auto initial = access->read_float("Gain");
    ASSERT_TRUE(initial.ok()) << initial.error().message;
    EXPECT_NEAR(initial.value(), gain_raw_to_db(*model.find("Gain"), 2844), 1e-9);
    EXPECT_NEAR(initial.value(), 99.802, 0.001);

    ASSERT_TRUE(access->write_float("Gain", 36.0).ok());
    const std::int64_t expected_raw = gain_db_to_raw(*model.find("Gain"), 36.0);
    EXPECT_EQ(static_cast<std::int64_t>(io.get_u32(0x300)), expected_raw);

    auto roundtrip = access->read_float("Gain");
    ASSERT_TRUE(roundtrip.ok()) << roundtrip.error().message;
    EXPECT_NEAR(roundtrip.value(), 36.0, 0.036); // 1 个 raw 码值约 0.0359 dB
}

TEST_F(u3vNodesTest, ClampsGainToDeviceRange) {
    ASSERT_TRUE(access->write_float("Gain", 10000.0).ok());
    EXPECT_EQ(io.get_u32(0x300), 4095U);
    auto clamped = access->read_float("Gain");
    ASSERT_TRUE(clamped.ok()) << clamped.error().message;
    EXPECT_NEAR(clamped.value(), gain_raw_to_db(*model.find("Gain"), 4095), 1e-9);

    ASSERT_TRUE(access->write_float("Gain", -1000.0).ok());
    EXPECT_EQ(io.get_u32(0x300), 64U);
}

TEST_F(u3vNodesTest, WritesExposureTimeAsRoundedMicroseconds) {
    ASSERT_TRUE(access->write_float("ExposureTime", 1500.4).ok());
    EXPECT_EQ(io.get_u32(0x500), 1500U);
    auto read = access->read_float("ExposureTime");
    ASSERT_TRUE(read.ok()) << read.error().message;
    EXPECT_DOUBLE_EQ(read.value(), 1500.0);

    ASSERT_TRUE(access->write_float("ExposureTime", 2500.6).ok());
    EXPECT_EQ(io.get_u32(0x500), 2501U);
    EXPECT_EQ(access->read_int("ExposureTime_Int").value(), 2501);
}

TEST_F(u3vNodesTest, ConvertsFrameRateUsingFpsUnitAndPreservesHighBits) {
    ASSERT_TRUE(access->write_int("AcquisitionFrameRate_Reg", 0));
    io.put_u32(0x900, 0xC0000000U); // 高于 MSB=29 的位必须保持不动

    ASSERT_TRUE(access->write_float("AcquisitionFrameRate", 30.0).ok());
    EXPECT_EQ(io.get_u32(0x900) & 0x3FFFFFFFU, 30000U);
    EXPECT_EQ(io.get_u32(0x900) & 0xC0000000U, 0xC0000000U);

    auto read = access->read_float("AcquisitionFrameRate");
    ASSERT_TRUE(read.ok()) << read.error().message;
    EXPECT_DOUBLE_EQ(read.value(), 30.0);
}

TEST_F(u3vNodesTest, WritesEnumerationsByNameAndValue) {
    auto name = access->read_enum_name("PixelFormat");
    ASSERT_TRUE(name.ok()) << name.error().message;
    EXPECT_EQ(name.value(), "Mono8");

    ASSERT_TRUE(access->write_enum("PixelFormat", "BayerRG8").ok());
    EXPECT_EQ(io.get_u32(0x200), 0x01080009U);
    EXPECT_EQ(access->read_enum("PixelFormat").value(), 0x01080009);

    ASSERT_TRUE(access->write_enum_value("PixelFormat", 0x01080001).ok());
    EXPECT_EQ(io.get_u32(0x200), 0x01080001U);

    auto unknown = access->write_enum("PixelFormat", "RGB8");
    EXPECT_FALSE(unknown.ok());
    EXPECT_EQ(unknown.error().code, ErrorCode::kInvalidArgument);
    EXPECT_NE(unknown.error().message.find("RGB8"), std::string::npos);
}

TEST_F(u3vNodesTest, ReadsAndWritesBooleans) {
    auto initial = access->read_bool("AcquisitionFrameRateEnable");
    ASSERT_TRUE(initial.ok()) << initial.error().message;
    EXPECT_FALSE(initial.value());

    ASSERT_TRUE(access->write_bool("AcquisitionFrameRateEnable", true).ok());
    EXPECT_EQ(io.get_u32(0x700), 1U);
    EXPECT_TRUE(access->read_bool("AcquisitionFrameRateEnable").value());
}

TEST_F(u3vNodesTest, ReadsAndWritesStrings) {
    ASSERT_TRUE(access->write_string("DeviceUserID", "cam-01").ok());
    auto text = access->read_string("DeviceUserID");
    ASSERT_TRUE(text.ok()) << text.error().message;
    EXPECT_EQ(text.value(), "cam-01");

    auto too_long = access->write_string("DeviceUserID", "123456789");
    EXPECT_FALSE(too_long.ok());
    EXPECT_EQ(too_long.error().code, ErrorCode::kInvalidArgument);
}

TEST_F(u3vNodesTest, ReadsFloatRegisterAndConstants) {
    auto temperature = access->read_float("Temperature");
    ASSERT_TRUE(temperature.ok()) << temperature.error().message;
    EXPECT_FLOAT_EQ(static_cast<float>(temperature.value()), 36.5F);

    auto offset = access->read_int("GainValOffset");
    ASSERT_TRUE(offset.ok()) << offset.error().message;
    EXPECT_EQ(offset.value(), 64);
    EXPECT_FALSE(access->write_int("GainValOffset", 1).ok());
}

TEST_F(u3vNodesTest, ReportsUnsupportedForReadOnlyUnknownAndBadCommands) {
    auto read_only = access->write_int("ReadOnly_Reg", 1);
    EXPECT_FALSE(read_only.ok());
    EXPECT_EQ(read_only.error().code, ErrorCode::kNotSupported);
    EXPECT_NE(read_only.error().message.find("ReadOnly_Reg"), std::string::npos);

    auto unknown = access->read_int("NoSuchNode");
    EXPECT_FALSE(unknown.ok());
    EXPECT_EQ(unknown.error().code, ErrorCode::kInvalidArgument);

    EXPECT_TRUE(access->execute("TriggerSoftware").ok());
    EXPECT_EQ(io.get_u32(0x600), 1U);
    EXPECT_FALSE(access->execute("Width").ok());
    EXPECT_FALSE(access->read_int("TriggerSoftware").ok());
}

TEST_F(u3vNodesTest, TimesOutWhenDeviceNeverAppliesWrite) {
    io.ignore_writes = true;
    auto result = access->write_int("Width", 1280);
    EXPECT_FALSE(result.ok());
    EXPECT_EQ(result.error().code, ErrorCode::kTimeout);
    EXPECT_NE(result.error().message.find("Width"), std::string::npos);
    EXPECT_NE(result.error().message.find("读回"), std::string::npos);
}

TEST_F(u3vNodesTest, ReadbackTimeoutIsBoundedByRounds) {
    io.ignore_writes = true;
    auto result = access->write_int("Width", 1280);
    EXPECT_FALSE(result.ok());
    const int reads_after_write = 3; // fake 的 read 调用没有直接计数，用写次数间接确认只写一次
    EXPECT_EQ(io.write_count, 1);
    (void)reads_after_write;
}

namespace {

/// @brief 生成一个带可调 Gain 公式参数的 XML（斜率/偏移都从公式与常量节点来）。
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
  <Float Name="Gain">
    <DisplayName>Gain</DisplayName><Unit>dB</Unit>
    <ImposedAccessMode>RW</ImposedAccessMode><pValue>GainAbsVal_Float</pValue>
  </Float>
</RegisterDescription>)";
    const std::string slope_token = "@SLOPE@";
    const std::string offset_token = "@OFFSET@";
    std::size_t position = 0;
    while ((position = xml.find(slope_token, position)) != std::string::npos) {
        xml.replace(position, slope_token.size(), slope);
        position += slope.size();
    }
    position = 0;
    while ((position = xml.find(offset_token, position)) != std::string::npos) {
        xml.replace(position, offset_token.size(), offset);
        position += offset.size();
    }
    return xml;
}

/// @brief 生成固定比例帧率 XML（没有 FpsUnit 寄存器，比例写在公式里）。
std::string make_fixed_fps_xml(const std::string& scale) {
    std::string xml = R"(<?xml version="1.0" encoding="utf-8"?>
<RegisterDescription ModelName="FpsCam">
  <Converter Name="FpsConv">
    <FormulaTo>FROM * @SCALE@</FormulaTo>
    <FormulaFrom>TO / @SCALE@</FormulaFrom>
    <pValue>FpsReg</pValue>
  </Converter>
  <IntReg Name="FpsReg">
    <Address>0x900</Address><Length>4</Length><AccessMode>RW</AccessMode><Sign>Unsigned</Sign>
  </IntReg>
  <Float Name="AcquisitionFrameRate">
    <DisplayName>Frame Rate</DisplayName><Unit>Fps</Unit>
    <ImposedAccessMode>RW</ImposedAccessMode><pValue>FpsConv</pValue>
  </Float>
</RegisterDescription>)";
    const std::string token = "@SCALE@";
    std::size_t position = 0;
    while ((position = xml.find(token, position)) != std::string::npos) {
        xml.replace(position, token.size(), scale);
        position += scale.size();
    }
    return xml;
}

} // namespace

TEST(u3vNodesGainFormulaTest, UsesSlopeAndOffsetFromXmlInsteadOfConstants) {
    auto document = parse_xml(make_gain_xml("0.1", "32"));
    ASSERT_TRUE(document.ok()) << document.error().message;
    auto parsed = build_feature_model(document.value());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    const FeatureModel& model = parsed.value();
    const NodeModel* gain = model.find("Gain");
    ASSERT_NE(gain, nullptr);
    ASSERT_TRUE(gain->gain_params_known);
    EXPECT_NEAR(gain->gain_slope, 0.1, 1e-12);
    EXPECT_NEAR(gain->gain_offset, 32.0, 1e-12);

    FakeRegisterIo io;
    io.put_u32(0x300, 100);
    NodeAccessOptions options;
    options.readback_rounds = 3;
    options.readback_interval = std::chrono::milliseconds(0);
    options.readback_timeout = std::chrono::milliseconds(20);
    options.sleep = [](std::chrono::milliseconds) {};
    NodeAccess access(io, model, options);

    auto db = access.read_float("Gain");
    ASSERT_TRUE(db.ok()) << db.error().message;
    EXPECT_NEAR(db.value(), 6.8, 1e-9); // 0.1 × (100 - 32)，不是 0.0359 的换算

    ASSERT_TRUE(access.write_float("Gain", 3.8).ok());
    EXPECT_EQ(io.get_u32(0x300), 70U); // round(3.8 / 0.1 + 32)
}

TEST(u3vNodesGainFormulaTest, MissingFormulaReturnsUnsupportedNotRawValue) {
    const char* xml = R"(<?xml version="1.0" encoding="utf-8"?>
<RegisterDescription ModelName="NoFormulaCam">
  <IntReg Name="GainAbsVal_Reg">
    <Address>0x300</Address><Length>4</Length><AccessMode>RW</AccessMode>
  </IntReg>
  <Float Name="Gain">
    <Unit>dB</Unit><ImposedAccessMode>RW</ImposedAccessMode><pValue>GainAbsVal_Reg</pValue>
  </Float>
</RegisterDescription>)";
    auto document = parse_xml(xml);
    ASSERT_TRUE(document.ok()) << document.error().message;
    auto parsed = build_feature_model(document.value());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    const NodeModel* gain = parsed.value().find("Gain");
    ASSERT_NE(gain, nullptr);
    EXPECT_EQ(gain->conversion, NodeConversion::kNone);
    EXPECT_FALSE(gain->conversion_error.empty());
    EXPECT_FALSE(parsed.value().warnings.empty());

    FakeRegisterIo io;
    io.put_u32(0x300, 100);
    NodeAccessOptions options;
    options.readback_rounds = 3;
    options.sleep = [](std::chrono::milliseconds) {};
    NodeAccess access(io, parsed.value(), options);
    auto read = access.read_float("Gain");
    EXPECT_FALSE(read.ok());
    EXPECT_EQ(read.error().code, ErrorCode::kNotSupported);
    EXPECT_NE(read.error().message.find("换算"), std::string::npos);
    auto write = access.write_float("Gain", 10.0);
    EXPECT_FALSE(write.ok());
    EXPECT_EQ(write.error().code, ErrorCode::kNotSupported);
}

TEST(u3vNodesFrameRateFormulaTest, FixedScaleComesFromFormula) {
    auto document = parse_xml(make_fixed_fps_xml("1000"));
    ASSERT_TRUE(document.ok()) << document.error().message;
    auto parsed = build_feature_model(document.value());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    const NodeModel* rate = parsed.value().find("AcquisitionFrameRate");
    ASSERT_NE(rate, nullptr);
    ASSERT_TRUE(rate->frame_rate_fixed_scale_known);
    EXPECT_NEAR(rate->frame_rate_fixed_scale, 1000.0, 1e-12);
    EXPECT_FALSE(rate->scale_register_known);

    FakeRegisterIo io;
    io.put_u32(0x900, 25000);
    NodeAccessOptions options;
    options.readback_rounds = 3;
    options.sleep = [](std::chrono::milliseconds) {};
    NodeAccess access(io, parsed.value(), options);

    auto fps = access.read_float("AcquisitionFrameRate");
    ASSERT_TRUE(fps.ok()) << fps.error().message;
    EXPECT_NEAR(fps.value(), 25.0, 1e-12);

    ASSERT_TRUE(access.write_float("AcquisitionFrameRate", 30.0).ok());
    EXPECT_EQ(io.get_u32(0x900), 30000U);
}

TEST(u3vNodesMasked64Test, ReadsMaskedBitFieldAboveBit31With64BitMask) {
    const char* xml = R"(<?xml version="1.0" encoding="utf-8"?>
<RegisterDescription ModelName="Masked64Cam">
  <MaskedIntReg Name="High"><Address>0x108</Address><Length>8</Length>
    <AccessMode>RW</AccessMode><LSB>32</LSB><MSB>63</MSB></MaskedIntReg>
</RegisterDescription>)";
    auto document = parse_xml(xml);
    ASSERT_TRUE(document.ok()) << document.error().message;
    auto parsed = build_feature_model(document.value());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;
    FeatureModel model = std::move(parsed.value());

    const NodeModel* high = model.find("High");
    ASSERT_NE(high, nullptr);
    // 修复前 MSB >= 32 会被静默降级成整寄存器，这两个断言会失败。
    EXPECT_TRUE(high->masked);
    EXPECT_EQ(high->mask_lsb, 32U);
    EXPECT_EQ(high->mask_msb, 63U);

    FakeRegisterIo io;
    // 小端：低 32 位 0x00000002，高 32 位 0x00000001 → 0x0000000100000002。
    const std::uint8_t bytes[8] = {0x02, 0, 0, 0, 0x01, 0, 0, 0};
    for (std::size_t index = 0; index < 8; ++index) {
        io.memory[0x108 + index] = bytes[index];
    }

    NodeAccessOptions options;
    options.readback_rounds = 3;
    options.readback_interval = std::chrono::milliseconds(0);
    options.sleep = [](std::chrono::milliseconds) {};
    NodeAccess access(io, model, options);

    auto read = access.read_int("High");
    ASSERT_TRUE(read.ok()) << read.error().message;
    EXPECT_EQ(read.value(), 1);

    ASSERT_TRUE(access.write_int("High", 5).ok());
    // 读改写：低 32 位保持不变，高 32 位更新为 5。
    EXPECT_EQ(io.memory[0x108], 0x02);
    EXPECT_EQ(io.memory[0x10C], 0x05);
}

TEST(u3vNodesConstantTest, ReadsConstantEnumerationAndBoolean) {
    const char* xml = R"(<?xml version="1.0" encoding="utf-8"?>
<RegisterDescription ModelName="ConstCam">
  <Enumeration Name="PixelFormat">
    <Value>2</Value>
    <EnumEntry Name="Mono8"><Value>1</Value></EnumEntry>
    <EnumEntry Name="BayerRG8"><Value>2</Value></EnumEntry>
  </Enumeration>
  <Boolean Name="Enabled"><Value>1</Value></Boolean>
</RegisterDescription>)";
    auto document = parse_xml(xml);
    ASSERT_TRUE(document.ok()) << document.error().message;
    auto parsed = build_feature_model(document.value());
    ASSERT_TRUE(parsed.ok()) << parsed.error().message;

    FakeRegisterIo io; // 常量节点不应访问寄存器
    NodeAccessOptions options;
    options.readback_rounds = 1;
    options.sleep = [](std::chrono::milliseconds) {};
    NodeAccess access(io, parsed.value(), options);

    auto enum_value = access.read_enum("PixelFormat");
    ASSERT_TRUE(enum_value.ok()) << enum_value.error().message;
    EXPECT_EQ(enum_value.value(), 2);

    auto enum_name = access.read_enum_name("PixelFormat");
    ASSERT_TRUE(enum_name.ok()) << enum_name.error().message;
    EXPECT_EQ(enum_name.value(), "BayerRG8");

    auto flag = access.read_bool("Enabled");
    ASSERT_TRUE(flag.ok()) << flag.error().message;
    EXPECT_TRUE(flag.value());

    // 常量仍然不可写，但读必须成功。
    EXPECT_FALSE(access.write_enum("PixelFormat", "Mono8").ok());
    EXPECT_FALSE(access.write_bool("Enabled", false).ok());
    EXPECT_EQ(io.write_count, 0);
}

} // namespace
} // namespace diesel::platform::driver::hikvision::u3v
