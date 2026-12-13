// S4 取流协议层单测：伪寄存器 + 伪数据端点，全程不接相机。
//
// 覆盖三块：SI 参数协商（对齐/末块/覆盖性）、UVSP 包解析（合法/截断/坏 magic）、
// UvspSession + NativeMvsApi 的起流/收帧/超时与帧号映射。

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "hikvision/native_mvs_api.hpp"
#include "hikvision/u3v/nodes.hpp"
#include "hikvision/u3v/protocol.hpp"
#include "hikvision/u3v/register_io.hpp"
#include "hikvision/u3v/stream.hpp"

namespace diesel::platform::driver::hikvision::u3v {
namespace {

/// @brief 伪寄存器：按地址精确命中；未登记的地址按「不可达」报错。
class RegisterBank final : public RegisterIo {
  public:
    Result<std::vector<std::uint8_t>> read(std::uint64_t address, std::size_t size) override {
        const auto it = memory_.find(address);
        if (it == memory_.end() || it->second.size() < size) {
            return make_error(ErrorCode::kDisconnected,
                              "伪设备无此地址：" + std::to_string(address));
        }
        return std::vector<std::uint8_t>(it->second.begin(),
                                         it->second.begin() + static_cast<std::ptrdiff_t>(size));
    }

    Result<void> write(std::uint64_t address, const std::uint8_t* data,
                       std::size_t size) override {
        if (size == 4) {
            write_log_.emplace_back(address, load_u32_le(data));
        }
        memory_[address] = std::vector<std::uint8_t>(data, data + size);
        return Result<void>::success();
    }

    void store_u32(std::uint64_t address, std::uint32_t value) {
        std::vector<std::uint8_t> bytes(4, 0);
        store_u32_le(bytes.data(), value);
        memory_[address] = std::move(bytes);
    }

    void store_u64(std::uint64_t address, std::uint64_t value) {
        std::vector<std::uint8_t> bytes(8, 0);
        store_u64_le(bytes.data(), value);
        memory_[address] = std::move(bytes);
    }

    /// @brief 形如 `(地址, 值)` 的 4 B 写日志，用于断言寄存器写顺序。
    std::vector<std::pair<std::uint64_t, std::uint32_t>> write_log_;

  private:
    std::map<std::uint64_t, std::vector<std::uint8_t>> memory_;
};

/// @brief 伪端点背后的共享状态：测试持有它，端点交给 `NativeMvsApi` 独占后仍能推帧/断言。
struct StreamScript {
    std::deque<std::vector<std::uint8_t>> frames;
    std::size_t cursor = 0;
    std::size_t halt_clears = 0;
    std::size_t receive_calls = 0;
};

/// @brief 伪数据端点：按整帧排队，按请求容量切片交付；队列空时立即报超时。
class FakeStreamEndpoint final : public StreamEndpoint {
  public:
    explicit FakeStreamEndpoint(StreamScript& script) : script_(script) {
    }

    std::uint8_t data_endpoint() const noexcept override {
        return 0x83;
    }

    Result<std::size_t> receive_data(std::uint8_t* buffer, std::size_t capacity,
                                     std::uint32_t timeout_ms) override {
        static_cast<void>(timeout_ms);
        ++script_.receive_calls;
        if (script_.frames.empty()) {
            return make_error(ErrorCode::kTimeout, "伪端点：没有待读数据");
        }
        std::vector<std::uint8_t>& frame = script_.frames.front();
        const std::size_t remaining = frame.size() - script_.cursor;
        const std::size_t chunk = capacity < remaining ? capacity : remaining;
        std::memcpy(buffer, frame.data() + script_.cursor, chunk);
        script_.cursor += chunk;
        if (script_.cursor >= frame.size()) {
            script_.frames.pop_front();
            script_.cursor = 0;
        }
        return chunk;
    }

    Result<void> clear_data_halt() override {
        ++script_.halt_clears;
        return Result<void>::success();
    }

    void push_frame(std::vector<std::uint8_t> frame) {
        script_.frames.push_back(std::move(frame));
    }

    std::size_t queued_frames() const noexcept {
        return script_.frames.size();
    }

    std::size_t& halt_clears() noexcept {
        return script_.halt_clears;
    }

  private:
    StreamScript& script_;
};

constexpr std::uint64_t kTestSbrmAddress = 0x50000;
constexpr std::uint64_t kTestSirmAddress = 0x100000;
/// @brief 真机 MV-CS016-10UC 的载荷长度（1440×1080×1 B）。
constexpr std::uint64_t kDevicePayloadBytes = 1440ULL * 1080ULL;

void seed_si_registers(RegisterBank& bank, std::uint64_t required_payload = kDevicePayloadBytes,
                       std::uint32_t required_leader = kUvspLeaderSize,
                       std::uint32_t required_trailer = kUvspTrailerSize, std::uint32_t info = 0) {
    bank.store_u64(kAbrmSbrmAddressOffset, kTestSbrmAddress);
    bank.store_u64(kTestSbrmAddress + kSbrmSirmAddressOffset, kTestSirmAddress);
    bank.store_u32(kTestSirmAddress + kSirmInfoOffset, info);
    bank.store_u64(kTestSirmAddress + kSirmRequiredPayloadSizeOffset, required_payload);
    bank.store_u32(kTestSirmAddress + kSirmRequiredLeaderSizeOffset, required_leader);
    bank.store_u32(kTestSirmAddress + kSirmRequiredTrailerSizeOffset, required_trailer);
}

std::vector<std::uint8_t> make_leader(std::uint64_t frame_id, std::uint32_t width,
                                      std::uint32_t height,
                                      std::uint32_t pixel_format = kUvspPixelFormatMono8,
                                      std::uint16_t payload_type = kUvspPayloadTypeImage,
                                      std::uint32_t magic = kUvspLeaderMagic,
                                      std::uint64_t timestamp = 123456) {
    std::vector<std::uint8_t> leader(kUvspLeaderSize, 0);
    store_u32_le(leader.data(), magic);
    leader[6] = static_cast<std::uint8_t>(kUvspHeaderSize & 0xffu);
    leader[7] = static_cast<std::uint8_t>((kUvspHeaderSize >> 8) & 0xffu);
    store_u64_le(leader.data() + 8, frame_id);
    leader[18] = static_cast<std::uint8_t>(payload_type & 0xffu);
    leader[19] = static_cast<std::uint8_t>((payload_type >> 8) & 0xffu);
    store_u64_le(leader.data() + 20, timestamp);
    store_u32_le(leader.data() + 28, pixel_format);
    store_u32_le(leader.data() + 32, width);
    store_u32_le(leader.data() + 36, height);
    store_u32_le(leader.data() + 40, 0);
    store_u32_le(leader.data() + 44, 0);
    return leader;
}

std::vector<std::uint8_t> make_trailer(std::uint64_t payload_size,
                                       std::uint32_t magic = kUvspTrailerMagic) {
    std::vector<std::uint8_t> trailer(kUvspTrailerSize, 0);
    store_u32_le(trailer.data(), magic);
    store_u64_le(trailer.data() + 20, payload_size);
    return trailer;
}

/// @brief 按 UVSP 线上格式拼一帧：leader + payload + trailer。
std::vector<std::uint8_t> make_wire_frame(std::uint64_t frame_id, const std::vector<std::uint8_t>& payload,
                                          std::uint32_t width, std::uint32_t height,
                                          std::uint32_t pixel_format = kUvspPixelFormatMono8,
                                          std::uint64_t timestamp = 123456) {
    std::vector<std::uint8_t> frame = make_leader(frame_id, width, height, pixel_format,
                                                  kUvspPayloadTypeImage, kUvspLeaderMagic,
                                                  timestamp);
    frame.insert(frame.end(), payload.begin(), payload.end());
    const std::vector<std::uint8_t> trailer = make_trailer(payload.size());
    frame.insert(frame.end(), trailer.begin(), trailer.end());
    return frame;
}

SiParameters si_for(std::uint64_t payload_bytes, std::uint32_t maximum_transfer_size = 1024) {
    auto parameters = compute_si_parameters(0, payload_bytes, kUvspLeaderSize, kUvspTrailerSize,
                                            maximum_transfer_size);
    return parameters.value();
}

// —— SI 参数协商 ——

TEST(SiParametersTest, MatchesDeviceReport) {
    auto parameters = compute_si_parameters(0, kDevicePayloadBytes, kUvspLeaderSize,
                                            kUvspTrailerSize, kDefaultMaximumTransferSize);
    ASSERT_TRUE(parameters.ok()) << parameters.error().message;
    const SiParameters& si = parameters.value();
    // 真机实测：设备上报 payloadTransferSize=16384、payloadCount=94、final=15104。
    EXPECT_EQ(si.alignment, 1U);
    EXPECT_EQ(si.payload_size, 16384U);
    EXPECT_EQ(si.payload_count, 94U);
    EXPECT_EQ(si.transfer1_size, 15104U);
    EXPECT_EQ(si.transfer2_size, 0U);
    EXPECT_EQ(si.max_leader_size, kUvspLeaderSize);
    EXPECT_EQ(si.max_trailer_size, kUvspTrailerSize);
    EXPECT_EQ(si.payload_bytes(), kDevicePayloadBytes);
}

TEST(SiParametersTest, AlignsPayloadSizeAndEndsExactly) {
    // 对齐 4 B（对齐位为 2）、主机上限 1000 B：块大小向下对齐到 1000 B，末块补齐到 4 B 边界。
    auto parameters = compute_si_parameters(2U << 24, 2502U, kUvspLeaderSize, kUvspTrailerSize,
                                            1000U);
    ASSERT_TRUE(parameters.ok()) << parameters.error().message;
    const SiParameters& si = parameters.value();
    EXPECT_EQ(si.alignment, 4U);
    EXPECT_EQ(si.payload_size, 1000U);
    EXPECT_EQ(si.payload_count, 2U);
    EXPECT_EQ(si.transfer1_size, 504U); // 502 向上对齐到 504
    EXPECT_EQ(si.payload_bytes(), 2504U);
    // 覆盖整帧且多出的补齐不超过一个对齐单位：多读会让 trailer 错位，少读会截断图像。
    EXPECT_GE(si.payload_bytes(), 2502U);
    EXPECT_LT(si.payload_bytes() - 2502U, si.alignment);
}

TEST(SiParametersTest, RejectsIncompatibleAlignmentForUvspLeader) {
    // 对齐 16 B 会把 52 B 的 UVSP leader 顶到 64 B：本实现不解码那种布局，
    // 必须显式报 kNotSupported，而不是按 52 B 解析一帧错位的包。
    auto parameters = compute_si_parameters(4U << 24, 3000U, kUvspLeaderSize, kUvspTrailerSize,
                                            1000U);
    ASSERT_FALSE(parameters.ok());
    EXPECT_EQ(parameters.error().code, ErrorCode::kNotSupported);
    EXPECT_NE(parameters.error().message.find("leader"), std::string::npos);
}

TEST(SiParametersTest, LeaderAndTrailerFallBackToUvspLayout) {
    auto parameters =
        compute_si_parameters(0, 100, 0, 0, kDefaultMaximumTransferSize);
    ASSERT_TRUE(parameters.ok()) << parameters.error().message;
    EXPECT_EQ(parameters.value().max_leader_size, kUvspLeaderSize);
    EXPECT_EQ(parameters.value().max_trailer_size, kUvspTrailerSize);
}

TEST(SiParametersTest, RejectsZeroPayload) {
    auto parameters = compute_si_parameters(0, 0, kUvspLeaderSize, kUvspTrailerSize, 16384);
    ASSERT_FALSE(parameters.ok());
    EXPECT_EQ(parameters.error().code, ErrorCode::kInvalidArgument);
}

TEST(SiParametersTest, RejectsZeroMaximumTransfer) {
    auto parameters = compute_si_parameters(0, 100, kUvspLeaderSize, kUvspTrailerSize, 0);
    ASSERT_FALSE(parameters.ok());
    EXPECT_EQ(parameters.error().code, ErrorCode::kInvalidArgument);
}

TEST(SiParametersTest, RejectsIncompatibleLeaderSize) {
    auto parameters = compute_si_parameters(0, 100, 60, kUvspTrailerSize, 16384);
    ASSERT_FALSE(parameters.ok());
    EXPECT_EQ(parameters.error().code, ErrorCode::kNotSupported);
    EXPECT_NE(parameters.error().message.find("leader"), std::string::npos);
}

TEST(SiParametersTest, RejectsAbsurdAlignmentShift) {
    auto parameters = compute_si_parameters(0xff000000U, 100, kUvspLeaderSize, kUvspTrailerSize,
                                            16384);
    ASSERT_FALSE(parameters.ok());
    EXPECT_EQ(parameters.error().code, ErrorCode::kInvalidArgument);
}

// —— UVSP 解析 ——

TEST(UvspParseTest, LeaderRoundTrip) {
    const std::vector<std::uint8_t> wire =
        make_leader(42, 1440, 1080, kUvspPixelFormatMono8, kUvspPayloadTypeImage, kUvspLeaderMagic,
                    987654321ULL);
    auto leader = parse_uvsp_leader(wire.data(), wire.size());
    ASSERT_TRUE(leader.ok()) << leader.error().message;
    EXPECT_EQ(leader.value().header_size, kUvspHeaderSize);
    EXPECT_EQ(leader.value().frame_id, 42U);
    EXPECT_EQ(leader.value().payload_type, kUvspPayloadTypeImage);
    EXPECT_EQ(leader.value().timestamp, 987654321ULL);
    EXPECT_EQ(leader.value().pixel_format, kUvspPixelFormatMono8);
    EXPECT_EQ(leader.value().width, 1440U);
    EXPECT_EQ(leader.value().height, 1080U);
    EXPECT_EQ(leader.value().offset_x, 0U);
    EXPECT_EQ(leader.value().offset_y, 0U);
}

TEST(UvspParseTest, LeaderRejectsTruncatedBuffer) {
    const std::vector<std::uint8_t> wire = make_leader(1, 4, 4);
    auto leader = parse_uvsp_leader(wire.data(), wire.size() - 1);
    ASSERT_FALSE(leader.ok());
    EXPECT_EQ(leader.error().code, ErrorCode::kInvalidArgument);
}

TEST(UvspParseTest, LeaderRejectsBadMagic) {
    const std::vector<std::uint8_t> wire = make_leader(1, 4, 4, kUvspPixelFormatMono8,
                                                       kUvspPayloadTypeImage, 0xdeadbeefU);
    auto leader = parse_uvsp_leader(wire.data(), wire.size());
    ASSERT_FALSE(leader.ok());
    EXPECT_EQ(leader.error().code, ErrorCode::kInternal);
    EXPECT_NE(leader.error().message.find("magic"), std::string::npos);
}

TEST(UvspParseTest, LeaderRejectsZeroSize) {
    const std::vector<std::uint8_t> wire = make_leader(1, 0, 4);
    auto leader = parse_uvsp_leader(wire.data(), wire.size());
    ASSERT_FALSE(leader.ok());
}

TEST(UvspParseTest, TrailerRoundTrip) {
    const std::vector<std::uint8_t> wire = make_trailer(kDevicePayloadBytes);
    auto trailer = parse_uvsp_trailer(wire.data(), wire.size());
    ASSERT_TRUE(trailer.ok()) << trailer.error().message;
    EXPECT_EQ(trailer.value().payload_size, kDevicePayloadBytes);
}

TEST(UvspParseTest, TrailerRejectsWrongSizeAndMagic) {
    const std::vector<std::uint8_t> wire = make_trailer(16);
    auto truncated = parse_uvsp_trailer(wire.data(), wire.size() - 4);
    ASSERT_FALSE(truncated.ok());
    EXPECT_EQ(truncated.error().code, ErrorCode::kInvalidArgument);

    const std::vector<std::uint8_t> bad = make_trailer(16, 0x12345678U);
    auto bad_magic = parse_uvsp_trailer(bad.data(), bad.size());
    ASSERT_FALSE(bad_magic.ok());
    EXPECT_EQ(bad_magic.error().code, ErrorCode::kInternal);
}

// —— 帧读取 ——

TEST(UvspFrameReaderTest, AssemblesPayload) {
    StreamScript script;
    FakeStreamEndpoint endpoint(script);
    std::vector<std::uint8_t> payload(3000);
    for (std::size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<std::uint8_t>(i & 0xffu);
    }
    endpoint.push_frame(make_wire_frame(7, payload, 50, 60));
    UvspFrameReader reader(endpoint, si_for(3000));

    std::vector<std::uint8_t> buffer(3000, 0);
    auto frame = reader.read(buffer.data(), buffer.size(), 1000);
    ASSERT_TRUE(frame.ok()) << frame.error().message;
    EXPECT_EQ(frame.value().leader.frame_id, 7U);
    EXPECT_EQ(frame.value().payload_size, 3000U);
    EXPECT_EQ(buffer, payload);
    EXPECT_EQ(endpoint.queued_frames(), 0U);
}

TEST(UvspFrameReaderTest, TimeoutWhenNothingArrives) {
    StreamScript script;
    FakeStreamEndpoint endpoint(script);
    UvspFrameReader reader(endpoint, si_for(16));
    std::vector<std::uint8_t> buffer(16, 0);
    auto frame = reader.read(buffer.data(), buffer.size(), 50);
    ASSERT_FALSE(frame.ok());
    EXPECT_EQ(frame.error().code, ErrorCode::kTimeout);
    // 首字节未到不产生半帧：端点不需要清 halt。
    EXPECT_EQ(endpoint.halt_clears(), 0U);
}

TEST(UvspFrameReaderTest, ClearsHaltOnDesync) {
    std::vector<std::uint8_t> payload(16, 0x11);
    // 把 leader 的 magic 打坏：读侧必须停止并清 halt，而不是继续按错位长度读。
    std::vector<std::uint8_t> wire = make_wire_frame(1, payload, 4, 4);
    store_u32_le(wire.data(), 0xdeadbeefU);
    StreamScript script;
    FakeStreamEndpoint desync(script);
    desync.push_frame(wire);
    UvspFrameReader reader(desync, si_for(16));
    std::vector<std::uint8_t> buffer(16, 0);
    auto frame = reader.read(buffer.data(), buffer.size(), 1000);
    ASSERT_FALSE(frame.ok());
    EXPECT_EQ(frame.error().code, ErrorCode::kInternal);
    EXPECT_EQ(desync.halt_clears(), 1U);
}

TEST(UvspFrameReaderTest, RejectsTrailerMismatch) {
    StreamScript script;
    FakeStreamEndpoint endpoint(script);
    std::vector<std::uint8_t> payload(16, 0x22);
    std::vector<std::uint8_t> wire = make_leader(3, 4, 4);
    wire.insert(wire.end(), payload.begin(), payload.end());
    const std::vector<std::uint8_t> bad = make_trailer(99);
    wire.insert(wire.end(), bad.begin(), bad.end());
    endpoint.push_frame(wire);
    UvspFrameReader reader(endpoint, si_for(16));
    std::vector<std::uint8_t> buffer(16, 0);
    auto frame = reader.read(buffer.data(), buffer.size(), 1000);
    ASSERT_FALSE(frame.ok());
    EXPECT_EQ(frame.error().code, ErrorCode::kInternal);
    EXPECT_NE(frame.error().message.find("trailer"), std::string::npos);
}

TEST(UvspFrameReaderTest, DrainsNonImageFrame) {
    StreamScript script;
    std::vector<std::uint8_t> payload(16, 0x33);
    std::vector<std::uint8_t> wire = make_leader(4, 4, 4, kUvspPixelFormatMono8, 2);
    wire.insert(wire.end(), payload.begin(), payload.end());
    const std::vector<std::uint8_t> trailer = make_trailer(payload.size());
    wire.insert(wire.end(), trailer.begin(), trailer.end());
    FakeStreamEndpoint non_image(script);
    non_image.push_frame(wire);
    UvspFrameReader reader(non_image, si_for(16));
    std::vector<std::uint8_t> buffer(16, 0);
    auto frame = reader.read(buffer.data(), buffer.size(), 1000);
    ASSERT_FALSE(frame.ok());
    EXPECT_EQ(frame.error().code, ErrorCode::kInternal);
    // 整帧被读掉：下一帧仍能从帧边界开始。
    EXPECT_EQ(non_image.queued_frames(), 0U);
}

TEST(UvspFrameReaderTest, RejectsPayloadLargerThanCapacity) {
    StreamScript script;
    FakeStreamEndpoint endpoint(script);
    std::vector<std::uint8_t> payload(16, 0x44);
    endpoint.push_frame(make_wire_frame(5, payload, 4, 4));
    UvspFrameReader reader(endpoint, si_for(16));
    std::vector<std::uint8_t> buffer(8, 0);
    auto frame = reader.read(buffer.data(), buffer.size(), 1000);
    ASSERT_FALSE(frame.ok());
    EXPECT_EQ(frame.error().code, ErrorCode::kFrameTooLarge);
    EXPECT_EQ(endpoint.queued_frames(), 0U);
}

// —— SI 会话 ——

TEST(UvspSessionTest, StartWritesSiParametersInRequiredOrder) {
    RegisterBank bank;
    seed_si_registers(bank);
    StreamScript script;
    FakeStreamEndpoint endpoint(script);
    UvspSession session(bank, endpoint);

    auto started = session.start(kTestSbrmAddress, kDefaultMaximumTransferSize);
    ASSERT_TRUE(started.ok()) << started.error().message;
    EXPECT_TRUE(session.streaming());
    EXPECT_EQ(session.parameters().payload_size, 16384U);
    EXPECT_EQ(session.parameters().payload_count, 94U);
    EXPECT_EQ(session.parameters().transfer1_size, 15104U);

    const std::vector<std::pair<std::uint64_t, std::uint32_t>> expected = {
        {kAcquisitionStopRegister, 1},
        {kAcquisitionStartRegister, 1},
        {kTestSirmAddress + kSirmMaxLeaderSizeOffset, kUvspLeaderSize},
        {kTestSirmAddress + kSirmPayloadSizeOffset, 16384},
        {kTestSirmAddress + kSirmPayloadCountOffset, 94},
        {kTestSirmAddress + kSirmTransfer1SizeOffset, 15104},
        {kTestSirmAddress + kSirmTransfer2SizeOffset, 0},
        {kTestSirmAddress + kSirmMaxTrailerSizeOffset, kUvspTrailerSize},
        {kTestSirmAddress + kSirmControlOffset, kSirmControlStreamEnable},
    };
    ASSERT_EQ(bank.write_log_.size(), expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        EXPECT_EQ(bank.write_log_[i].first, expected[i].first) << "写入顺序第 " << i << " 项";
        EXPECT_EQ(bank.write_log_[i].second, expected[i].second) << "写入顺序第 " << i << " 项";
    }
    // 起流路径不得清数据端点 halt：真机实测这会让相机停止出流（src/hikvision/u3v/stream.cpp
    // 的注释记录了 grab4 复现）。halt 只在通道打开与 stop 时清理。
    EXPECT_EQ(endpoint.halt_clears(), 0U);
}

TEST(UvspSessionTest, StartFallsBackToAbrmWhenSbrmUnknown) {
    RegisterBank bank;
    seed_si_registers(bank);
    StreamScript script;
    FakeStreamEndpoint endpoint(script);
    UvspSession session(bank, endpoint);
    auto started = session.start(0, kDefaultMaximumTransferSize);
    ASSERT_TRUE(started.ok()) << started.error().message;
    EXPECT_EQ(session.sirm_address(), kTestSirmAddress);
}

TEST(UvspSessionTest, StartRejectsDeviceWithoutSbrm) {
    RegisterBank bank;
    bank.store_u64(kAbrmSbrmAddressOffset, 0);
    StreamScript script;
    FakeStreamEndpoint endpoint(script);
    UvspSession session(bank, endpoint);
    auto started = session.start(0, kDefaultMaximumTransferSize);
    ASSERT_FALSE(started.ok());
    EXPECT_EQ(started.error().code, ErrorCode::kNotSupported);
}

TEST(UvspSessionTest, StartRejectsDeviceWithoutSirm) {
    RegisterBank bank;
    bank.store_u64(kAbrmSbrmAddressOffset, kTestSbrmAddress);
    bank.store_u64(kTestSbrmAddress + kSbrmSirmAddressOffset, 0);
    StreamScript script;
    FakeStreamEndpoint endpoint(script);
    UvspSession session(bank, endpoint);
    auto started = session.start(kTestSbrmAddress, kDefaultMaximumTransferSize);
    ASSERT_FALSE(started.ok());
    EXPECT_EQ(started.error().code, ErrorCode::kNotSupported);
    EXPECT_NE(started.error().message.find("SIRM"), std::string::npos);
}

TEST(UvspSessionTest, StopWritesStopAndClosesStream) {
    RegisterBank bank;
    seed_si_registers(bank);
    StreamScript script;
    FakeStreamEndpoint endpoint(script);
    UvspSession session(bank, endpoint);
    ASSERT_TRUE(session.start(kTestSbrmAddress, kDefaultMaximumTransferSize).ok());
    bank.write_log_.clear();
    endpoint.halt_clears() = 0;

    ASSERT_TRUE(session.stop().ok());
    EXPECT_FALSE(session.streaming());
    ASSERT_EQ(bank.write_log_.size(), 2U);
    EXPECT_EQ(bank.write_log_[0].first, kAcquisitionStopRegister);
    EXPECT_EQ(bank.write_log_[0].second, 1U);
    EXPECT_EQ(bank.write_log_[1].first, kTestSirmAddress + kSirmControlOffset);
    EXPECT_EQ(bank.write_log_[1].second, 0U);
    EXPECT_EQ(endpoint.halt_clears(), 1U);

    // 幂等：已经停了再停一次，不再碰设备。
    bank.write_log_.clear();
    EXPECT_TRUE(session.stop().ok());
    EXPECT_TRUE(bank.write_log_.empty());
}

TEST(UvspSessionTest, ReadFrameRequiresStart) {
    RegisterBank bank;
    seed_si_registers(bank);
    StreamScript script;
    FakeStreamEndpoint endpoint(script);
    UvspSession session(bank, endpoint);
    std::vector<std::uint8_t> buffer(16, 0);
    auto frame = session.read_frame(buffer.data(), buffer.size(), 10);
    ASSERT_FALSE(frame.ok());
    EXPECT_EQ(frame.error().code, ErrorCode::kNotOpen);
}

TEST(UvspSessionTest, ReadFrameThroughSession) {
    RegisterBank bank;
    seed_si_registers(bank, 16, kUvspLeaderSize, kUvspTrailerSize);
    StreamScript script;
    FakeStreamEndpoint endpoint(script);
    std::vector<std::uint8_t> payload(16, 0x55);
    endpoint.push_frame(make_wire_frame(9, payload, 4, 4));
    UvspSession session(bank, endpoint);
    ASSERT_TRUE(session.start(kTestSbrmAddress, kDefaultMaximumTransferSize).ok());
    std::vector<std::uint8_t> buffer(16, 0);
    auto frame = session.read_frame(buffer.data(), buffer.size(), 1000);
    ASSERT_TRUE(frame.ok()) << frame.error().message;
    EXPECT_EQ(frame.value().leader.frame_id, 9U);
    EXPECT_EQ(buffer, payload);
}

// —— NativeMvsApi 取流路径 ——

detail::DeviceDescriptor make_descriptor() {
    detail::DeviceDescriptor device;
    device.transport = adapted::Transport::kUsb3;
    device.serial = "DB2967158";
    device.model = "MV-CS016-10UC";
    device.vendor_id = 0x2bdf;
    device.product_id = 0x0001;
    device.bus_number = 4;
    device.device_address = 8;
    return device;
}

/// @brief 建一个注入式原生后端：伪寄存器 + 伪数据端点（端点状态由 caller 的 script 持有）。
std::unique_ptr<detail::NativeMvsApi> make_streaming_api(std::shared_ptr<RegisterBank> bank,
                                                         StreamScript& script) {
    return std::make_unique<detail::NativeMvsApi>(
        std::move(bank), make_descriptor(),
        std::make_unique<u3v::NodeAccess>(*bank, u3v::FeatureModel()),
        std::make_unique<FakeStreamEndpoint>(script));
}

/// @brief 4×4 Mono8 一帧（16 B 载荷），够小、够真，便于断言元数据。
std::vector<std::uint8_t> make_small_wire_frame(std::uint64_t frame_id,
                                                std::uint64_t timestamp = 111222) {
    std::vector<std::uint8_t> payload(16);
    for (std::size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<std::uint8_t>(i + 1);
    }
    return make_wire_frame(frame_id, payload, 4, 4, kUvspPixelFormatMono8, timestamp);
}

TEST(NativeStreamingTest, StartAndGetFrameMapsMetadata) {
    auto bank = std::make_shared<RegisterBank>();
    seed_si_registers(*bank, 16, kUvspLeaderSize, kUvspTrailerSize);
    StreamScript script;
    script.frames.push_back(make_small_wire_frame(41));
    auto api = make_streaming_api(bank, script);

    auto handle = api->create_handle(make_descriptor());
    ASSERT_TRUE(handle.ok()) << handle.error().message;
    ASSERT_TRUE(api->open_device(handle.value()).ok());
    ASSERT_TRUE(api->set_image_node_count(handle.value(), 4).ok());
    auto started = api->start_grabbing(handle.value());
    ASSERT_TRUE(started.ok()) << started.error().message;

    auto frame = api->get_frame(handle.value(), 1000);
    ASSERT_TRUE(frame.ok()) << frame.error().message;
    const detail::FrameInfoView& info = frame.value()->info();
    EXPECT_EQ(info.width, 4U);
    EXPECT_EQ(info.height, 4U);
    EXPECT_EQ(info.frame_length, 16U);
    EXPECT_EQ(info.pixel_format, adapted::PixelFormat::kMono8);
    // UVSP frame_id → device_frame_number。
    EXPECT_EQ(info.frame_number, 41U);
    EXPECT_EQ(info.device_ticks, 111222U);
    EXPECT_EQ(frame.value()->data()[0], 1U);
    api->free_frame(handle.value(), std::move(frame.value()));

    // 归还后能立刻收下一帧：帧槽被复用而不是泄漏。
    script.frames.push_back(make_small_wire_frame(42));
    auto second = api->get_frame(handle.value(), 1000);
    ASSERT_TRUE(second.ok()) << second.error().message;
    EXPECT_EQ(second.value()->info().frame_number, 42U);
    api->free_frame(handle.value(), std::move(second.value()));

    EXPECT_TRUE(api->stop_grabbing(handle.value()).ok());
    // stop 后不再有帧可取，也不再是 kNotSupported（那是 S4 之前的占位行为）。
    auto after_stop = api->get_frame(handle.value(), 10);
    ASSERT_FALSE(after_stop.ok());
    EXPECT_EQ(after_stop.error().code, ErrorCode::kNotOpen);
    api->destroy_handle(handle.value());
}

TEST(NativeStreamingTest, GetFrameBeforeStartIsNotOpen) {
    auto bank = std::make_shared<RegisterBank>();
    seed_si_registers(*bank, 16, kUvspLeaderSize, kUvspTrailerSize);
    StreamScript script;
    auto api = make_streaming_api(bank, script);
    auto handle = api->create_handle(make_descriptor());
    ASSERT_TRUE(handle.ok()) << handle.error().message;
    ASSERT_TRUE(api->open_device(handle.value()).ok());
    auto frame = api->get_frame(handle.value(), 10);
    ASSERT_FALSE(frame.ok());
    EXPECT_EQ(frame.error().code, ErrorCode::kNotOpen);
    api->destroy_handle(handle.value());
}

TEST(NativeStreamingTest, GetFrameTimeoutMapsToTimeout) {
    auto bank = std::make_shared<RegisterBank>();
    seed_si_registers(*bank, 16, kUvspLeaderSize, kUvspTrailerSize);
    StreamScript script;
    auto api = make_streaming_api(bank, script);
    auto handle = api->create_handle(make_descriptor());
    ASSERT_TRUE(handle.ok()) << handle.error().message;
    ASSERT_TRUE(api->open_device(handle.value()).ok());
    ASSERT_TRUE(api->start_grabbing(handle.value()).ok());
    auto frame = api->get_frame(handle.value(), 10);
    ASSERT_FALSE(frame.ok());
    // 相机 grab_loop 以 100 ms 轮询：没有帧必须是 kTimeout，不能是 kInternal。
    EXPECT_EQ(frame.error().code, ErrorCode::kTimeout);
    EXPECT_TRUE(api->stop_grabbing(handle.value()).ok());
    api->destroy_handle(handle.value());
}

TEST(NativeStreamingTest, StartWithoutDataEndpointIsNotSupported) {
    auto bank = std::make_shared<RegisterBank>();
    seed_si_registers(*bank, 16, kUvspLeaderSize, kUvspTrailerSize);
    // 不给伪端点：模拟「设备没有声明数据接口」时回落成只控制模式。
    detail::NativeMvsApi api(bank, make_descriptor(),
                             std::make_unique<u3v::NodeAccess>(*bank, u3v::FeatureModel()));
    auto handle = api.create_handle(make_descriptor());
    ASSERT_TRUE(handle.ok()) << handle.error().message;
    ASSERT_TRUE(api.open_device(handle.value()).ok());
    auto started = api.start_grabbing(handle.value());
    ASSERT_FALSE(started.ok());
    EXPECT_EQ(started.error().code, ErrorCode::kNotSupported);
    EXPECT_NE(started.error().message.find("数据端点"), std::string::npos);
    // 幂等的 stop 不因为「从没开流」而报错。
    EXPECT_TRUE(api.stop_grabbing(handle.value()).ok());
    EXPECT_TRUE(api.stop_grabbing(handle.value()).ok());
    api.destroy_handle(handle.value());
}

TEST(NativeStreamingTest, StartFailsWhenSirmMissing) {
    auto bank = std::make_shared<RegisterBank>();
    bank->store_u64(kAbrmSbrmAddressOffset, kTestSbrmAddress);
    bank->store_u64(kTestSbrmAddress + kSbrmSirmAddressOffset, 0);
    StreamScript script;
    auto api = make_streaming_api(bank, script);
    auto handle = api->create_handle(make_descriptor());
    ASSERT_TRUE(handle.ok()) << handle.error().message;
    ASSERT_TRUE(api->open_device(handle.value()).ok());
    auto started = api->start_grabbing(handle.value());
    ASSERT_FALSE(started.ok());
    EXPECT_EQ(started.error().code, ErrorCode::kNotSupported);
    api->destroy_handle(handle.value());
}

TEST(NativeStreamingTest, SetImageNodeCountRejectsZero) {
    auto bank = std::make_shared<RegisterBank>();
    StreamScript script;
    auto api = make_streaming_api(bank, script);
    auto handle = api->create_handle(make_descriptor());
    ASSERT_TRUE(handle.ok()) << handle.error().message;
    ASSERT_TRUE(api->open_device(handle.value()).ok());
    auto zero = api->set_image_node_count(handle.value(), 0);
    ASSERT_FALSE(zero.ok());
    EXPECT_EQ(zero.error().code, ErrorCode::kInvalidArgument);
    api->destroy_handle(handle.value());
}

TEST(NativeStreamingTest, UnsupportedPixelFormatIsReported) {
    auto bank = std::make_shared<RegisterBank>();
    seed_si_registers(*bank, 16, kUvspLeaderSize, kUvspTrailerSize);
    StreamScript script;
    // Mono10（0x01100003）：10 bit/pixel 打包格式未支持，必须如实报 kNotSupported
    // 而不是当 8 bit 交付。
    std::vector<std::uint8_t> payload(16, 0x77);
    script.frames.push_back(make_wire_frame(43, payload, 4, 4));
    auto api = make_streaming_api(bank, script);
    auto handle = api->create_handle(make_descriptor());
    ASSERT_TRUE(handle.ok()) << handle.error().message;
    ASSERT_TRUE(api->open_device(handle.value()).ok());
    ASSERT_TRUE(api->start_grabbing(handle.value()).ok());
    // 换成 Mono10 的 leader：上一帧保持 Mono8 才能先进入格式检查分支。
    script.frames.clear();
    std::vector<std::uint8_t> bayer = make_leader(43, 4, 4, 0x01100003);
    bayer.insert(bayer.end(), payload.begin(), payload.end());
    const std::vector<std::uint8_t> trailer = make_trailer(payload.size());
    bayer.insert(bayer.end(), trailer.begin(), trailer.end());
    script.frames.push_back(bayer);
    auto frame = api->get_frame(handle.value(), 1000);
    ASSERT_FALSE(frame.ok());
    EXPECT_EQ(frame.error().code, ErrorCode::kNotSupported);
    EXPECT_NE(frame.error().message.find("pixel_format"), std::string::npos);
    EXPECT_TRUE(api->stop_grabbing(handle.value()).ok());
    api->destroy_handle(handle.value());
}

TEST(NativeStreamingTest, BayerRg8LeaderMapsToBayerRg8) {
    auto bank = std::make_shared<RegisterBank>();
    seed_si_registers(*bank, 16, kUvspLeaderSize, kUvspTrailerSize);
    StreamScript script;
    std::vector<std::uint8_t> payload(16, 0x33);
    script.frames.push_back(make_wire_frame(9, payload, 4, 4, kUvspPixelFormatBayerRg8));
    auto api = make_streaming_api(bank, script);
    auto handle = api->create_handle(make_descriptor());
    ASSERT_TRUE(handle.ok()) << handle.error().message;
    ASSERT_TRUE(api->open_device(handle.value()).ok());
    ASSERT_TRUE(api->start_grabbing(handle.value()).ok());
    auto frame = api->get_frame(handle.value(), 1000);
    ASSERT_TRUE(frame.ok()) << frame.error().message;
    // 本机 MV-CS016-10UC（彩色）默认上报 BayerRG8，必须原样映射，不能当 Mono8。
    EXPECT_EQ(frame.value()->info().pixel_format, adapted::PixelFormat::kBayerRG8);
    EXPECT_EQ(frame.value()->info().frame_number, 9U);
    EXPECT_TRUE(api->stop_grabbing(handle.value()).ok());
    api->destroy_handle(handle.value());
}

} // namespace
} // namespace diesel::platform::driver::hikvision::u3v
