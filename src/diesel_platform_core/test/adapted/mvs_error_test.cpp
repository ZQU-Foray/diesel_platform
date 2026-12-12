#include <gtest/gtest.h>

#include <cstdint>
#include <string>

#include "diesel/platform/adapted/mvs_error.hpp"

namespace diesel::platform::adapted {
namespace {

/**
 * @brief `docs/driver_hikvision.md` §8 的映射表逐项验证。
 *
 * 这些码决定了上层看到的是「超时」还是「断链」还是「参数错」，
 * 错一个就会导致状态机走错分支（例如把 `MV_E_NODATA` 当致命错误，
 * 会让相机每 100 ms 掉线一次）。
 */
TEST(AdaptedMvsError, MapsDocumentedCodes) {
    EXPECT_EQ(map_mvs_error(mvs_error::kNoData), ErrorCode::kNoData);
    EXPECT_EQ(map_mvs_error(mvs_error::kGcTimeout), ErrorCode::kTimeout);
    EXPECT_EQ(map_mvs_error(mvs_error::kAccessDenied), ErrorCode::kPermissionDenied);
    EXPECT_EQ(map_mvs_error(mvs_error::kParameter), ErrorCode::kInvalidArgument);
    EXPECT_EQ(map_mvs_error(mvs_error::kGcArgument), ErrorCode::kInvalidArgument);
    EXPECT_EQ(map_mvs_error(mvs_error::kSupport), ErrorCode::kNotSupported);
    EXPECT_EQ(map_mvs_error(mvs_error::kNotImplemented), ErrorCode::kNotSupported);
    EXPECT_EQ(map_mvs_error(mvs_error::kHandle), ErrorCode::kInternal);
    EXPECT_EQ(map_mvs_error(mvs_error::kBufOver), ErrorCode::kFrameTooLarge);
    EXPECT_EQ(map_mvs_error(mvs_error::kNoEnoughBuf), ErrorCode::kFrameTooLarge);
    EXPECT_EQ(map_mvs_error(mvs_error::kBusy), ErrorCode::kBusy);
    EXPECT_EQ(map_mvs_error(mvs_error::kLoadLibrary), ErrorCode::kSdkUnavailable);
    EXPECT_EQ(map_mvs_error(mvs_error::kUdpRecvData), ErrorCode::kDisconnected);
}

/// @brief 损坏帧是 SDK 错误而非断链：驱动要计数但不能据此把相机下线。
TEST(AdaptedMvsError, AbnormalImageIsSdkError) {
    EXPECT_EQ(map_mvs_error(mvs_error::kAbnormalImage), ErrorCode::kSdkError);
    EXPECT_EQ(map_mvs_error(mvs_error::kResource), ErrorCode::kSdkError);
}

/// @brief 未收录的码一律归一为 `kSdkError`，不得落到 `kOk`。
TEST(AdaptedMvsError, UnknownCodeBecomesSdkError) {
    EXPECT_EQ(map_mvs_error(0x80009999U), ErrorCode::kSdkError);
    EXPECT_EQ(map_mvs_error(0U), ErrorCode::kSdkError);
}

/**
 * @brief `vendor_code` 按位保真，诊断时才能回查 SDK 手册。
 *
 * `MV_E_*` 都 ≥ 0x8000_0000，int32 下为负值；
 * 这里断言转回 uint32 后与原始码一致。
 */
TEST(AdaptedMvsError, VendorCodeKeepsBitPattern) {
    const auto error =
        make_mvs_error(ErrorCode::kDisconnected, "链路断开", mvs_error::kUdpRecvData);

    EXPECT_EQ(static_cast<std::uint32_t>(error.vendor_code), mvs_error::kUdpRecvData);
    EXPECT_LT(error.vendor_code, 0);
}

/// @brief `mvs_failure()` 的消息要同时带上下文与十六进制原始码。
TEST(AdaptedMvsError, FailureMessageCarriesContextAndVendorCode) {
    const auto error = mvs_failure("MV_CC_OpenDevice", mvs_error::kUdpRecvData);

    EXPECT_EQ(error.code, ErrorCode::kDisconnected);
    EXPECT_NE(error.message.find("MV_CC_OpenDevice"), std::string::npos);
    EXPECT_NE(error.message.find("0x80000214"), std::string::npos);
}

/// @brief 成功码（0）在没有 SDK 上下文时也要表现为失败，避免静默通过。
TEST(AdaptedMvsError, FailureWithZeroCodeIsStillFailure) {
    const auto error = mvs_failure("MV_CC_StopGrabbing", 0U);

    EXPECT_FALSE(error.ok());
    EXPECT_EQ(error.code, ErrorCode::kSdkError);
}

/**
 * @brief `mvs_failure()` 全码保真：映射后的错误码与原始码都要原样带出。
 *
 * 逐位比较 int32 位模式，防止有人把 `vendor_code` 当成 `int16_t` 截断。
 */
TEST(AdaptedMvsError, FailureKeepsEveryVendorCodeBitPattern) {
    constexpr std::uint32_t kCodes[] = {
        mvs_error::kHandle,    mvs_error::kSupport,     mvs_error::kBufOver, mvs_error::kGcArgument,
        mvs_error::kGcTimeout, mvs_error::kUdpRecvData, 0x80009999U,
    };

    for (const std::uint32_t code : kCodes) {
        const auto error = mvs_failure("MV_CC_Test", code);
        EXPECT_EQ(static_cast<std::uint32_t>(error.vendor_code), code);
        EXPECT_EQ(error.code, map_mvs_error(code));
        EXPECT_FALSE(error.ok());
    }
}

/**
 * @brief 全码保真：类内收录的每一个 `MV_E_*` 都要转回原始位模式，且映射结果自洽。
 *
 * 单独覆盖 0x8000_0000（`MV_E_HANDLE`，int32 下是 INT32_MIN）——符号位翻转最容易被
 * 「负数转正数」类截断写错，而它恰好是 `mvs_error::kHandle`。
 */
TEST(AdaptedMvsError, EveryKnownCodeRoundTripsThroughInt32) {
    constexpr std::uint32_t kAll[] = {
        mvs_error::kHandle,       mvs_error::kSupport,       mvs_error::kBufOver,
        mvs_error::kParameter,    mvs_error::kResource,      mvs_error::kNoData,
        mvs_error::kNoEnoughBuf,  mvs_error::kAbnormalImage, mvs_error::kLoadLibrary,
        mvs_error::kGcArgument,   mvs_error::kGcTimeout,     mvs_error::kNotImplemented,
        mvs_error::kAccessDenied, mvs_error::kBusy,          mvs_error::kUdpRecvData,
    };

    for (const std::uint32_t code : kAll) {
        const auto error = make_mvs_error(map_mvs_error(code), "mvs", code);
        EXPECT_EQ(static_cast<std::uint32_t>(error.vendor_code), code) << code;
        EXPECT_LT(error.vendor_code, 0) << code;
        EXPECT_NE(error.code, ErrorCode::kOk) << code;
    }
}

} // namespace
} // namespace diesel::platform::adapted