#include "livox/livox_api.hpp"

#include "livox/livox_async_control.hpp"

#include <livox_lidar_api.h>
#include <livox_lidar_def.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <string>

namespace diesel::platform::driver::livox::detail {
namespace {

// SDK2 的回调是按类型全局注册的（每个进程一份），与 `LivoxApi` 实例无关。
PacketCallback g_point_callback = nullptr;
void* g_point_user = nullptr;
PacketCallback g_imu_callback = nullptr;
void* g_imu_user = nullptr;
InfoCallback g_info_callback = nullptr;
void* g_info_user = nullptr;

void point_cloud_trampoline(const std::uint32_t handle, const std::uint8_t dev_type,
                            LivoxLidarEthernetPacket* data, void* /*client_data*/) {
    if (g_point_callback == nullptr || data == nullptr) {
        return;
    }
    PacketView view;
    view.handle = handle;
    view.dev_type = dev_type;
    view.data = reinterpret_cast<const std::uint8_t*>(data);
    // SDK 保证回调期间 `data` 指向完整包；`length` 是头 + 载荷的总长度。
    view.size = data->length;
    g_point_callback(g_point_user, view);
}

void imu_trampoline(const std::uint32_t handle, const std::uint8_t dev_type,
                    LivoxLidarEthernetPacket* data, void* /*client_data*/) {
    if (g_imu_callback == nullptr || data == nullptr) {
        return;
    }
    PacketView view;
    view.handle = handle;
    view.dev_type = dev_type;
    view.data = reinterpret_cast<const std::uint8_t*>(data);
    view.size = data->length;
    g_imu_callback(g_imu_user, view);
}

void info_trampoline(const std::uint32_t handle, const LivoxLidarInfo* info,
                     void* /*client_data*/) {
    if (g_info_callback == nullptr || info == nullptr) {
        return;
    }

    // SDK 的 sn/lidar_ip 是定长数组，不保证以 NUL 结尾；复制到本地缓冲。
    // SDK 定长字段为 16 字符，17 = 16 + 结尾 NUL。
    std::array<char, 17> serial{};
    std::array<char, 17> ip_address{};
    std::memcpy(serial.data(), info->sn, sizeof(info->sn));
    std::memcpy(ip_address.data(), info->lidar_ip, sizeof(info->lidar_ip));

    InfoView view;
    view.handle = handle;
    view.dev_type = info->dev_type;
    view.serial = serial.data();
    view.ip_address = ip_address.data();
    g_info_callback(g_info_user, view);
}

/// @brief 把 SDK 回调的 `client_data` 翻译成 (token, 代次)，并把应答交给注册表。
///
/// `client_data` 指向进程级 token 槽（`AwaitRegistry` 类文档），回调用它只读一个
/// `uint64`，**不解引用任何等待方对象**：等待方早已返回、槽位已被复用（代次不同）
/// 时这里也只是记一次迟到，绝不投到新命令上。
/// `complete()` 内部只在注册表锁与短临界区内做字段赋值，不分配、不等待。
void deliver(void* client_data, const Response& response) {
    const std::uint64_t token = token_from_client_data(client_data);
    if (token == 0) {
        return;
    }
    await_globals().registry.complete(token, generation_from_client_data(client_data), response);
}

/// @brief SDK 异步控制回调（`LivoxLidarAsyncControlCallback`）。
///
/// `response == nullptr` 时业务码保持 0（SDK 只给状态不给应答体），失败由 `status` 体现。
void control_callback(livox_status status, std::uint32_t /*handle*/,
                      LivoxLidarAsyncControlResponse* response, void* client_data) {
    Response result;
    result.status = static_cast<std::int32_t>(status);
    result.vendor_code = response != nullptr ? static_cast<std::int32_t>(response->ret_code) : 0;
    result.ok = status == kLivoxLidarStatusSuccess && result.vendor_code == 0;
    deliver(client_data, result);
}

/// @brief 复位命令的应答回调（`LivoxLidarResetCallback`）。
///
/// 应答体 `LivoxLidarResetResponse` 只有 `ret_code`，与 `control_callback` 语义一致，
/// 但回调类型不同，不能复用。
void reset_callback(livox_status status, std::uint32_t /*handle*/,
                    LivoxLidarResetResponse* response, void* client_data) {
    Response result;
    result.status = static_cast<std::int32_t>(status);
    result.vendor_code = response != nullptr ? static_cast<std::int32_t>(response->ret_code) : 0;
    result.ok = status == kLivoxLidarStatusSuccess && result.vendor_code == 0;
    deliver(client_data, result);
}

/// @brief RMC 同步时间命令的应答回调（`LivoxLidarRmcSyncTimeCallBack`）。
///
/// 注意字段名是 `ret`（不是 `ret_code`），取值 succ=0 / fail=1，与 `Response`
/// 「0 表示雷达接受」的约定一致。
void rmc_sync_callback(livox_status status, std::uint32_t /*handle*/,
                       LivoxLidarRmcSyncTimeResponse* response, void* client_data) {
    Response result;
    result.status = static_cast<std::int32_t>(status);
    result.vendor_code = response != nullptr ? static_cast<std::int32_t>(response->ret) : 0;
    result.ok = status == kLivoxLidarStatusSuccess && result.vendor_code == 0;
    deliver(client_data, result);
}

/// @brief 把 `std::string` 写入 SDK 的定长字符数组（保证 NUL 结尾、超长截断）。
void copy_fixed(char* dest, std::size_t capacity, const std::string& value) {
    std::memset(dest, 0, capacity);
    const std::size_t length = value.size() < capacity - 1 ? value.size() : capacity - 1;
    std::memcpy(dest, value.data(), length);
}

Error sdk_error(const char* operation, livox_status status) {
    return make_error(ErrorCode::kSdkError, std::string("Livox ") + operation + " 失败",
                      static_cast<std::int32_t>(status));
}

/// @brief 发命令**之前**检查应答登记是否成功。
///
/// 同时在途命令打满 `AwaitRegistry::kMaxTokens` 时 `ControlWaiter` 拿不到 token，
/// `client_data()` 会是 nullptr。此时必须直接报错返回，绝不能把 nullptr 交给 SDK
/// ——否则 SDK 只能静默丢弃应答，等待方会把它误报成「被雷达拒绝（vendor_code=0）」。
Result<void> ensure_registered(const ControlWaiter& waiter, const char* operation) {
    if (waiter.valid()) {
        return Result<void>::success();
    }
    return make_error(ErrorCode::kSdkError, std::string("Livox ") + operation +
                                                " 无法登记应答等待（同时在途命令已达上限）");
}

/// @brief 下发一条**带应答**的异步控制命令：先查应答登记，再查同步码，最后按 token 等应答。
///
/// 成因见 B7-5：SDK 的 `SetLivoxLidar*` 家族同步返回码只表示「请求已发出」，
/// 设备是否执行要看异步回调里的 `status` / `ret_code`。传 `nullptr` 回调就等于
/// 把设备拒绝静默掉。
///
/// 生命周期（Issue #11）：`client_data` 是进程级 token 槽的地址，不是 `waiter` 的栈地址；
/// `waiter` 返回后 SDK 的迟到回调（含 ~1000 ms 的 `kLivoxLidarStatusTimeout`）只会
/// 落到本条命令的 token 上，被记成迟到或变成明确的 `kSdkError(-4)`。
template <typename Issue>
Result<void> issue_async_control(Issue&& issue, ControlWaiter& waiter, const char* operation) {
    if (const Result<void> registered = ensure_registered(waiter, operation); !registered.ok()) {
        return registered;
    }
    const livox_status status = issue(&control_callback, waiter.client_data());
    if (status != kLivoxLidarStatusSuccess) {
        return sdk_error(operation, status);
    }
    return wait_control(waiter, operation);
}

/// @brief 同 `issue_async_control`，但由调用方指定回调函数。
///
/// 少数 SDK 控制命令的回调类型与 `LivoxLidarAsyncControlCallback` 不同（应答体结构各异），
/// 例如 `LivoxLidarRequestReset` 要 `LivoxLidarResetCallback`。
template <typename Issue>
Result<void> issue_async_control_with(Issue&& issue, ControlWaiter& waiter, const char* operation) {
    if (const Result<void> registered = ensure_registered(waiter, operation); !registered.ok()) {
        return registered;
    }
    const livox_status status = issue(waiter.client_data());
    if (status != kLivoxLidarStatusSuccess) {
        return sdk_error(operation, status);
    }
    return wait_control(waiter, operation);
}

std::string read_c_string(const char* value, std::size_t capacity) {
    std::size_t length = 0;
    while (length < capacity && value[length] != '\0') {
        ++length;
    }
    return std::string(value, length);
}

/// @brief 解析 `QueryLivoxLidarInternalInfo` 的 TLV 负载，提取 IP 配置。
///
/// SDK 头文件只给出 `param_num`，没有总长度；先在 4 字节对齐的分条下扫描，
/// 找不到再按紧凑分条扫描，兼容两种序列化方式。
LidarInternalInfo parse_internal_info(const LivoxLidarDiagInternalInfoResponse& response) {
    LidarInternalInfo info;
    info.param_count = response.param_num;
    for (const std::size_t stride_align : {std::size_t{4}, std::size_t{0}}) {
        const std::uint8_t* cursor = response.data;
        for (std::uint16_t i = 0; i < response.param_num; ++i) {
            std::uint16_t key = 0;
            std::uint16_t length = 0;
            std::memcpy(&key, cursor, sizeof(key));
            std::memcpy(&length, cursor + sizeof(key), sizeof(length));
            const char* value = reinterpret_cast<const char*>(cursor + 2 * sizeof(std::uint16_t));
            if (key == kKeyLidarIpCfg && length > 0) {
                info.ip_address = read_c_string(value, std::min<std::size_t>(length, 16));
                return info;
            }
            const std::size_t base = 4U + length;
            cursor += stride_align == 0 ? base : ((base + stride_align - 1) & ~(stride_align - 1));
        }
    }
    return info;
}

/// @brief `QueryLivoxLidarInternalInfo` 的应答回调（口径与 `control_callback` 不同）。
///
/// 只有「SDK 成功 + 应答体非空 + 业务码 0」才算读回成功；`response == nullptr` 时
/// **不调用** `parse_internal_info`，避免按空指针解析出半初始化内容（读回校验假通过）。
void query_callback(livox_status status, std::uint32_t /*handle*/,
                    LivoxLidarDiagInternalInfoResponse* response, void* client_data) {
    Response result;
    result.status = static_cast<std::int32_t>(status);
    result.vendor_code = response != nullptr ? static_cast<std::int32_t>(response->ret_code) : 0;
    result.ok =
        status == kLivoxLidarStatusSuccess && response != nullptr && response->ret_code == 0;
    if (result.ok) {
        result.info = parse_internal_info(*response);
    }
    deliver(client_data, result);
}

class RealLivoxApi final : public LivoxApi {
  public:
    Result<void> init(const std::string& json_path, const std::string& host_ip) override {
        const bool ok = LivoxLidarSdkInit(json_path.c_str(), host_ip.c_str(), nullptr);
        if (!ok) {
            return make_error(ErrorCode::kSdkError, "LivoxLidarSdkInit 失败: " + json_path);
        }
        return Result<void>();
    }

    void start() override {
        LivoxLidarSdkStart();
    }

    void uninit() override {
        // 先让所有在途等待方立即失败，再拆 SDK。
        //
        // `LivoxLidarSdkUninit()` 不保证回调线程已停（v1.3.1
        // `sdk_core/livox_lidar_sdk.cpp:110-124` 只逐一 Destory，没有「等在途回调归零」），
        // 所以这里**不**等任何回调：等待方拿到 abandon 后立刻返回失败，
        // 之后的回调由注册表按 token 记迟到。注册表与 token 槽随进程存活，不受本调用影响。
        await_globals().registry.abandon_all();
        LivoxLidarSdkUninit();
    }

    void set_point_cloud_callback(PacketCallback callback, void* user) override {
        g_point_callback = callback;
        g_point_user = user;
        SetLivoxLidarPointCloudCallBack(&point_cloud_trampoline, nullptr);
    }

    void set_imu_callback(PacketCallback callback, void* user) override {
        g_imu_callback = callback;
        g_imu_user = user;
        SetLivoxLidarImuDataCallback(&imu_trampoline, nullptr);
    }

    void set_info_change_callback(InfoCallback callback, void* user) override {
        g_info_callback = callback;
        g_info_user = user;
        SetLivoxLidarInfoChangeCallback(&info_trampoline, nullptr);
    }

    Result<void> set_work_mode(std::uint32_t handle, std::uint8_t mode) override {
        ControlWaiter waiter;
        return issue_async_control(
            [&](const LivoxLidarAsyncControlCallback callback, void* client_data) {
                return SetLivoxLidarWorkMode(handle, static_cast<LivoxLidarWorkMode>(mode),
                                             callback, client_data);
            },
            waiter, "SetLivoxLidarWorkMode");
    }

    Result<void> set_point_data_type(std::uint32_t handle, std::uint8_t type) override {
        ControlWaiter waiter;
        return issue_async_control(
            [&](const LivoxLidarAsyncControlCallback callback, void* client_data) {
                return SetLivoxLidarPclDataType(handle, static_cast<LivoxLidarPointDataType>(type),
                                                callback, client_data);
            },
            waiter, "SetLivoxLidarPclDataType");
    }

    Result<void> set_scan_pattern(std::uint32_t handle, std::uint8_t pattern) override {
        ControlWaiter waiter;
        return issue_async_control(
            [&](const LivoxLidarAsyncControlCallback callback, void* client_data) {
                return SetLivoxLidarScanPattern(handle, static_cast<LivoxLidarScanPattern>(pattern),
                                                callback, client_data);
            },
            waiter, "SetLivoxLidarScanPattern");
    }

    Result<void> set_dual_emit(std::uint32_t handle, bool enable) override {
        ControlWaiter waiter;
        return issue_async_control(
            [&](const LivoxLidarAsyncControlCallback callback, void* client_data) {
                return SetLivoxLidarDualEmit(handle, enable, callback, client_data);
            },
            waiter, "SetLivoxLidarDualEmit");
    }

    Result<void> request_reset(std::uint32_t handle) override {
        ControlWaiter waiter;
        return issue_async_control_with(
            [&](void* data) { return LivoxLidarRequestReset(handle, &reset_callback, data); },
            waiter, "LivoxLidarRequestReset");
    }

    Result<void> set_lidar_ip(std::uint32_t handle, const std::string& ip,
                              const std::string& net_mask, const std::string& gateway) override {
        LivoxLidarIpInfo config{};
        copy_fixed(config.ip_addr, sizeof(config.ip_addr), ip);
        copy_fixed(config.net_mask, sizeof(config.net_mask), net_mask);
        copy_fixed(config.gw_addr, sizeof(config.gw_addr), gateway);
        ControlWaiter waiter;
        if (const Result<void> registered = ensure_registered(waiter, "SetLivoxLidarIp");
            !registered.ok()) {
            return registered;
        }
        const livox_status status =
            SetLivoxLidarIp(handle, &config, &control_callback, waiter.client_data());
        if (status != kLivoxLidarStatusSuccess) {
            return sdk_error("SetLivoxLidarIp", status);
        }
        return wait_control(waiter, "SetLivoxLidarIp");
    }

    Result<void> set_install_attitude(std::uint32_t handle, float roll_deg, float pitch_deg,
                                      float yaw_deg, std::int32_t x_mm, std::int32_t y_mm,
                                      std::int32_t z_mm) override {
        LivoxLidarInstallAttitude attitude{};
        attitude.roll_deg = roll_deg;
        attitude.pitch_deg = pitch_deg;
        attitude.yaw_deg = yaw_deg;
        attitude.x = x_mm;
        attitude.y = y_mm;
        attitude.z = z_mm;
        ControlWaiter waiter;
        if (const Result<void> registered =
                ensure_registered(waiter, "SetLivoxLidarInstallAttitude");
            !registered.ok()) {
            return registered;
        }
        const livox_status status = SetLivoxLidarInstallAttitude(
            handle, &attitude, &control_callback, waiter.client_data());
        if (status != kLivoxLidarStatusSuccess) {
            return sdk_error("SetLivoxLidarInstallAttitude", status);
        }
        return wait_control(waiter, "SetLivoxLidarInstallAttitude");
    }

    Result<void> set_pps_sync_mode(std::uint32_t handle, std::uint8_t mode) override {
        ControlWaiter waiter;
        if (const Result<void> registered = ensure_registered(waiter, "SetLivoxLidarPpsSyncMode");
            !registered.ok()) {
            return registered;
        }
        const livox_status status =
            SetLivoxLidarPpsSyncMode(handle, static_cast<LivoxLidarPpsSyncMode>(mode),
                                     &control_callback, waiter.client_data());
        if (status != kLivoxLidarStatusSuccess) {
            return sdk_error("SetLivoxLidarPpsSyncMode", status);
        }
        return wait_control(waiter, "SetLivoxLidarPpsSyncMode");
    }

    Result<void> set_host_port_cfg(std::uint32_t handle, const std::string& host_ip,
                                   std::uint16_t host_port, std::uint16_t lidar_port) override {
        HostPointIPInfo config{};
        copy_fixed(config.host_ip_addr, sizeof(config.host_ip_addr), host_ip);
        config.host_point_data_port = host_port;
        config.lidar_point_data_port = lidar_port;
        ControlWaiter waiter;
        if (const Result<void> registered =
                ensure_registered(waiter, "SetLivoxLidarPointDataHostIPCfg");
            !registered.ok()) {
            return registered;
        }
        const livox_status status = SetLivoxLidarPointDataHostIPCfg(
            handle, &config, &control_callback, waiter.client_data());
        if (status != kLivoxLidarStatusSuccess) {
            return sdk_error("SetLivoxLidarPointDataHostIPCfg", status);
        }
        return wait_control(waiter, "SetLivoxLidarPointDataHostIPCfg");
    }

    Result<void> set_rmc_sync_time(std::uint32_t handle, const std::string& rmc) override {
        ControlWaiter waiter;
        return issue_async_control_with(
            [&](void* data) {
                return SetLivoxLidarRmcSyncTime(handle, rmc.c_str(),
                                                static_cast<std::uint16_t>(rmc.size()),
                                                &rmc_sync_callback, data);
            },
            waiter, "SetLivoxLidarRmcSyncTime");
    }

    Result<LidarInternalInfo> query_internal_info(std::uint32_t handle) override {
        ControlWaiter waiter;
        if (const Result<void> registered =
                ensure_registered(waiter, "QueryLivoxLidarInternalInfo");
            !registered.ok()) {
            return registered.error();
        }
        const livox_status status =
            QueryLivoxLidarInternalInfo(handle, &query_callback, waiter.client_data());
        if (status != kLivoxLidarStatusSuccess) {
            return sdk_error("QueryLivoxLidarInternalInfo", status);
        }
        const Response response = waiter.result(kControlTimeout);
        if (!response.delivered) {
            return make_error(ErrorCode::kTimeout,
                              "Livox QueryLivoxLidarInternalInfo 等待应答超时");
        }
        if (response.status != kAsyncControlSuccess) {
            return make_error(ErrorCode::kSdkError, "Livox QueryLivoxLidarInternalInfo 返回错误",
                              response.status);
        }
        if (!response.ok) {
            return make_error(ErrorCode::kSdkError, "Livox QueryLivoxLidarInternalInfo 返回错误",
                              response.vendor_code);
        }
        return response.info;
    }
};

} // namespace

std::shared_ptr<LivoxApi> make_livox_api() {
    static const std::shared_ptr<LivoxApi> api = std::make_shared<RealLivoxApi>();
    return api;
}

} // namespace diesel::platform::driver::livox::detail
