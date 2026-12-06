#include "livox/livox_runtime.hpp"

#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>

#include "diesel/platform/time/clock.hpp"
#include "livox/config_json.hpp"

namespace diesel::platform::driver::livox::detail {
namespace {

/// @brief 副本为空或未发布（`nullptr`）都视为「还没有真实值」。
bool is_blank(const std::shared_ptr<const std::string>& value) noexcept {
    return value == nullptr || value->empty();
}

} // namespace

void CallbackSink::push(const PacketView& packet) noexcept {
    if (!active.load(std::memory_order_acquire)) {
        return;
    }
    if (queue == nullptr) {
        return;
    }
    if (packet.data == nullptr || packet.size < kPacketHeaderBytes ||
        packet.size > max_packet_bytes) {
        packets_dropped.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    PacketSlot slot;
    slot.handle = packet.handle;
    slot.dev_type = packet.dev_type;
    slot.length = static_cast<std::uint16_t>(packet.size);
    slot.receive_steady_ns =
        static_cast<std::uint64_t>(time::SteadyClock().now().nanoseconds_since_epoch());
    slot.receive_wall_ns =
        static_cast<std::uint64_t>(time::SystemClock().now().nanoseconds_since_epoch());
    std::memcpy(slot.data.data(), packet.data, packet.size);

    if (!queue->try_push(std::move(slot))) {
        packets_dropped.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    packets_received.fetch_add(1, std::memory_order_relaxed);
    bytes_received.fetch_add(packet.size, std::memory_order_relaxed);
}

LivoxRuntime& LivoxRuntime::instance() {
    static LivoxRuntime runtime;
    return runtime;
}

LivoxRuntime::LivoxRuntime() noexcept {
    clear_slots();
}

Result<void> LivoxRuntime::acquire(const hal::LidarConfig& config,
                                   const std::shared_ptr<LivoxApi>& api) {
    if (api == nullptr) {
        return make_error(ErrorCode::kInvalidArgument, "Livox SDK 函数表为空");
    }

    std::lock_guard<std::mutex> lock(mutex_);

    if (ref_count_ == 0) {
        std::string path = config.config_json_path;
        if (path.empty()) {
            if (!is_valid_ipv4(config.host_ip)) {
                return make_error(ErrorCode::kInvalidArgument, "生成 Livox 配置需要合法的 host_ip");
            }
            if (!is_local_ipv4(config.host_ip)) {
                return make_error(ErrorCode::kInvalidArgument,
                                  "host_ip 不在本机网卡上: " + config.host_ip);
            }
            path = default_config_path(config.runtime_dir, config.host_ip);
            const Result<void> written = write_config_json(path, config.host_ip);
            if (!written.ok()) {
                return written;
            }
        } else if (!std::filesystem::exists(path)) {
            return make_error(ErrorCode::kInvalidArgument, "Livox 配置文件不存在: " + path);
        }

        const Result<void> initialized = api->init(path, config.host_ip);
        if (!initialized.ok()) {
            return initialized;
        }

        api->set_point_cloud_callback(&LivoxRuntime::packet_dispatch, this);
        api->set_imu_callback(&LivoxRuntime::packet_dispatch, this);
        api->set_info_change_callback(&LivoxRuntime::info_dispatch, this);
        api->start();

        api_ = api;
        json_path_ = std::move(path);
    } else if (api_.get() != api.get()) {
        return make_error(ErrorCode::kNotSupported,
                          "Livox SDK 已由另一个函数表初始化，进程内只允许一个实例");
    }

    ++ref_count_;
    return Result<void>();
}

void LivoxRuntime::release() {
    std::shared_ptr<LivoxApi> api;
    std::vector<std::shared_ptr<CallbackSink>> graveyard;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (ref_count_ == 0) {
            return;
        }
        --ref_count_;
        if (ref_count_ > 0) {
            return;
        }

        api = std::move(api_);
        api_.reset();
        json_path_.clear();
        clear_slots();
        graveyard = std::move(graveyard_);
        graveyard_.clear();
    }

    // SDK 反初始化会停止回调线程；墓地中的 sink 必须活到 Uninit 返回之后。
    if (api != nullptr) {
        api->uninit();
    }
}

Result<void> LivoxRuntime::attach(const std::shared_ptr<CallbackSink>& sink) {
    if (sink == nullptr || sink->queue == nullptr) {
        return make_error(ErrorCode::kInvalidArgument, "Livox 回调接收器或队列为空");
    }

    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& slot : slots_) {
        CallbackSink* expected = nullptr;
        if (slot.compare_exchange_strong(expected, sink.get(), std::memory_order_acq_rel)) {
            return Result<void>();
        }
    }
    return make_error(ErrorCode::kBusy, "Livox handle 路由表已满");
}

void LivoxRuntime::detach(const std::shared_ptr<CallbackSink>& sink) {
    if (sink == nullptr) {
        return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    sink->active.store(false, std::memory_order_release);

    for (auto& slot : slots_) {
        CallbackSink* current = sink.get();
        slot.compare_exchange_strong(current, nullptr, std::memory_order_acq_rel);
    }

    // 不能立即销毁：SDK 回调可能仍持有该指针。
    graveyard_.push_back(sink);
}

void LivoxRuntime::reset_for_testing() {
    std::shared_ptr<LivoxApi> api;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        api = std::move(api_);
        api_.reset();
        ref_count_ = 0;
        clear_slots();
        graveyard_.clear();
    }
    if (api != nullptr) {
        api->uninit();
    }
}

void LivoxRuntime::packet_dispatch(void* user, const PacketView& packet) {
    static_cast<LivoxRuntime*>(user)->on_packet(packet);
}

void LivoxRuntime::info_dispatch(void* user, const InfoView& info) {
    static_cast<LivoxRuntime*>(user)->on_info(info);
}

void LivoxRuntime::on_packet(const PacketView& packet) noexcept {
    CallbackSink* sink = find(packet.handle);
    if (sink == nullptr) {
        return;
    }
    sink->push(packet);
}

void LivoxRuntime::on_info(const InfoView& info) {
    CallbackSink* sink = find(info.handle);
    if (sink == nullptr) {
        // InfoChange 的 handle 是 SDK 的 s_addr；与按 IP 预绑定的 handle 可能字节序不同，
        // 因此这里按 serial / IP 再匹配一次，并覆盖为 SDK 的实际 handle。
        for (auto& slot : slots_) {
            CallbackSink* candidate = slot.load(std::memory_order_acquire);
            if (candidate == nullptr || !candidate->active.load(std::memory_order_relaxed)) {
                continue;
            }

            const std::shared_ptr<const std::string> candidate_serial =
                std::atomic_load_explicit(&candidate->serial, std::memory_order_acquire);
            const std::shared_ptr<const std::string> candidate_ip =
                std::atomic_load_explicit(&candidate->ip_address, std::memory_order_acquire);

            const bool serial_matches = candidate_serial != nullptr && !candidate_serial->empty() &&
                                        info.serial != nullptr && *candidate_serial == info.serial;
            const bool ip_matches = candidate_ip != nullptr && !candidate_ip->empty() &&
                                    info.ip_address != nullptr && *candidate_ip == info.ip_address;
            if (!serial_matches && !ip_matches) {
                continue;
            }

            candidate->handle.store(info.handle, std::memory_order_release);
            sink = candidate;
            break;
        }
    }

    if (sink == nullptr) {
        return;
    }

    sink->dev_type.store(info.dev_type, std::memory_order_relaxed);
    // 只在为空时补齐：读取 → 构造新副本 → 发布。并发回调最多各自发布一份等价副本，
    // 不会撕裂字符串，也不需要加锁。
    if (info.serial != nullptr && is_blank(std::atomic_load_explicit(
                                      &sink->serial, std::memory_order_acquire))) {
        std::atomic_store_explicit(
            &sink->serial, std::make_shared<const std::string>(info.serial),
            std::memory_order_release);
    }
    if (info.ip_address != nullptr && is_blank(std::atomic_load_explicit(
                                          &sink->ip_address, std::memory_order_acquire))) {
        std::atomic_store_explicit(
            &sink->ip_address, std::make_shared<const std::string>(info.ip_address),
            std::memory_order_release);
    }
    sink->info_received.store(true, std::memory_order_release);
}

CallbackSink* LivoxRuntime::find(std::uint32_t handle) const noexcept {
    for (const auto& slot : slots_) {
        CallbackSink* sink = slot.load(std::memory_order_acquire);
        if (sink != nullptr && sink->handle.load(std::memory_order_relaxed) == handle) {
            return sink;
        }
    }
    return nullptr;
}

void LivoxRuntime::clear_slots() noexcept {
    for (auto& slot : slots_) {
        slot.store(nullptr, std::memory_order_release);
    }
}

} // namespace diesel::platform::driver::livox::detail
