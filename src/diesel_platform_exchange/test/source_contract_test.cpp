#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <thread>

#include "diesel/platform/exchange/binding.hpp"
#include "diesel/platform/exchange/ipc.hpp"
#include "fake_device.hpp"

namespace diesel::platform::exchange {
namespace {

/// @brief 契约 §6.1：同一 Device 上的第二个 Source 必须显式失败。
TEST(SourceContractTest, SecondSourceOnSameCameraIsRejected) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());

    auto first = make_source(camera);
    ASSERT_TRUE(first.ok()) << first.error().message;

    auto second = make_source(camera);
    ASSERT_FALSE(second.ok());
    EXPECT_EQ(second.error().code, ErrorCode::kInvalidArgument);
    EXPECT_NE(second.error().message.find("device already bound"), std::string::npos)
        << second.error().message;
}

/// @brief 契约 §6.1：第一个 Source 析构后解绑，同一 Device 可再次构造。
TEST(SourceContractTest, CameraSourceCanBeRebuiltAfterDestruction) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());

    {
        auto first = make_source(camera);
        ASSERT_TRUE(first.ok()) << first.error().message;
        EXPECT_FALSE(make_source(camera).ok());
    }

    auto rebuilt = make_source(camera);
    ASSERT_TRUE(rebuilt.ok()) << rebuilt.error().message;
    EXPECT_EQ(rebuilt.value()->name(), "device:FAKE-CAM-0001");
}

/// @brief 契约 §6.1：雷达同样一 Device 一 Source，析构后可重新构造。
TEST(SourceContractTest, SecondSourceOnSameLidarIsRejectedAndUnbinds) {
    auto lidar = std::make_shared<test::FakeLidar>();
    ASSERT_TRUE(lidar->open().ok());
    ASSERT_TRUE(lidar->start().ok());

    {
        auto first = make_source(lidar);
        ASSERT_TRUE(first.ok()) << first.error().message;

        auto second = make_source(lidar);
        ASSERT_FALSE(second.ok());
        EXPECT_EQ(second.error().code, ErrorCode::kInvalidArgument);
        EXPECT_NE(second.error().message.find(kDeviceAlreadyBoundMessage), std::string::npos)
            << second.error().message;
    }

    auto rebuilt = make_source(lidar);
    ASSERT_TRUE(rebuilt.ok()) << rebuilt.error().message;
}

/// @brief 绑定表以 Device 为键：两个不同 Device 各自可有 Source。
TEST(SourceContractTest, DistinctDevicesBindIndependently) {
    auto first_camera = std::make_shared<test::FakeCamera>();
    auto second_camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(first_camera->open().ok());
    ASSERT_TRUE(first_camera->start().ok());
    ASSERT_TRUE(second_camera->open().ok());
    ASSERT_TRUE(second_camera->start().ok());

    auto first = make_source(first_camera);
    auto second = make_source(second_camera);
    ASSERT_TRUE(first.ok()) << first.error().message;
    ASSERT_TRUE(second.ok()) << second.error().message;
}

/// @brief 空指针不是「已被绑定」：返回 kInvalidArgument 且不占用绑定表。
TEST(SourceContractTest, NullDeviceIsInvalidArgument) {
    auto null_camera = make_source(std::shared_ptr<adapted::Camera>());
    ASSERT_FALSE(null_camera.ok());
    EXPECT_EQ(null_camera.error().code, ErrorCode::kInvalidArgument);

    auto null_lidar = make_source(std::shared_ptr<adapted::Lidar>());
    ASSERT_FALSE(null_lidar.ok());
    EXPECT_EQ(null_lidar.error().code, ErrorCode::kInvalidArgument);
}

/// @brief Source 在绑定期内持有设备强引用：调用方提前释放 shared_ptr 不影响读取。
TEST(SourceContractTest, SourceKeepsDeviceAlive) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());
    std::weak_ptr<test::FakeCamera> weak = camera;

    auto source = make_source(camera);
    ASSERT_TRUE(source.ok()) << source.error().message;
    camera.reset();
    EXPECT_FALSE(weak.expired()) << "Source must keep the device alive while bound";

    source.value().reset();
    EXPECT_TRUE(weak.expired()) << "unbind must release the device reference";
}

/// @brief 探测：此刻绑定表是否仍登记着 `key`（只读，不改变占用状态）。
///
/// 直接查询注册表而不是「试着再绑一次」：`BindingGuard` 在 `keep_alive_` 为空时
/// 不登记条目、`bind()` 直接返回成功，用试绑做探针会永远得出「空闲」的假绿结论。
inline bool registry_holds(const void* key) {
    return detail::is_device_bound(key);
}

/// @brief 析构那一刻「绑定表是否仍持有我」的观测值（设备对象已销毁，故存在外部）。
struct DestructionProbe {
    bool bound_at_destruction = false;
};

/// @brief 改造测试相机/雷达，把析构观测值写进外部探针。
template <typename Base> class ProbeDevice final : public Base {
  public:
    explicit ProbeDevice(DestructionProbe& probe) : probe_(probe) {
    }

    ~ProbeDevice() override {
        // 解绑先于这里的条件是成员顺序契约：`binding_` 声明在 `device_` 之后。
        probe_.bound_at_destruction = registry_holds(static_cast<const Base*>(this));
    }

  private:
    DestructionProbe& probe_;
};

/// @brief 绑定失败不抢别人的绑定：第二个 Source 失败后，第一个仍持有绑定。
TEST(SourceContractTest, RejectedSecondSourceDoesNotDisturbFirstBinding) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());

    auto first = make_source(camera);
    ASSERT_TRUE(first.ok()) << first.error().message;
    auto second = make_source(camera);
    ASSERT_FALSE(second.ok());
    // 失败者没有「释放掉」第一个的条目：第三个仍然被拒。
    auto third = make_source(camera);
    ASSERT_FALSE(third.ok());
    EXPECT_EQ(third.error().code, ErrorCode::kInvalidArgument);
    EXPECT_NE(third.error().message.find(kDeviceAlreadyBoundMessage), std::string::npos)
        << third.error().message;

    // 第一个还在：析构它之后才轮到重新绑定。
    first.value().reset();
    EXPECT_TRUE(make_source(camera).ok());
}

/// @brief 绑定与 Source 生命周期严格等价：守卫未登记（未调用 bind）时析构不解绑。
///
/// 这是「先构造、后登记」方案的核心不变式：`BindingGuard` 默认不拥有任何条目，
/// 只有 `bind()` 成功之后才接管解绑责任，因此构造中途失败不会误删别人的条目。
TEST(SourceContractTest, UnregisteredGuardDoesNotUnbind) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());
    auto owner = make_source(camera);
    ASSERT_TRUE(owner.ok()) << owner.error().message;

    {
        detail::BindingGuard guard(camera.get(), std::shared_ptr<const void>(camera, camera.get()));
        // 没有 bind()：析构时不得解绑。
    }
    EXPECT_FALSE(make_source(camera).ok()) << "an unregistered guard must not unbind";

    // 登记失败的守卫同样不解绑别人的条目。
    {
        detail::BindingGuard guard(camera.get(), std::shared_ptr<const void>(camera, camera.get()));
        EXPECT_FALSE(guard.bind("device:rival").ok());
    }
    EXPECT_FALSE(make_source(camera).ok()) << "a failed bind must not unbind";

    owner.value().reset();
    EXPECT_TRUE(make_source(camera).ok());
}

/// @brief P2-4：Source 析构时解绑必须先于设备析构，设备不在绑定表互斥锁内被销毁。
///
/// 顺序契约：`PassthroughSource::binding_` 声明在 `device_` 之后 → 守卫先析构
/// → 解绑时 `device_` 仍在，设备随后在锁外、且在绑定表不再登记它之后析构。
///
/// **变异核验结论（2026-12-10）**：把 `binding_` 挪回私有段第一行并同步 ctor 顺序，
/// 本用例仍然通过——安全性并不依赖成员声明顺序，而来自 `BindingGuard::release()`
/// 的顺序（先 `unbind_device()`、后 `keep_alive_.reset()`）：解绑时守卫自己那份
/// 强引用还在，绑定表 `erase` 销毁的 `keep_alive` 因此永远不是最后一份，`~Device`
/// 不会落在绑定表互斥锁内。成员顺序仍保持「守卫最后声明」，是为了让这条契约在
/// 源码上可读、并使设备在解绑之后才释放。
///
/// 因此本用例守住的是「设备析构那一刻绑定表已不再登记它」这个可观测结果；它**不能**
/// 单独充当成员顺序的回归守卫（顺序错误时也会通过）。
TEST(SourceContractTest, UnbindCompletesBeforeDeviceDestruction) {
    DestructionProbe observed;
    auto camera = std::make_shared<ProbeDevice<test::FakeCamera>>(observed);
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());
    std::weak_ptr<ProbeDevice<test::FakeCamera>> weak = camera;

    {
        auto source = make_source(camera);
        ASSERT_TRUE(source.ok()) << source.error().message;
        // 丢弃调用方持有：强引用只剩 Source 与绑定表两份。
        camera.reset();
        EXPECT_FALSE(weak.expired()) << "the Source must keep the device alive while bound";
    }

    ASSERT_TRUE(weak.expired()) << "Source destruction must reach the device destructor";
    // 只有设备确实被销毁后该观测值才有意义：false = 解绑先于最后一强引用释放。
    EXPECT_FALSE(observed.bound_at_destruction)
        << "device was destroyed while the binding table still held its entry "
           "(unbind ran after the last strong reference was released)";
}

/// @brief 同一契约的 lidar 侧复核：`~Source` 后设备在解绑之后销毁。
TEST(SourceContractTest, UnbindCompletesBeforeLidarDestruction) {
    DestructionProbe observed;
    auto lidar = std::make_shared<ProbeDevice<test::FakeLidar>>(observed);
    ASSERT_TRUE(lidar->open().ok());
    ASSERT_TRUE(lidar->start().ok());
    std::weak_ptr<ProbeDevice<test::FakeLidar>> weak = lidar;

    {
        auto source = make_source(lidar);
        ASSERT_TRUE(source.ok()) << source.error().message;
        lidar.reset();
        EXPECT_FALSE(weak.expired());
    }
    ASSERT_TRUE(weak.expired());
    EXPECT_FALSE(observed.bound_at_destruction)
        << "lidar was destroyed while still registered in the binding table";
}

/// @brief 「设备析构」与「另一线程 `bind_device()`」交叉顺序的观测值。
///
/// 放在设备外部（栈上）：设备对象销毁后仍要读取这些原子量，不能挂在设备成员上。
struct ConcurrentBindProbe {
    std::atomic<bool> destruction_entered{false};
    std::atomic<bool> bind_finished{false};
    std::atomic<bool> bind_succeeded{false};
    std::atomic<bool> saw_bind_finish{false};
    std::atomic<bool> destroyed{false};
};

/// @brief 析构里等待「另一线程完成 `bind()`」的探针相机，用于锁定**锁外析构**契约。
///
/// 不用固定 sleep 制造窗口，而是用两个原子量握手：
/// 1. 析构入口置 `destruction_entered`；见证线程只在看到它之后才调用
///    `bind_device()`——保证 `bind()` 一定与本次析构重叠，不会抢在解绑之前完成；
/// 2. 析构等待 `bind_finished`（上限 `kBoundedWait`），记录是否等到。
/// 修复后绑定表互斥锁在析构前已释放，`bind()` 毫秒级返回；修复前析构在锁内执行，
/// `bind()` 被同一把非递归 mutex 挡住，只能等到上限——于是「卡死」变成确定的
/// 断言失败（`saw_bind_finish == false`），而不是让整个 ctest 静默挂住。
class BindDuringDestructionProbe final : public test::FakeCamera {
  public:
    /// @brief 等待上限：只约束「修复前」的失败路径，修复后不产生等待。
    ///
    /// 取 10 s 是因为 audit.sh 用 `ctest -j24` 并发跑、留足调度余量；这是本用例的
    /// 内部预算，不是产品参数。
    static constexpr std::chrono::seconds kBoundedWait{10};

    explicit BindDuringDestructionProbe(ConcurrentBindProbe& probe) : probe_(probe) {
    }

    ~BindDuringDestructionProbe() override {
        probe_.destruction_entered.store(true, std::memory_order_release);
        const auto deadline = std::chrono::steady_clock::now() + kBoundedWait;
        while (!probe_.bind_finished.load(std::memory_order_acquire) &&
               std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        probe_.saw_bind_finish.store(probe_.bind_finished.load(std::memory_order_acquire),
                                     std::memory_order_release);
        probe_.destroyed.store(true, std::memory_order_release);
    }

  private:
    ConcurrentBindProbe& probe_;
};

/// @brief P2-4：直接调用公开的 `unbind_device()` 时，设备析构也必须在绑定表互斥锁外。
///
/// 绕过 `BindingGuard`（没有守卫那份强引用垫底），让绑定表条目充当设备的最后一份
/// 强引用：
/// - 本线程调 `unbind_device()`；
/// - 见证线程在 `~Device` 已开始之后调 `bind_device()` 绑定另一台设备。
/// 断言 `~Device` 观测到 `bind()` 在析构返回前完成。
///
/// 修复前：`erase()` 在 `mutex_` 持锁期间销毁条目 → `~Device` 在锁内执行，见证线程
/// 的 `bind()` 被同一把非递归 mutex 挡住，直到析构返回才可能继续，`saw_bind_finish`
/// 必为 false（等待到上限后失败）。
/// 修复后：条目在锁内被摘出、锁释放后才析构 → `bind()` 在析构进行中即可返回。
TEST(SourceContractTest, DirectUnbindDestroysDeviceOutsideBindingMutex) {
    ConcurrentBindProbe probe;
    auto camera = std::make_shared<BindDuringDestructionProbe>(probe);
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());
    const void* camera_key = camera.get();

    // 第二台设备先分配好：两个键地址必然不同，见证线程只做 bind。
    auto other = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(other->open().ok());
    const void* other_key = other.get();

    ASSERT_TRUE(detail::bind_device(camera_key, "device:probe",
                                    std::shared_ptr<const void>(camera, camera.get()))
                    .ok());
    // 丢掉调用方强引用：条目里的 keep_alive 成为最后一份，unbind 摘出的条目析构
    // 会触发 `~BindDuringDestructionProbe`。
    camera.reset();

    std::thread binder([&probe, other, other_key] {
        while (!probe.destruction_entered.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        const Result<void> bound = detail::bind_device(
            other_key, "device:other", std::shared_ptr<const void>(other, other.get()));
        probe.bind_succeeded.store(bound.ok(), std::memory_order_release);
        probe.bind_finished.store(true, std::memory_order_release);
    });

    detail::unbind_device(camera_key);
    binder.join();

    EXPECT_TRUE(probe.destroyed.load(std::memory_order_acquire))
        << "unbind_device() must release the device (the entry held its last strong reference)";
    EXPECT_TRUE(probe.saw_bind_finish.load(std::memory_order_acquire))
        << "device was destroyed while the binding-table mutex was held: a concurrent "
           "bind_device() could not complete until the destructor returned";
    EXPECT_TRUE(probe.bind_succeeded.load(std::memory_order_acquire));
    EXPECT_FALSE(detail::is_device_bound(camera_key));

    detail::unbind_device(other_key);
}

/// @brief `unbind_device()` 可重复调用：第二次是 no-op，不会误删别人的条目。
TEST(SourceContractTest, DirectUnbindIsIdempotent) {
    auto first = std::make_shared<test::FakeCamera>();
    auto second = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(first->open().ok());
    ASSERT_TRUE(second->open().ok());

    auto first_key = first.get();
    auto second_key = second.get();
    ASSERT_TRUE(detail::bind_device(first_key, "device:first",
                                    std::shared_ptr<const void>(first, first.get()))
                    .ok());
    ASSERT_TRUE(detail::bind_device(second_key, "device:second",
                                    std::shared_ptr<const void>(second, second.get()))
                    .ok());

    detail::unbind_device(first_key);
    detail::unbind_device(first_key);
    EXPECT_FALSE(detail::is_device_bound(first_key));
    EXPECT_TRUE(detail::is_device_bound(second_key))
        << "a repeated unbind must not disturb other entries";

    detail::unbind_device(second_key);
}

} // namespace
} // namespace diesel::platform::exchange
