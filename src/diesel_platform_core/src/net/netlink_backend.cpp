#include "diesel/platform/net/netlink_backend.hpp"

#include <linux/if_link.h>
#include <linux/netlink.h>
#include <linux/rtnetlink.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <arpa/inet.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "netlink_wire.hpp"

namespace diesel::platform::net {
namespace {

/// @brief 绑定到 NETLINK_ROUTE 的只读单播 socket。
///
/// 必须显式 bind：不 bind 时内核用「首个发送者的 nl_pid」自动绑定，多个进程可能争用
/// 同一个 pid，且无法用 getsockname 取回内核分配的端口号去校验回包。nl_groups = 0
/// 表示不订阅任何多播组——订阅 RTNLGRP_LINK 会让其他进程的链路事件混进应答流。
class NetlinkSocket {
  public:
    NetlinkSocket() : fd_(::socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC, NETLINK_ROUTE)) {
        if (fd_ < 0) {
            return;
        }
        int off = 0;
        (void)::setsockopt(fd_, SOL_NETLINK, NETLINK_EXT_ACK, &off, sizeof(off));
        (void)::setsockopt(fd_, SOL_NETLINK, NETLINK_CAP_ACK, &off, sizeof(off));
        sockaddr_nl local{};
        local.nl_family = AF_NETLINK;
        local.nl_pid = 0; // 0 = 让内核分配唯一端口号
        local.nl_groups = 0;
        if (::bind(fd_, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) != 0) {
            const int saved = errno;
            ::close(fd_);
            fd_ = -1;
            errno = saved;
            return;
        }
        socklen_t length = sizeof(local);
        if (::getsockname(fd_, reinterpret_cast<sockaddr*>(&local), &length) != 0) {
            const int saved = errno;
            ::close(fd_);
            fd_ = -1;
            errno = saved;
            return;
        }
        port_id_ = local.nl_pid;
    }
    ~NetlinkSocket() {
        if (fd_ >= 0) {
            ::close(fd_);
        }
    }
    NetlinkSocket(const NetlinkSocket&) = delete;
    NetlinkSocket& operator=(const NetlinkSocket&) = delete;

    bool valid() const {
        return fd_ >= 0;
    }

    int fd() const {
        return fd_;
    }

    /// @brief 内核分配的本地端口号（= 请求头的 nlmsg_pid）。
    std::uint32_t port_id() const {
        return port_id_;
    }

  private:
    int fd_;
    std::uint32_t port_id_ = 0;
};

void add_attr(std::vector<char>& buffer, std::uint16_t type, const void* data,
              std::uint16_t length) {
    // 显式按 4 字节对齐计算长度，避免依赖 RTA_ALIGN 宏的推断。
    const std::size_t aligned_payload = (static_cast<std::size_t>(length) + 3U) & ~std::size_t{3U};
    const std::size_t offset = buffer.size();
    buffer.resize(offset + sizeof(rtattr) + aligned_payload, 0);

    rtattr attr{};
    attr.rta_type = type;
    attr.rta_len = static_cast<std::uint16_t>(RTA_LENGTH(length));
    std::memcpy(buffer.data() + offset, &attr, sizeof(attr));
    if (length > 0) {
        std::memcpy(buffer.data() + offset + sizeof(attr), data, length);
    }
}

std::size_t begin_nested(std::vector<char>& buffer, std::uint16_t type) {
    rtattr attr{};
    attr.rta_type = type;
    attr.rta_len = static_cast<std::uint16_t>(RTA_LENGTH(0));
    const std::size_t offset = buffer.size();
    buffer.resize(offset + sizeof(attr), 0);
    std::memcpy(buffer.data() + offset, &attr, sizeof(attr));
    return offset;
}

void end_nested(std::vector<char>& buffer, std::size_t offset) {
    auto* attr = reinterpret_cast<rtattr*>(buffer.data() + offset);
    attr->rta_len = static_cast<std::uint16_t>(buffer.size() - offset);
}

// 发送与收包逻辑已整块移到 netlink_wire.cpp::send_and_await_ack（B6-5）；
// B2 侧残留的 send_request 与之重复且无 seq/超时校验，此处不保留。
Result<void> map_errno(int error, const std::string& what) {
    return detail::map_errno(error, what);
}

std::uint32_t index_of(const std::string& name) {
    return ::if_nametoindex(name.c_str());
}

class NetlinkBackend final : public NetBackend {
  public:
    BackendKind kind() const override {
        return BackendKind::kNetlink;
    }

    Result<void> ensure_bridge(const std::string& bridge) override {
        if (index_of(bridge) != 0) {
            return set_up(bridge);
        }
        std::vector<char> request(NLMSG_SPACE(sizeof(ifinfomsg)), 0);
        auto* header = reinterpret_cast<nlmsghdr*>(request.data());
        header->nlmsg_len = NLMSG_LENGTH(sizeof(ifinfomsg));
        header->nlmsg_type = RTM_NEWLINK;
        header->nlmsg_flags = NLM_F_REQUEST | NLM_F_ACK | NLM_F_CREATE | NLM_F_EXCL;
        auto* info = reinterpret_cast<ifinfomsg*>(NLMSG_DATA(header));
        info->ifi_family = AF_UNSPEC;

        add_attr(request, IFLA_IFNAME, bridge.c_str(),
                 static_cast<std::uint16_t>(bridge.size() + 1));
        const std::size_t linkinfo = begin_nested(request, IFLA_LINKINFO);
        const char kind[] = "bridge";
        add_attr(request, IFLA_INFO_KIND, kind, sizeof(kind));
        end_nested(request, linkinfo);
        header->nlmsg_len = static_cast<std::uint32_t>(request.size());

        auto created = send(request, "创建桥 " + bridge);
        if (!created.ok()) {
            return created.error();
        }
        return set_up(bridge);
    }

    Result<void> set_slave(const std::string& iface, const std::string& bridge) override {
        const std::uint32_t iface_index = index_of(iface);
        const std::uint32_t bridge_index = index_of(bridge);
        if (iface_index == 0) {
            return Error{ErrorCode::kDeviceNotFound, "找不到网口: " + iface};
        }
        if (bridge_index == 0) {
            return Error{ErrorCode::kDeviceNotFound, "找不到桥: " + bridge};
        }
        std::vector<char> request(NLMSG_SPACE(sizeof(ifinfomsg)), 0);
        auto* header = reinterpret_cast<nlmsghdr*>(request.data());
        header->nlmsg_len = NLMSG_LENGTH(sizeof(ifinfomsg));
        header->nlmsg_type = RTM_NEWLINK;
        header->nlmsg_flags = NLM_F_REQUEST | NLM_F_ACK;
        auto* info = reinterpret_cast<ifinfomsg*>(NLMSG_DATA(header));
        info->ifi_family = AF_UNSPEC;
        info->ifi_index = static_cast<int>(iface_index);
        add_attr(request, IFLA_MASTER, &bridge_index, sizeof(bridge_index));
        header->nlmsg_len = static_cast<std::uint32_t>(request.size());
        return send(request, "把 " + iface + " 挂到 " + bridge);
    }

    Result<void> clear_slave(const std::string& iface) override {
        const std::uint32_t iface_index = index_of(iface);
        if (iface_index == 0) {
            return Error{ErrorCode::kDeviceNotFound, "找不到网口: " + iface};
        }
        std::vector<char> request(NLMSG_SPACE(sizeof(ifinfomsg)), 0);
        auto* header = reinterpret_cast<nlmsghdr*>(request.data());
        header->nlmsg_len = NLMSG_LENGTH(sizeof(ifinfomsg));
        header->nlmsg_type = RTM_NEWLINK;
        header->nlmsg_flags = NLM_F_REQUEST | NLM_F_ACK;
        auto* info = reinterpret_cast<ifinfomsg*>(NLMSG_DATA(header));
        info->ifi_family = AF_UNSPEC;
        info->ifi_index = static_cast<int>(iface_index);
        const std::uint32_t no_master = 0;
        add_attr(request, IFLA_MASTER, &no_master, sizeof(no_master));
        header->nlmsg_len = static_cast<std::uint32_t>(request.size());
        return send(request, "解除 " + iface + " 的桥归属");
    }

    Result<void> set_up(const std::string& name) override {
        return set_link_flags(name, true);
    }

    Result<void> set_down(const std::string& name) override {
        return set_link_flags(name, false);
    }

    Result<void> delete_bridge(const std::string& bridge) override {
        const std::uint32_t index = index_of(bridge);
        if (index == 0) {
            // 幂等：桥已不存在视为成功。
            return Result<void>();
        }
        std::vector<char> request(NLMSG_SPACE(sizeof(ifinfomsg)), 0);
        auto* header = reinterpret_cast<nlmsghdr*>(request.data());
        header->nlmsg_len = NLMSG_LENGTH(sizeof(ifinfomsg));
        header->nlmsg_type = RTM_DELLINK;
        header->nlmsg_flags = NLM_F_REQUEST | NLM_F_ACK;
        auto* info = reinterpret_cast<ifinfomsg*>(NLMSG_DATA(header));
        info->ifi_family = AF_UNSPEC;
        info->ifi_index = static_cast<int>(index);
        header->nlmsg_len = static_cast<std::uint32_t>(request.size());
        return send(request, "删除桥 " + bridge);
    }

    Result<void> set_mtu(const std::string& name, std::uint32_t mtu) override {
        if (mtu < 576 || mtu > 65535) {
            return Error{ErrorCode::kInvalidArgument, "MTU 超出 576–65535: " + std::to_string(mtu)};
        }
        const std::uint32_t index = index_of(name);
        if (index == 0) {
            return Error{ErrorCode::kDeviceNotFound, "找不到网口: " + name};
        }
        std::vector<char> request(NLMSG_SPACE(sizeof(ifinfomsg)), 0);
        auto* header = reinterpret_cast<nlmsghdr*>(request.data());
        header->nlmsg_len = NLMSG_LENGTH(sizeof(ifinfomsg));
        header->nlmsg_type = RTM_NEWLINK;
        header->nlmsg_flags = NLM_F_REQUEST | NLM_F_ACK;
        auto* info = reinterpret_cast<ifinfomsg*>(NLMSG_DATA(header));
        info->ifi_family = AF_UNSPEC;
        info->ifi_index = static_cast<int>(index);
        // 只改 MTU，ifi_flags/ifi_change 保持 0，避免顺带改动 flags。
        add_attr(request, IFLA_MTU, &mtu, sizeof(mtu));
        header->nlmsg_len = static_cast<std::uint32_t>(request.size());
        return send(request, "设置 " + name + " 的 MTU 为 " + std::to_string(mtu));
    }

    Result<void> add_ipv4(const std::string& name, const Ipv4& ip, std::uint8_t prefix) override {
        return address_request(RTM_NEWADDR, name, ip, prefix, "配置地址");
    }

    Result<void> remove_ipv4(const std::string& name, const Ipv4& ip,
                             std::uint8_t prefix) override {
        return address_request(RTM_DELADDR, name, ip, prefix, "删除地址");
    }

  private:
    /// @brief 只改 IFF_UP 位；ifi_change 只置 IFF_UP，避免顺带改动其他 flags。
    Result<void> set_link_flags(const std::string& name, bool up) {
        const std::uint32_t index = index_of(name);
        if (index == 0) {
            return Error{ErrorCode::kDeviceNotFound, "找不到网口: " + name};
        }
        std::vector<char> request(NLMSG_SPACE(sizeof(ifinfomsg)), 0);
        auto* header = reinterpret_cast<nlmsghdr*>(request.data());
        header->nlmsg_len = NLMSG_LENGTH(sizeof(ifinfomsg));
        header->nlmsg_type = RTM_NEWLINK;
        header->nlmsg_flags = NLM_F_REQUEST | NLM_F_ACK;
        auto* info = reinterpret_cast<ifinfomsg*>(NLMSG_DATA(header));
        info->ifi_family = AF_UNSPEC;
        info->ifi_index = static_cast<int>(index);
        info->ifi_flags = up ? IFF_UP : 0;
        info->ifi_change = IFF_UP;
        return send(request, (up ? "拉起 " : "关闭 ") + name);
    }

    /// @brief 发一条 rtnetlink 请求并等待带同一 seq 的 ACK。
    Result<void> send(std::vector<char>& request, const std::string& what) {
        NetlinkSocket socket;
        if (!socket.valid()) {
            return map_errno(errno, what);
        }
        return detail::send_and_await_ack(socket.fd(), request, socket.port_id(), what);
    }

    /// @brief 单调递增的请求序号；跳过 0（0 表示「由内核分配」）。
    std::uint32_t next_seq() {
        ++seq_;
        if (seq_ == 0) {
            ++seq_;
        }
        return seq_;
    }

    Result<void> address_request(std::uint16_t type, const std::string& name, const Ipv4& ip,
                                 std::uint8_t prefix, const std::string& what) {
        const std::uint32_t index = index_of(name);
        if (index == 0) {
            return Error{ErrorCode::kDeviceNotFound, "找不到网口: " + name};
        }
        if (prefix > 32) {
            return Error{ErrorCode::kInvalidArgument, "前缀长度超出 0–32"};
        }
        std::vector<char> request(NLMSG_SPACE(sizeof(ifaddrmsg)), 0);
        auto* header = reinterpret_cast<nlmsghdr*>(request.data());
        header->nlmsg_len = NLMSG_LENGTH(sizeof(ifaddrmsg));
        header->nlmsg_type = type;
        header->nlmsg_flags = NLM_F_REQUEST | NLM_F_ACK;
        if (type == RTM_NEWADDR) {
            header->nlmsg_flags |= NLM_F_CREATE | NLM_F_EXCL;
        }
        auto* info = reinterpret_cast<ifaddrmsg*>(NLMSG_DATA(header));
        info->ifa_family = AF_INET;
        info->ifa_prefixlen = prefix;
        info->ifa_scope = RT_SCOPE_UNIVERSE;
        info->ifa_index = index;
        in_addr raw{};
        std::memcpy(&raw.s_addr, ip.octets.data(), ip.octets.size());
        add_attr(request, IFA_LOCAL, &raw.s_addr, sizeof(raw.s_addr));
        add_attr(request, IFA_ADDRESS, &raw.s_addr, sizeof(raw.s_addr));
        header->nlmsg_len = static_cast<std::uint32_t>(request.size());
        return send(request, what + " " + ip.to_string() + "/" + std::to_string(prefix));
    }

    std::uint32_t seq_ = 0;
};

} // namespace

Result<std::unique_ptr<NetBackend>> make_netlink_backend() {
    return std::unique_ptr<NetBackend>(new NetlinkBackend());
}

} // namespace diesel::platform::net
