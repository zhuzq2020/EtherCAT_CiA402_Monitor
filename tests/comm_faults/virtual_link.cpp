#include "virtual_link.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <poll.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
#include <utility>

namespace {

using comm_faults::VirtualLink;
thread_local VirtualLink* active_link = nullptr;

void require(bool valid, const char* message) {
    if (!valid) {
        std::fprintf(stderr, "Offline EtherCAT transport: %s\n", message);
        std::abort();
    }
}

void write_wkc(std::vector<uint8>& bytes, std::size_t offset, uint16 wkc) {
    const uint16 wire_wkc = htoes(wkc);
    std::memcpy(bytes.data() + offset, &wire_wkc, sizeof wire_wkc);
}

} // namespace

namespace comm_faults {

VirtualLink::VirtualLink() {
    require(!active_link, "only one active link per thread");
    active_link = this;
}

VirtualLink::~VirtualLink() {
    active_link = nullptr;
}

void VirtualLink::script(std::initializer_list<FrameRule> rules) {
    require(exhausted(), "previous script still has unused sends");
    rules_.assign(rules);
    cursor_ = 0;
}

ssize_t VirtualLink::send(const void* data, std::size_t size) {
    constexpr auto payload_offset = ETH_HEADERSIZE + EC_HEADERSIZE;
    require(size >= payload_offset + EC_WKCSIZE, "missing EtherCAT datagram");
    const auto* bytes = static_cast<const uint8*>(data);
    ec_comt datagram{};
    std::memcpy(&datagram, bytes + ETH_HEADERSIZE, sizeof datagram);
    const auto flags = etohs(datagram.dlength);
    const std::size_t length = flags & 0x07ff;
    const auto wkc_offset = payload_offset + length;
    require(wkc_offset + EC_WKCSIZE <= size, "incomplete EtherCAT datagram");
    require(!exhausted(), "unexpected extra send");
    const auto& rule = rules_[cursor_++];
    require(rule.command == datagram.command, "unexpected EtherCAT command");
    require(rule.delay_us >= 0, "negative reply delay");

    transmissions_.push_back({datagram.command, datagram.index, carrier_,
                              {bytes + payload_offset, bytes + wkc_offset}});
    if (!carrier_) {
        errno = ENETDOWN;
        return -1;
    }
    if (rule.delivery == Delivery::reply) {
        std::vector<uint8> reply(bytes, bytes + size);
        if (rule.reply_command != 0) {
            reply[ETH_HEADERSIZE + EC_CMDOFFSET] = rule.reply_command;
        }
        if (datagram.command == EC_CMD_LRD || datagram.command == EC_CMD_LRW) {
            const auto sample = static_cast<uint8>(0x40 + datagram.index);
            std::fill_n(reply.begin() + payload_offset, length, sample);
        }
        write_wkc(reply, wkc_offset, rule.wkc);
        if (flags & EC_DATAGRAMFOLLOWS) {
            const auto dc_offset = wkc_offset + EC_WKCSIZE + EC_HEADERSIZE - EC_ELENGTHSIZE;
            require(reply[dc_offset - (EC_HEADERSIZE - EC_ELENGTHSIZE)] == EC_CMD_FRMW &&
                        dc_offset + sizeof dc_sample + EC_WKCSIZE == size,
                    "only a trailing DC FRMW datagram is supported");
            const uint64 wire_dc = htoell(dc_sample);
            std::memcpy(reply.data() + dc_offset, &wire_dc, sizeof wire_dc);
            write_wkc(reply, dc_offset + sizeof wire_dc, 1);
        }
        pending_.push_back({now_us_ + rule.delay_us, std::move(reply)});
    }
    return static_cast<ssize_t>(size);
}

std::vector<VirtualLink::Pending>::iterator VirtualLink::next_reply() {
    return std::min_element(pending_.begin(), pending_.end(), [](const auto& first, const auto& second) {
        return first.ready_us < second.ready_us;
    });
}

bool VirtualLink::poll(std::int64_t timeout_us) {
    const auto next = next_reply();
    const auto until = now_us_ + timeout_us;
    if (next == pending_.end() || next->ready_us > until) {
        now_us_ = until;
        return false;
    }
    now_us_ = std::max(now_us_, next->ready_us);
    return true;
}

ssize_t VirtualLink::receive(void* data, std::size_t capacity) {
    const auto next = next_reply();
    if (next == pending_.end() || next->ready_us > now_us_) {
        errno = EAGAIN;
        return -1;
    }
    const auto& bytes = next->bytes;
    require(bytes.size() <= capacity, "receive buffer is too small");
    constexpr auto index_offset = ETH_HEADERSIZE + offsetof(ec_comt, index);
    received_.push_back({bytes[index_offset], bytes[ETH_HEADERSIZE + EC_HEADERSIZE]});
    std::memcpy(data, bytes.data(), bytes.size());
    const auto size = static_cast<ssize_t>(bytes.size());
    pending_.erase(next);
    return size;
}

} // namespace comm_faults

// Linker wrappers keep the real SOEM NIC driver and stop every transport syscall here.
extern "C" int __wrap_socket(int, int, int) {
    require(false, "attempt to open a real socket");
    return -1;
}

extern "C" ssize_t __wrap_send(int fd, const void* bytes, std::size_t size, int flags) {
    require(active_link && fd == VirtualLink::fd && flags == 0, "unexpected send arguments");
    return active_link->send(bytes, size);
}

extern "C" ssize_t __wrap_recv(int fd, void* bytes, std::size_t size, int flags) {
    require(active_link && fd == VirtualLink::fd && flags == MSG_DONTWAIT, "unexpected receive arguments");
    return active_link->receive(bytes, size);
}

extern "C" int __wrap_ppoll(pollfd* fds, nfds_t count, const timespec* timeout, const sigset_t* mask) {
    require(active_link && count == 1 && fds[0].fd == VirtualLink::fd && fds[0].events == POLLIN &&
                timeout && timeout->tv_sec == 0 && timeout->tv_nsec > 0 && timeout->tv_nsec % 1000 == 0 && !mask,
            "unexpected poll arguments");
    const bool ready = active_link->poll(timeout->tv_nsec / 1000);
    fds[0].revents = ready ? POLLIN : 0;
    return ready ? 1 : 0;
}

// Exported by this test executable so both SOEM OSAL and the shared C++ runtime
// see the same virtual monotonic time. Forward other clock reads to Linux.
extern "C" int clock_gettime(clockid_t clock, timespec* time) noexcept {
    if (active_link && clock == CLOCK_MONOTONIC) {
        const auto now = active_link->now_us();
        time->tv_sec = now / 1000000;
        time->tv_nsec = (now % 1000000) * 1000;
        return 0;
    }
    return static_cast<int>(::syscall(SYS_clock_gettime, clock, time));
}
