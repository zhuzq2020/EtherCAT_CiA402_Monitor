#pragma once

#include "pdo_exchange.hpp"

#include <cstddef>
#include <initializer_list>
#include <sys/types.h>
#include <vector>

namespace comm_faults {

enum class Delivery { reply, drop };

struct FrameRule {
    uint8 command;
    uint16 wkc;
    int delay_us;
    Delivery delivery{Delivery::reply};
    uint8 reply_command{0};
};

struct TxFrame {
    uint8 command;
    uint8 index;
    bool accepted;
    std::vector<uint8> payload;
};

struct RxFrame {
    uint8 index;
    uint8 payload_byte;
};

class VirtualLink {
public:
    static constexpr int fd = -10001;
    static constexpr std::int64_t dc_sample = 1234567891011;

    VirtualLink();
    ~VirtualLink();
    VirtualLink(const VirtualLink&) = delete;
    VirtualLink& operator=(const VirtualLink&) = delete;

    void script(std::initializer_list<FrameRule> rules);
    bool exhausted() const { return cursor_ == rules_.size(); }
    void set_carrier(bool up) { carrier_ = up; }
    std::int64_t now_us() const { return now_us_; }
    const std::vector<TxFrame>& transmissions() const { return transmissions_; }
    const std::vector<RxFrame>& received() const { return received_; }

    ssize_t send(const void* data, std::size_t size);
    bool poll(std::int64_t timeout_us);
    ssize_t receive(void* data, std::size_t capacity);

private:
    struct Pending {
        std::int64_t ready_us;
        std::vector<uint8> bytes;
    };

    std::vector<Pending>::iterator next_reply();
    std::int64_t now_us_{0};
    bool carrier_{true};
    std::vector<FrameRule> rules_;
    std::size_t cursor_{0};
    std::vector<Pending> pending_;
    std::vector<TxFrame> transmissions_;
    std::vector<RxFrame> received_;
};

} // namespace comm_faults
