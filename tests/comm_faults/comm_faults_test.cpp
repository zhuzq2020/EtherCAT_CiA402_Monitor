#include "virtual_link.hpp"

#include <array>
#include <chrono>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace {

using comm_faults::Delivery;
using comm_faults::FrameRule;
using comm_faults::VirtualLink;
using robot_maint::PdoCycleResult;
using robot_maint::PdoFrameResult;

constexpr uint8 kGroup = 1;
constexpr int kExpectedWkc = 42;
constexpr int kOutputSize = 8;
constexpr int kInputSize = 8;
constexpr uint8 kOutput = 0x33;
constexpr uint8 kInitialInput = 0x22;

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

FrameRule lrd(uint16 wkc = 14, int delay_us = 25) { return {EC_CMD_LRD, wkc, delay_us}; }
FrameRule lwr(uint16 wkc = 14, int delay_us = 30) { return {EC_CMD_LWR, wkc, delay_us}; }
FrameRule lrw(uint16 wkc = 42, int delay_us = 25) { return {EC_CMD_LRW, wkc, delay_us}; }
FrameRule drop(uint8 command) { return {command, 0, 0, Delivery::drop}; }

void print_frame(const PdoFrameResult& result) {
    std::cout << "{\"wkc\":" << result.total << ",\"input_wkc\":" << result.input
              << ",\"output_wkc\":" << result.output << ",\"missing\":" << result.missing
              << ",\"no_frame\":" << result.no_frame << ",\"command_mismatch\":" << result.command_mismatch
              << ",\"expected_command\":" << result.expected_command
              << ",\"received_command\":" << result.received_command << ",\"received_wkc\":" << result.received_wkc
              << ",\"sent\":" << (result.sent ? "true" : "false") << '}';
}

class PdoFixture {
public:
    explicit PdoFixture(bool split = true, bool with_dc = false) {
        auto& port = context_->port;
        port.sockhandle = VirtualLink::fd;
        port.stack.sock = &port.sockhandle;
        port.stack.txbuf = &port.txbuf;
        port.stack.txbuflength = &port.txbuflength;
        port.stack.tempbuf = &port.tempinbuf;
        port.stack.rxbuf = &port.rxbuf;
        port.stack.rxbufstat = &port.rxbufstat;
        port.stack.rxsa = &port.rxsa;
        mutexes_ = {&port.getindex_mutex, &port.tx_mutex, &port.rx_mutex};
        for (std::size_t index = 0; index < mutexes_.size(); ++index) {
            if (pthread_mutex_init(mutexes_[index], nullptr) != 0) {
                while (index > 0) {
                    pthread_mutex_destroy(mutexes_[--index]);
                }
                throw std::runtime_error("SOEM port mutex initialization failed");
            }
        }
        for (auto& buffer : port.txbuf) {
            ec_setupheader(buffer);
        }

        std::fill_n(image_.begin(), kOutputSize, kOutput);
        std::fill_n(image_.begin() + kOutputSize, kInputSize, kInitialInput);
        auto& group = context_->grouplist[kGroup];
        group.logstartaddr = 0x10000;
        group.outputs = image_.data();
        group.inputs = image_.data() + kOutputSize;
        group.Obytes = kOutputSize;
        group.Ibytes = kInputSize;
        group.Ioffset = kOutputSize;
        group.nsegments = 1;
        group.IOsegment[0] = kOutputSize + kInputSize;
        group.outputsWKC = 14;
        group.inputsWKC = 14;
        group.blockLRW = split ? 1 : 0;
        group.hasdc = with_dc;
        group.DCnext = 1;
        context_->slavelist[1].configadr = 0x1001;
    }

    ~PdoFixture() {
        for (auto* mutex : mutexes_) {
            pthread_mutex_destroy(mutex);
        }
    }

    PdoCycleResult cycle(std::initializer_list<FrameRule> rules) {
        const auto before_us = link.now_us();
        const auto before_tx = link.transmissions().size();
        const auto before_rx = link.received().size();
        const auto clock = [] {
            return std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
        };
        check(clock() == before_us, "steady_clock is not using the virtual monotonic clock");
        link.script(rules);
        const auto& group = context_->grouplist[kGroup];
        const robot_maint::PdoWkcExpectation expected{group.inputsWKC, group.outputsWKC, group.blockLRW != 0};
        check(expected.total() == kExpectedWkc, "unexpected fixture WKC");
        const auto result = robot_maint::bounded_pdo_exchange(expected, clock, [&](int timeout_us) {
            const int sent = ecx_send_processdata_group(context_.get(), kGroup);
            auto frame = robot_maint::receive_pdo_frames(*context_, timeout_us);
            frame.sent = sent > 0;
            return frame;
        });
        const auto& tx = link.transmissions();
        const auto tx_errors = std::count_if(tx.begin() + before_tx, tx.end(), [](const auto& frame) {
            return !frame.accepted;
        });
        std::cout << "{\"attempts\":" << result.attempts << ",\"healthy\":" << (result.healthy ? "true" : "false")
                  << ",\"virtual_elapsed_us\":" << link.now_us() - before_us
                  << ",\"tx_frames\":" << tx.size() - before_tx << ",\"tx_errors\":" << tx_errors
                  << ",\"rx_frames\":" << link.received().size() - before_rx << ",\"first\":";
        print_frame(result.first);
        std::cout << ",\"last\":";
        print_frame(result.last);
        std::cout << "}\n";

        check(link.exhausted(), "unused scripted TX frames");
        check(context_->idxstack.pushed == 0 && context_->idxstack.pulled == 0, "pending stack leaked");
        const auto& slots = context_->port.rxbufstat;
        check(std::all_of(std::begin(slots), std::end(slots), [](auto slot) { return slot == EC_BUF_EMPTY; }),
              "receive slots leaked");
        return result;
    }

    uint8 input() const { return image_[kOutputSize]; }
    uint8 output() const { return image_[0]; }
    std::int64_t dc_time() const { return context_->DCtime; }
    VirtualLink link;

private:
    std::unique_ptr<ecx_contextt> context_{std::make_unique<ecx_contextt>()};
    std::array<uint8, kOutputSize + kInputSize> image_{};
    std::array<pthread_mutex_t*, 3> mutexes_{};
};

void nominal_split() {
    PdoFixture pdo;
    const auto cycle = pdo.cycle({lrd(), lwr()});
    check(cycle.healthy && cycle.attempts == 1, "healthy cycle sent a retry");
    check(cycle.last.total == 42 && cycle.last.input == 14 && cycle.last.output == 14 && cycle.last.missing == 0,
          "split PDO WKC accounting is incorrect");
    check(pdo.output() == kOutput && pdo.input() == pdo.link.received().front().payload_byte,
          "split PDO payload delivery is incorrect");
}

void reordered_frames() {
    PdoFixture pdo;
    const auto cycle = pdo.cycle({lrd(14, 65), lwr(14, 10)});
    const auto& tx = pdo.link.transmissions();
    const auto& rx = pdo.link.received();
    check(rx.size() == 2 && rx[0].index == tx[1].index && rx[1].index == tx[0].index,
          "link did not deliver the frames out of order");
    check(cycle.healthy && cycle.attempts == 1 && pdo.input() == rx[1].payload_byte,
          "the driver did not match out-of-order frames to their indexes");
}

void short_wkc() {
    PdoFixture pdo;
    const auto cycle = pdo.cycle({lrd(), lwr(13), lrd(0), lwr()});
    check(!cycle.healthy && cycle.attempts == 2, "partial acknowledgements became healthy");
    check(cycle.first.total == 40 && cycle.last.total == 28 && cycle.last.missing == 0,
          "WKC from incomplete attempts was combined or lost");
}

void zero_wkc() {
    PdoFixture pdo(false);
    const auto cycle = pdo.cycle({lrw(0), lrw(0)});
    check(!cycle.healthy && cycle.attempts == 2 && cycle.first.total == 0 && cycle.last.total == 0,
          "zero WKC was not classified as a received but incomplete exchange");
    check(cycle.last.no_frame == 0 && cycle.last.missing == 0, "zero WKC was classified as frame loss");
}

void wkc_consistency() {
    PdoFixture pdo;
    const auto excess = pdo.cycle({lrd(), lwr(15), lrd(), lwr(15)});
    check(!excess.healthy && excess.attempts == 2 && excess.last.total == 44 && excess.last.missing == 0,
          "above-target WKC must fail even with every frame received");
    const auto offset = pdo.cycle({lrd(16), lwr(13), lrd(12), lwr(15)});
    check(!offset.healthy && offset.attempts == 2 && offset.first.total == 42 && offset.last.total == 42,
          "offsetting directional WKC must fail even when the total is exact");
    const auto retry = pdo.cycle({lrd(16), lwr(13), lrd(), lwr()});
    check(retry.healthy && retry.attempts == 2 && retry.last.input == 14 && retry.last.output == 14,
          "a complete independent retry may recover a directional mismatch");
}

void combined_wkc_consistency() {
    PdoFixture pdo(false);
    const auto cycle = pdo.cycle({lrw(43), lrw(42)});
    check(cycle.healthy && cycle.attempts == 2 && cycle.first.total == 43 && cycle.last.total == 42,
          "LRW requires an exact total and has no separate read and write counters");
}

void all_frames_dropped() {
    PdoFixture pdo(false);
    const auto cycle = pdo.cycle({drop(EC_CMD_LRW), drop(EC_CMD_LRW)});
    check(!cycle.healthy && cycle.attempts == 2 && pdo.link.now_us() == 2000, "whole-cycle timeout changed");
    check(cycle.first.total == EC_NOFRAME && cycle.last.total == EC_NOFRAME && cycle.last.no_frame == 1,
          "complete frame loss did not return EC_NOFRAME");
    check(pdo.link.received().empty() && pdo.input() == kInitialInput, "loss produced spurious input data");
}

void missing_with_high_wkc() {
    PdoFixture pdo;
    const auto cycle = pdo.cycle({lrd(42), drop(EC_CMD_LWR), lrd(42), drop(EC_CMD_LWR)});
    check(!cycle.healthy && cycle.attempts == 2 && cycle.last.total == 42 && cycle.last.no_frame == 1,
          "missing output frame was masked by sufficiently large input WKC");
}

void late_stale_frame() {
    PdoFixture pdo(false);
    const auto cycle = pdo.cycle({lrw(42, 1100), lrw(42, 250)});
    const auto& tx = pdo.link.transmissions();
    const auto& rx = pdo.link.received();
    check(rx.size() == 2 && rx[0].index == tx[0].index && rx[1].index == tx[1].index && rx[0].index != rx[1].index,
          "test did not deliver an old index followed by the current response");
    check(cycle.first.no_frame == 1 && cycle.healthy && cycle.attempts == 2 && pdo.input() == rx[1].payload_byte,
          "a late response to the retired index was not skipped");
}

void mismatched_command() {
    PdoFixture pdo;
    auto wrong = lrd();
    wrong.reply_command = EC_CMD_LWR;
    const auto cycle = pdo.cycle({wrong, lwr(), wrong, lwr()});
    check(!cycle.healthy && cycle.attempts == 2 && cycle.last.total == 28 && cycle.last.missing == 1,
          "the mismatched command counted as a good frame");
    check(cycle.last.no_frame == 0 && cycle.last.command_mismatch == 1 && cycle.last.expected_command == EC_CMD_LRD &&
              cycle.last.received_command == EC_CMD_LWR && cycle.last.received_wkc == 14,
          "command mismatch diagnostics are incomplete");
    check(pdo.input() == kInitialInput, "the mismatched command changed process inputs");
}

void carrier_loss_recovery() {
    PdoFixture pdo;
    pdo.link.set_carrier(false);
    const auto down = pdo.cycle({lrd(), lwr(), lrd(), lwr()});
    check(!down.healthy && down.attempts == 2 && down.last.no_frame == 2 && pdo.input() == kInitialInput,
          "link-down cycle was not classified as lost");
    const auto& tx = pdo.link.transmissions();
    check(std::none_of(tx.begin(), tx.end(), [](const auto& frame) { return frame.accepted; }),
          "link-down send did not fail at the transport boundary");
    check(down.last.sent, "baseline changed: distinguish SOEM frame generation from wire delivery");
    pdo.link.set_carrier(true);
    const auto up = pdo.cycle({lrd(), lwr()});
    check(up.healthy && up.attempts == 1 && pdo.input() != kInitialInput, "link restore did not recover next cycle");
}

void retry_preserves_payload() {
    PdoFixture pdo;
    const auto cycle = pdo.cycle({lrd(), drop(EC_CMD_LWR), lrd(), lwr()});
    const auto& tx = pdo.link.transmissions();
    check(cycle.first.total == 14 && cycle.first.no_frame == 1 && cycle.healthy && cycle.attempts == 2 &&
              cycle.last.total == 42, "retry did not recover with a fresh complete exchange");
    check(tx[1].payload == tx[3].payload && tx[1].index != tx[3].index && tx[1].payload.size() == kOutputSize,
          "retry changed the output data or reused the outstanding frame index");
}

void deadline_overrun() {
    PdoFixture pdo;
    // The second LWR becomes ready during the driver's final 50 us poll, past 2000 us.
    const auto cycle = pdo.cycle({lrd(14, 990), drop(EC_CMD_LWR), lrd(14, 950), lwr(14, 975)});
    check(cycle.attempts == 2 && cycle.first.no_frame == 1 && cycle.last.complete({14, 14, true}),
          "fixture did not obtain a complete but late retry");
    check(!cycle.healthy && pdo.link.now_us() == 2015, "a response beyond the cycle deadline became healthy");
}

void separate_dc_wkc() {
    PdoFixture pdo(true, true);
    const auto cycle = pdo.cycle({lrd(), lwr()});
    check(cycle.healthy && cycle.last.input == 14 && cycle.last.total == 42,
          "DC FRMW WKC was used in place of primary PDO WKC");
    check(pdo.dc_time() == VirtualLink::dc_sample, "piggybacked DC timestamp was not decoded");
}

constexpr std::pair<std::string_view, void (*)()> cases[] = {
    {"nominal_split", nominal_split},
    {"reordered_frames", reordered_frames},
    {"short_wkc", short_wkc},
    {"zero_wkc", zero_wkc},
    {"wkc_consistency", wkc_consistency},
    {"combined_wkc_consistency", combined_wkc_consistency},
    {"all_frames_dropped", all_frames_dropped},
    {"missing_with_high_wkc", missing_with_high_wkc},
    {"late_stale_frame", late_stale_frame},
    {"mismatched_command", mismatched_command},
    {"carrier_loss_recovery", carrier_loss_recovery},
    {"retry_preserves_payload", retry_preserves_payload},
    {"deadline_overrun", deadline_overrun},
    {"separate_dc_wkc", separate_dc_wkc},
};

} // namespace

int main(int argc, char* argv[]) {
    if (argc == 2) {
        const std::string_view argument(argv[1]);
        for (const auto& [name, run] : cases) {
            if (argument == "--list") {
                std::cout << name << '\n';
            } else if (argument == name) {
                try {
                    std::cout << "{\"scenario\":\"" << name << "\"}\n";
                    run();
                    return 0;
                } catch (const std::exception& error) {
                    std::cerr << name << ": " << error.what() << '\n';
                    return 1;
                }
            }
        }
        if (argument == "--list") {
            return 0;
        }
    }
    std::cerr << "Usage: comm_faults_test <scenario|--list>\n";
    return 2;
}
