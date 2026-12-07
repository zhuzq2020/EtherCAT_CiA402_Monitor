#pragma once

#include "motion_control.hpp"

#include <memory>
#include <string>
#include <vector>

namespace robot_maint {

// Hardware adapter for the service loop. Tests can link a substitute implementation.
class PersistentPdoBus {
public:
    explicit PersistentPdoBus(const std::string& iface);
    ~PersistentPdoBus();
    PersistentPdoBus(const PersistentPdoBus&) = delete;
    PersistentPdoBus& operator=(const PersistentPdoBus&) = delete;
    void shutdown();
    bool shutdown_confirmed() const { return shutdown_confirmed_; }
    bool prepare(const std::vector<std::string>& initial_axes, std::string& error);
    bool cycle(const std::vector<MotionOutput>& output, std::vector<MotionFeedback>& feedback);
    int last_wkc() const { return last_wkc_; }
    int expected_wkc() const { return expected_; }
    std::int64_t last_cycle_us() const { return last_cycle_us_; }
    std::string diagnostics() const;
    const std::vector<MotionAxisInfo>& info() const { return info_; }

private:
    struct BusSession;
    std::shared_ptr<BusSession> session_;
    std::vector<MotionAxisInfo> info_;
    bool mapped_{false};
    bool shutdown_confirmed_{true};
    int expected_{0};
    int last_wkc_{0};
    std::int64_t last_cycle_us_{0};
};

} // namespace robot_maint
