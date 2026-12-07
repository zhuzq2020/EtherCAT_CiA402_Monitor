#include "persistent_bus.hpp"

#include "arm_controller.hpp"

#include <chrono>
#include <iostream>
#include <sstream>

namespace robot_maint {

struct PersistentPdoBus::BusSession {
    explicit BusSession(const std::string& iface) : controller(iface) {}

    ArmController controller;
    std::vector<PdoAxisCmd> commands;
    std::vector<PdoAxisFeedback> feedback;
    BusDiagnostics diagnostics;
};

PersistentPdoBus::PersistentPdoBus(const std::string& iface)
    : session_(std::make_shared<BusSession>(iface)) {}

PersistentPdoBus::~PersistentPdoBus() {
    shutdown();
}

bool PersistentPdoBus::prepare(const std::vector<std::string>& initial_axes, std::string& error) {
    if (!initial_axes.empty()) {
        error = "start-pdo 操作整个 PDO 服务";
        return false;
    }

    auto& controller = session_->controller;
    if (!controller.init_bus()) {
        error = "初始化 PDO 总线失败，请检查后台日志";
        return false;
    }
    auto& bus = controller.bus();
    if (bus.shared_nic()) {
        error = "检测到外部 EtherCAT 主站，无法启动常驻 PDO 服务";
        return false;
    }
    const auto active = controller.eligible_servo_slaves();
    if (active.empty()) {
        error = "没有可控制的 CiA-402 伺服轴";
        return false;
    }
    std::vector<bool> fixed_csp(bus.slave_count() + 1, false);
    for (const auto& axis : controller.axes()) {
        fixed_csp[axis.slave_index] = axis.fixed_csp;
        info_.push_back({axis.axis_name,
                         axis.is_servo ? "" : "非受支持的 CiA-402 伺服",
                         axis.counts_per_deg});
    }
    session_->commands.resize(bus.slave_count() + 1);
    mapped_ = bus.enter_operational(active, fixed_csp, error, SoemBus::PdoMode::Persistent);
    return mapped_;
}

bool PersistentPdoBus::cycle(const std::vector<MotionOutput>& output, std::vector<MotionFeedback>& feedback) {
    if (!mapped_ || output.size() != info_.size()) return false;
    auto& session = *session_;
    for (std::size_t i = 0; i < output.size(); ++i) {
        const auto& cmd = output[i];
        session.commands[i + 1] = {cmd.control, cmd.target, cmd.control == CW_SHUTDOWN};
    }
    const auto start = std::chrono::steady_clock::now();
    const bool healthy = session.controller.bus().exchange_persistent(
        session.commands, session.feedback, session.diagnostics);
    last_cycle_us_ = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - start).count();
    last_wkc_ = session.diagnostics.last_wkc;
    expected_ = session.diagnostics.expected_wkc;
    feedback.assign(info_.size(), {});
    if (healthy) {
        for (std::size_t i = 0; i < output.size(); ++i) {
            const auto& fb = session.feedback[i + 1];
            const auto mode = session.controller.axes()[i].fixed_csp ? std::int8_t{8} : fb.mode_display;
            feedback[i] = {fb.valid, fb.status_word, fb.actual_position, mode, fb.error_code};
        }
    }
    return healthy;
}

void PersistentPdoBus::shutdown() {
    auto& bus = session_->controller.bus();
    if (!bus.is_initialized()) return;
    shutdown_confirmed_ = bus.shutdown_persistent();
    mapped_ = false;
    if (!shutdown_confirmed_) std::cerr << "[关闭失败] 失能或 PRE-OP 未确认\n";
}

std::string PersistentPdoBus::diagnostics() const {
    std::ostringstream out;
    out << "WKC=" << last_wkc_ << " expected=" << expected_
        << " retries=" << session_->diagnostics.retried_cycles;
    return out.str();
}

} // namespace robot_maint
