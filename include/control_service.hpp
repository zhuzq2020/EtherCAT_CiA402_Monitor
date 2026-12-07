#pragma once
#include <string>
#include <vector>
namespace robot_maint {
// Called before the legacy parser and before any EtherCAT initialization.
bool handle_control_cli(int argc,char** argv,int& exit_code);
bool check_control_bus_available(const std::string& iface, const std::string& command, std::string& error);
// 0=no service, 1=success response, -1=failure response/connection error.
int control_request(const std::string& iface,const std::string& request,std::string& response,int timeout_ms=125000);
struct ControlOptions {
    std::string command,iface{"eno0"};
    std::vector<std::string> axes;
    bool all{false},degrees{true},displacement{false},detail{false};
    std::vector<double> deltas;
    double rpm{.5};
};
bool parse_control_options(const std::vector<std::string>& args,ControlOptions& options,std::string& error);
}
