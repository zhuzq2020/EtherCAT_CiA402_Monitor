#include "arm_controller.hpp"
#include "cia402_defs.hpp"
#include "drive_profile.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace robot_maint;

void check(bool ok, const char* msg) {
    if (!ok) throw std::runtime_error(msg);
}

int main() {
    try {
        // 1. Axis resolution across Fairino (J1..J7), Tongchuan/Eyou (D18..D24), Generic (S1..SN, 1..N)
        check(axis_name_to_slave("J1", 7) == 1, "J1 -> 1");
        check(axis_name_to_slave("j7", 7) == 7, "j7 -> 7");
        check(axis_name_to_slave("D18", 7) == 1, "D18 -> 1 (7-axis)");
        check(axis_name_to_slave("D24", 7) == 7, "D24 -> 7 (7-axis)");
        check(axis_name_to_slave("D18", 17) == 18, "D18 -> 18 (17-slave)");
        check(axis_name_to_slave("S2", 17) == 2, "S2 -> 2");
        check(axis_name_to_slave("7", 7) == 7, "7 -> 7");
        check(axis_name_to_slave("D18oops", 7) == -1, "malformed rejected");
        check(axis_name_to_slave("0", 7) == -1, "0 rejected");

        std::vector<int> resolved;
        std::string err;
        check(resolve_slave_axes({"J1", "J7"}, 7, resolved, err) && resolved == std::vector<int>({1, 7}),
              "resolve J1,J7");
        check(!resolve_slave_axes({"D18", "1"}, 7, resolved, err), "duplicate hardware target rejected");
        check(!resolve_slave_axes({"D24"}, 3, resolved, err), "out of range rejected");

        // 2. Display naming
        check(slave_to_axis_name(1, 7, true) == "J1", "Fairino prefers J1");
        check(slave_to_axis_name(1, 7, false) == "D18", "7-axis non-Fairino uses D18");
        check(slave_to_axis_name(2, 17, false) == "S2", "17-slave uses S2");

        // 3. Vendor classification & capabilities
        check(classify_vendor(kFairinoVendorId) == DriveVendor::Fairino, "Fairino vendor");
        check(classify_vendor(kTongchuanVendorId) == DriveVendor::Tongchuan, "Tongchuan vendor");
        check(classify_vendor(kEyouVendorId) == DriveVendor::Eyou, "Eyou vendor");
        check(vendor_id_to_name(kFairinoVendorId).find("Fairino") != std::string::npos, "Fairino name");

        SoemBus dummy_bus("lo");
        auto f_caps = inspect_drive_capabilities(dummy_bus, 3, kFairinoVendorId, 2, "");
        check(f_caps.fixed_csp_mode && f_caps.supports_set_zero && f_caps.model_name == "ART-70-80-M",
              "Fairino capabilities");
        auto tc_caps = inspect_drive_capabilities(dummy_bus, 1, kTongchuanVendorId, 2, "");
        check(!tc_caps.fixed_csp_mode && tc_caps.supports_set_zero, "Tongchuan capabilities");
        auto ey_caps = inspect_drive_capabilities(dummy_bus, 1, kEyouVendorId, 2, "");
        check(!ey_caps.fixed_csp_mode && ey_caps.supports_set_zero, "Eyou capabilities");

        const auto generic_caps = inspect_drive_capabilities(dummy_bus, 1, 0, 2, "");
        check(tc_caps.supports_zero_torque, "Tongchuan supports sensor zeroing");
        check(!ey_caps.supports_zero_torque, "Eyou does not support sensor zeroing");
        check(!f_caps.supports_zero_torque, "Fairino does not support sensor zeroing");
        check(!generic_caps.supports_zero_torque, "Generic drives do not support sensor zeroing");

        // Profile loader checks
        const auto* faao_prof = get_vendor_profile(kFairinoVendorId);
        check(faao_prof != nullptr && faao_prof->supports_set_zero && faao_prof->fixed_csp_mode, "Fairino profile loaded");
        check(faao_prof->axes.size() >= 7 && faao_prof->axes[2].counts_per_rev == 1982464.0, "Fairino axis 3 counts");

        // 4. Smoothstep5 boundary properties
        check(smoothstep5(-0.5) == 0.0 && smoothstep5(0.0) == 0.0, "smoothstep5 start");
        check(std::abs(smoothstep5(0.5) - 0.5) < 1e-12, "smoothstep5 mid");
        check(smoothstep5(1.0) == 1.0 && smoothstep5(1.5) == 1.0, "smoothstep5 end");

        // 5. CiA-402 statusword decode
        check(is_operation_enabled(0x0027), "0x0027 enabled");
        check(!is_operation_enabled(0x0021), "0x0021 not enabled");
        check(is_disabled_state(0x0040) && is_disabled_state(0x0021), "disabled states");

        // 6. InterfaceLock mutual exclusion (abstract AF_UNIX socket, no /tmp file)
        {
            InterfaceLock lock1;
            InterfaceLock lock2;
            std::string lock_err;
            check(lock1.acquire("lo", lock_err) && lock1.fd() >= 0, "lock1 acquire lo");
            check(!lock2.acquire("lo", lock_err) && lock_err.find("正被其他进程占用") != std::string::npos,
                  "lock2 blocked while lock1 held");
            lock1.release();
            check(lock1.fd() < 0, "lock1 released");
            check(lock2.acquire("lo", lock_err) && lock2.fd() >= 0, "lock2 acquire after lock1 release");
            check(!lock1.acquire("bad/iface", lock_err), "invalid iface rejected");
            check(!lock1.acquire("no_such_nic99", lock_err), "nonexistent iface rejected");
        }

        // 7. Foreign EtherCAT master detection (/proc/net/packet parsing)
        {
            const std::string proc =
                "sk               RefCnt Type Proto  Iface R Rmem   User   Inode\n"
                "ffff9b042bbb9000 3      3    88a4   2     1 1280   0      486181\n"
                "ffff9b04c679a800 3      2    888e   5     1 0      0      1024049\n"
                "ffff9b049c650000 3      2    0806   2     1 0      0      1021755\n";
            check(count_ecat_packet_sockets(proc, 2) == 1, "IgH ec_generic 0x88a4 socket on ifindex 2");
            check(count_ecat_packet_sockets(proc, 3) == 0, "no 0x88a4 socket on ifindex 3");
            check(count_ecat_packet_sockets(proc.substr(0, proc.find('\n') + 1), 2) == 0, "header only");
            const std::string any =
                "sk RefCnt Type Proto Iface R Rmem User Inode\n"
                "ffff 3 3 88A4 0 1 0 0 1\n";
            check(count_ecat_packet_sockets(any, 7) == 1, "0x88a4 on all interfaces counts");
            ForeignMasterInfo none;
            check(!none.detected(), "empty info not detected");
            ForeignMasterInfo igh;
            igh.igh_loaded = igh.igh_bound = true;
            igh.igh_devices = "00:e2:69:a2:47:e1";
            check(igh.detected() && describe_foreign_master("enp2s0", igh).find("rmmod ec_generic ec_master")
                                        != std::string::npos, "IgH hint printed");
        }

        // 8. Servo eligibility & Fairino end-effector (Fr_Cobot_Axle) exclusion
        {
            check(evaluate_servo_eligibility(true, kFairinoVendorId, 0x00000002U, true, 0x00000192U, false),
                  "Fairino joint servo (0x1000=402) is eligible");
            check(evaluate_servo_eligibility(true, kFairinoVendorId, 0x00000002U, false, 0, false),
                  "Fairino joint servo falls back to eligible when 0x1000 unreadable");
            check(!evaluate_servo_eligibility(true, kFairinoVendorId, kFairinoAxleProductCode, false, 0, false),
                  "Fairino Fr_Cobot_Axle (product 0x4) excluded even without SDO");
            check(!evaluate_servo_eligibility(true, kFairinoVendorId, kFairinoAxleProductCode, true, 0x00000191U, false),
                  "Fairino Fr_Cobot_Axle (0x1000=401) excluded");
            check(!evaluate_servo_eligibility(true, kFairinoVendorId, 0x00000009U, true, 0x00000191U, false),
                  "Other Fairino non-402 peripheral without 0x6041 excluded");
            check(evaluate_servo_eligibility(true, kTongchuanVendorId, 0x2U, true, 0, true),
                  "Tongchuan drive with 0x1000=0 and valid 0x6041 eligible");
            check(!evaluate_servo_eligibility(true, kTongchuanVendorId, 0x99U, true, 0x00000191U, false),
                  "Tongchuan non-402 I/O module without 0x6041 excluded");
            check(!evaluate_servo_eligibility(false, kFairinoVendorId, 0x2U, false, 0, false),
                  "Non-CoE slave excluded");
            check(evaluate_servo_eligibility(true, 0x12345678U, 1U, true, 0x00020192U, false),
                  "Generic CiA-402 drive eligible");
            check(!evaluate_servo_eligibility(true, 0x12345678U, 1U, true, 0x00000191U, true),
                  "Generic non-402 device excluded");

            SoemBus dummy_bus("lo");
            const auto axle_caps = inspect_drive_capabilities(
                dummy_bus, 8, kFairinoVendorId, kFairinoAxleProductCode, "Fr_Cobot_Axle");
            check(axle_caps.model_name == "Fr_Cobot_Axle" && !axle_caps.fixed_csp_mode && !axle_caps.supports_set_zero,
                  "Fairino Fr_Cobot_Axle capabilities");
        }

        // 9. PDO mapping entry validation & NIC link state query
        {
            std::string reason;
            check(validate_pdo_mapping_entry(0x60600008U, &reason), "valid 0x6060:00 8-bit entry");
            check(validate_pdo_mapping_entry(0x60400010U, &reason), "valid 0x6040:00 16-bit entry");
            check(validate_pdo_mapping_entry(0x607A0020U, &reason), "valid 0x607A:00 32-bit entry");
            check(validate_pdo_mapping_entry(0x00000008U, &reason), "valid bit-alignment padding entry");
            check(!validate_pdo_mapping_entry(0x039CAEC8U, &reason) &&
                      reason.find("0x039caec8") != std::string::npos &&
                      reason.find("bits=200") != std::string::npos,
                  "decimal-as-hex 60600008 (0x039caec8) rejected with diagnostics");
            check(!validate_pdo_mapping_entry(0x60600000U, &reason), "zero-width entry rejected");
            check(!validate_pdo_mapping_entry(0x60600048U, &reason), ">64-bit entry rejected");
            check(!validate_pdo_mapping_entry(0x00000108U, &reason), "non-zero subindex on index 0 rejected");

            const auto lo_link = query_interface_link_state("lo");
            check(lo_link.queried && lo_link.up && lo_link.running, "loopback interface is UP and RUNNING");
            const auto bad_link = query_interface_link_state("no_such_nic99");
            check(!bad_link.queried, "nonexistent interface not queried");
        }

        std::cout << "SDK core unit checks passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
