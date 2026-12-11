# 通用机械臂 EtherCAT (SOEM) 控制与维护 SDK（arm_maint）

基于纯用户态 **SOEM (Simple Open EtherCAT Master)** 实现的通用机械臂 EtherCAT 控制 SDK，支持 **法奥 (Fairino)**、**同川 (Tongchuan)**、**意优 (Eyou)** 及标准 CiA-402 伺服驱动器，无需 EtherCAT 内核模块。

---

## 1. 架构概览

项目采用极简分层设计：

1. **C++ 通用底层 SDK (`arm_soem_sdk` + `arm_maint`)**
   - `SoemBus` (`include/soem_bus.hpp`)：统一封装网卡锁 (`InterfaceLock`)、总线初始化、CoE SDO 读写、ESC 寄存器 (`FPRD`/`FPWR`)、动态 PDO 映射发现 (`0x1C12`/`0x1C13`)、运动组隔离 (`kMotionPdoGroup=1`)、有界防丢包交换与 2ms `SCHED_FIFO` 实时周期线程。
   - `DriveProfile` (`include/drive_profile.hpp`)：抽象各厂商伺服差异（法奥固定 CSP、同川/意优编码器分辨率与减速比解析、`set-zero` 零点标定）。
   - `ArmController` (`include/arm_controller.hpp`)：统一高层运动控制 SDK（`open_motion` / `move_axes_to` / `hold_motion` / `close_motion`），内置自动故障复位、平滑 CiA-402 使能（含 400ms 抱闸释放稳态保位）、五次多项式插值 (`smoothstep5`) 与安全失能。
   - `rpc_session` (`include/rpc_session.hpp`)：单会话标准输入/输出 RPC 接口，供 Python 流程脚本高效复用同一网口会话执行多步操作。

2. **Python 流程脚本（全部位于 `scripts/`）**
   - `scripts/pose_control.py`：多姿态同步平滑轨迹控制（支持 **法奥 / 同川 / 意优**）。
   - `scripts/backup_sii.py`：完整 SII EEPROM 只读备份。
   - `scripts/read_alias.py`：读取 ESC / EEPROM Alias 与配置 CRC。
   - `scripts/write_alias.py`：安全备份后写入 Station Alias 并逐字校验完整镜像。
   - `scripts/configure_pdo.py`：同川 PDO 映射只读比较、备份与写入对齐。

---

## 2. 编译、授权与测试

```bash
./scripts/build.sh
# 可选：授予网卡 raw socket 权限，之后可免 sudo 运行
./scripts/grant_cap.sh
# 运行单元测试
ctest --test-dir build --output-on-failure
# 启动网口
sudo ip link set dev eth1 up
# 等待 Link detected: yes（RTL8211F 协商约需几秒到十几秒）
ethtool eth1 | grep -E "Speed|Duplex|Link detected"
```

---

架构、PDO 调用链和分阶段验收见 [EtherCAT 架构与改进交付](docs/ethercat-audit/00-EtherCAT架构与改进交付.md)。可直接运行 [SOEM 通信故障回归](tests/comm_faults/README.md)，也可提供审计版源码运行 [IgH 1.6.9 独立回归](tests/igh_faults/README.md)。

## 3. 底层指令速查 (`./build/arm_maint`)

统一前缀：`./build/arm_maint -i eno0 <命令> [参数]`（未配置 `grant_cap.sh` 时加 `sudo`）。  
轴号支持 `J1..J7`、`D18..D24`、`S1..SN` 或物理从站序号 `1..N`。

| 命令 | 功能 | 示例 |
| --- | --- | --- |
| `status` | 后台服务运行时读取实时快照，否则扫描总线拓扑、厂商、型号、CiA-402 状态、故障码与位置（`--detail` 显示详情） | `status` / `status --detail` |
| `read-pos` | 读取编码器位置，默认全部伺服轴，有后台服务时读取实时快照 | `read-pos --axis S2,S3` / `read-pos --all` |
| `clear-fault` | 对指定轴清除 CiA-402 故障并回读确认 | `clear-fault --axis S2,S3` / `clear-fault --all` |
| `zero-torque` | 同川扭矩传感器清零，需要显式确认 | `zero-torque --axis S2 --confirm` / `zero-torque --all --confirm` |
| `monitor` | 进入 OP 进行只读 PDO 实时遥测（电机保持去使能/抱闸，含法奥 `0x3013` 扭矩传感器 mV；`0`=持续至 Ctrl+C） | `monitor 5000` / `monitor 0` |
| `enable` | 无后台服务时平滑使能并闭环保位，到期或按 Ctrl+C 后自动平稳失能（支持单轴/多轴/`0`/`--all`；`0`ms=持续至 Ctrl+C） | `enable J7 3000` / `enable J1,J2 0` / `enable --all 3000` |
| `disable` | 无后台服务时安全失能指定轴或全部轴并保持 `PRE-OP`（默认 `--all`） | `disable` / `disable J7` / `disable --all` |
| `read-sdo` | 读取指定 CoE SDO 对象（默认全部从站，subindex 默认 0） | `read-sdo --axis J1 --index 0x6064` |
| `write-sdo` | 写入指定 CoE SDO 对象（需 `--confirm`） | `write-sdo --axis S2 --index 0x6060 --type i8 --value 8 --confirm` |
| `set-zero` | 标定当前位置为编码器零点（支持法奥/同川/意优，需 `--confirm`） | `set-zero --axis D18 --confirm` / `--all --confirm` |
| `jog` | 单轴相对平滑点动并保持终点 | `jog J7 5.0 3000` 或 `jog --axis J7 --deg 5.0 --ms 3000` / `jog --axis J7 --delta_deg 5 --speed_rpm 0.5` / `jog --axis J7 --delta_count -1000 --ms 3000` |
| `jog-abs` | 单轴平滑点动到绝对物理角度并保持终点 | `jog-abs J4 90.0 8000` 或 `jog --axis J4 --deg 90 --abs` |
| `zero` | 单轴从当前位置平滑运动归零 `0.000°` | `zero J7 5000` |
| `rpc` | 启动标准输入/输出 SOEM RPC 会话，供流程脚本调用 | `rpc` |

---

前台 `jog` 保留位置参数和 `--deg` 用法。相对点动也接受 `--delta_deg` 或 `--delta_count`，每次只能指定一种位移。计数必须为非零 int32 整数，`--speed_rpm` 接受 0.05 至 2 RPM，不能与 `--ms` 或位置时长参数同时使用。

## 4. 后台 PDO 服务

| 命令 | 功能 |
| --- | --- |
| `start-pdo` | 启动同一网口的常驻 PDO 服务，首次启动时各轴保持失能，重复启动复用服务 |
| `enable [--pdo] --axis S2,S3` | 持续使能指定轴并保位 |
| `jog-enabled --axis S2,S3 --delta_deg 1,-0.5 --speed_rpm 0.3` | 已使能轴同步相对点动，完成后保持使能 |
| `move-zero --axis S2,S3 --speed_rpm 0.3` | 已使能轴运动至绝对编码器零点 |
| `disable [--pdo] --axis S2,S3` | 选择性失能并保留服务 |
| `disable [--pdo] --all` / `stop-pdo` | 失能全部轴、停止服务并释放网口 |

服务运行期间，同一网口的 `enable`、`disable`、`status` 与 `read-pos` 自动通过本地 Unix socket 访问服务。给 `enable` 或 `disable` 加 `--pdo` 会强制使用后台模式，服务未启动时提示先运行 `start-pdo`。后台使能持续到失能或停止服务，定时使能需在停止服务后运行。

`jog-enabled` 支持 `--delta_deg` 或 `--delta_count`，可用单值广播或按轴顺序给出逗号分隔的位移列表。所有目标轴都需已使能。后台点动及归零默认使用 0.5 RPM，可指定 0.05 至 2 RPM。

```bash
./build/arm_maint -i eno0 start-pdo
./build/arm_maint -i eno0 enable --pdo --axis S2,S3
./build/arm_maint -i eno0 jog-enabled --axis S2,S3 --delta_deg 1,-0.5 --speed_rpm 0.3
./build/arm_maint -i eno0 status
./build/arm_maint -i eno0 read-pos --axis S2,S3
./build/arm_maint -i eno0 move-zero --axis S2,S3
./build/arm_maint -i eno0 disable --axis S2,S3
./build/arm_maint -i eno0 stop-pdo
```

## 5. Python 流程脚本使用指南 (`scripts/`)

```bash
# 多姿态同步平滑轨迹控制（法奥 / 同川 / 意优，无需重编译 C++）
python3 scripts/pose_control.py -i eno0 --mode once --speed 20.0 --interval 2.0
python3 scripts/pose_control.py -i eno0 --mode repeat --speed 20.0 --interval 2.0
python3 scripts/pose_control.py -i eno0 --axes S2,S3,S4,S5,S6,S7,S8 --mode once
python3 scripts/pose_control.py --dry-run

# EEPROM SII 备份与 Alias 读写（法奥 / 同川 / 意优均走标准 SII EEPROM 流程，写完后需重新上电生效）
python3 scripts/backup_sii.py -i eno0 --slave 1 --backup ./backups/sii.bin
python3 scripts/read_alias.py -i eno0 --slave 1
python3 scripts/write_alias.py -i eno0 --slave 1 --alias 18 --backup ./backups/sii.bin --confirm WRITE-EEPROM-ALIAS

# 同川 PDO 映射核验与写入
python3 scripts/configure_pdo.py -i eno0 --slave 2
python3 scripts/configure_pdo.py -i eno0 --slaves 2-8 --confirm --backup-dir ./backups/pdo-batch --save
```

> **注意（网口独占）**：运行前请确保同一网口上没有其他 EtherCAT 主站在运行（例如 IgH 内核主站 `ec_master` / `ec_generic` 或 EC-Master）。若检测到网口上已有 `0x88A4` 原始套接字或已绑定该网口的 `ec_master`，`arm_maint` 会自动拦截并提示卸载命令（`sudo rmmod ec_generic ec_master`），防止抢总线导致 ESC 寄存器读失败（`WKC=0`/`WKC=7`）或 EEPROM 写入损坏。
