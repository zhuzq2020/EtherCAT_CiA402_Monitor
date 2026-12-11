# IgH EtherCAT Master 1.6.9 源码架构与实时通信

审计日期 2026-12-11。本文覆盖标准 Linux 字符设备路径、泛型网卡驱动、原生驱动示例、PDO 与 DC 数据路径、故障恢复及并发边界。

## 1. 源码与运行版本

| 对象 | 核查结果 |
|---|---|
| 用户指定工程 `EtherCAT_CiA402_Monitor` | 审计基线为 `e3ef3cbbad4d056b8033ddf861c7a946763f0e34`。该工程 CMake 构建 vendored SOEM，IgH 内核分析使用下面的独立源码树。[工程 CMakeLists.txt](/home/zhuzq/workspace/EtherCAT_CiA402_Monitor/CMakeLists.txt) |
| 本文源码 | `/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9`，`configure.ac` 标识 1.6.9。相邻归档 SHA-256 为 `2bc4d6b69ed980b896ecae9ea6603b327562dfacd3b8c1ed4e9e599a4cc4dfc3`，与 SDK 构建脚本所钉摘要一致。归档 2,302 个常规文件均与解压树逐文件匹配。[版本声明](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/configure.ac:31) · [构建脚本](/home/zhuzq/workspace/ec4c_sdk/scripts/build_igh.sh:15) · [上游 1.6.9 标签](https://gitlab.com/etherlab.org/ethercat/-/tree/1.6.9) |
| 其他本机 IgH 副本 | `lagbotwbc_igh_bundle_builder/source` 和 `tongchuan_collision_retreat/third_party/igh/source` 的版本声明与 11 个关键文件同 SHA-256。文件包括 `master/{master,domain,ioctl,module,datagram_pair,fsm_master,device}.c`、`devices/generic.c`、`include/ecrt.h`、`lib/{master,domain}.c`。比较范围为这 12 个文件。 |
| 宿主机 | `uname -r` 返回 `7.0.0-48-generic`，内核配置 `CONFIG_HZ=1000`、`CONFIG_PREEMPT_RT` 未启用。用户态 CLI 链接到 `/opt/ethercat-1.6.9/bin/ethercat`。磁盘默认 `ec_master.ko.zst` 为 Ubuntu 1.6.8 模块。核查时 `ec_master`、`ec_generic` 未加载，`/dev/EtherCAT0` 缺失。因而本文以 1.6.9 源码语义为准，实网时序和恢复耗时留待目标机采集。 |

下文源码定位以 1.6.9 解压树为根。首先固定模块、`libethercat`、`ecrt.h` 与内核/驱动构建选项。用户态打开字符设备后会用 `EC_IOCTL_MODULE` 校验 `EC_IOCTL_VERSION_MAGIC`，仅靠 CLI 版本无法确认正在运行的内核接口。 [lib/common.c:63](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/lib/common.c:63) · [master/ioctl.h:50](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/ioctl.h:50)

## 2. 分层和线程模型

~~~mermaid
flowchart LR
    UI[监督与命令线程] -->|命令快照| RT[应用周期线程]
    RT -->|ioctl| API[libethercat / 字符设备]
    RT <--> |共享过程映像| D[Domain 与 Datagram Pair]
    API --> D
    API --> Q[主站 Datagram 队列]
    D --> Q
    OP[EtherCAT-OP] -->|FSM 注入序号与外部环| Q
    Q <--> DEV[IgH ec_device]
    DEV <-->|内核 PF_PACKET| G[ec_generic / Linux 网卡驱动]
    DEV <--> |Poll 与 DMA| N[EtherCAT 原生驱动]
    G <--> BUS[网线 / ESC / 从站]
    N <--> BUS
~~~

IgH 模块按 `main_devices` 建立主站实例，`backup_devices` 用于可选备口。驱动调用 `ecdev_offer()`，按 MAC 匹配可用的设备角色，注册 `net_device` 和轮询回调。应用独占申请一个 master，申请阶段等待已有扫描或配置完成，进入 `EC_OPERATION` 阶段并暂时禁止重扫。从站 AL OP 是单独的状态，随后由 FSM 推进。 [master/module.c:79](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/module.c:79) · [master/module.c:480](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/module.c:480) · [master/module.c:537](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/module.c:537) · [master/master.c:719](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:719)

~~~mermaid
stateDiagram-v2
    [*] --> Orphaned
    Orphaned --> Idle: 设备打开且所需端口就绪
    Idle --> Requested: 应用独占申请
    Requested --> Active: 完成域与映像并激活
    Active --> Requested: 停用并恢复 IDLE 线程
    Requested --> Idle: 释放独占
    Idle --> Orphaned: 设备退出
~~~

| 执行上下文 | 作用和同步边界 |
|---|---|
| `EtherCAT-IDLE` | 无激活应用时负责 `receive → master/slave FSM → queue/send`。I/O 分段持有 `io_mutex`，FSM 持有 `master_sem`。激活时退出。 [master/master.c:662](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:662) · [master/master.c:1541](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1541) |
| 应用周期线程 | 激活后按应用周期执行收帧、域处理、控制计算、队列和发帧。普通字符设备在 `send/receive/queue` 等 ioctl 中分段获取 `rt_mutex`。所有 PDO 访问宜归属同一线程。 [include/ecrt.h:1047](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/include/ecrt.h:1047) · [master/ioctl.c:2074](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/ioctl.c:2074) · [master/ioctl.c:3543](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/ioctl.c:3543) |
| `EtherCAT-OP` | `master_sem` 内推进主站和从站 FSM。主站使用 `injection_seq_fsm/rt` 的 acquire/release 握手，实际入队由下一次应用 `send` 执行。外围从站 FSM 使用 32 槽外部 Datagram 环，活动 FSM 目标上限为环长一半。 [master/master.c:1614](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1614) · [master/master.c:1451](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1451) · [master/master.c:2460](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:2460) · [master/master.h:113](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.h:113) |
| 可选 EoE 内核线程 | 接口打开时经回调收包、推进 EoE、入非应用队列并尝试触发发送。普通字符设备配置内置回调并和周期线程竞争 I/O 锁。RTDM 构建的 ioctl 锁宏为空，使用该接口时必须遵守单一调用方/设备同步契约。 [master/master.c:568](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:568) · [master/master.c:1739](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1739) · [master/ioctl.c:51](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/ioctl.c:51) |
| 内核工作队列、驱动及 IRQ | 字符设备的主站重置由 `irq_work` 或 `schedule_work` 提交，重置工作在 `master_sem` 下执行。泛型驱动的底层 NIC 仍受普通 Linux IRQ/NAPI/网络栈调度。原生驱动把 PDO 收发清理放在 EtherCAT 轮询中，另有链路 watchdog 等维护执行上下文。 [master/ioctl.c:2373](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/ioctl.c:2373) · [master/master.c:3325](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:3325) · [devices/igb/igb_main-6.12-ethercat.c:3095](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/devices/igb/igb_main-6.12-ethercat.c:3095) |

`run_on_cpu` 只在 IgH 启动相应内核线程时设置绑定，`ec_master_thread_start` 不设置 FIFO 策略。周期调度、绝对唤醒、应用栈和映像预触页由应用负责。停用会停 OP 线程、清配置与域、请求从站回 PREOP，并重建 IDLE 线程，随后释放完成阶段转换。应先退出应用周期，再停用并释放 master。 [master/master.c:601](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:601) · [master/master.c:2389](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:2389) · [examples/user/main.c:353](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/examples/user/main.c:353)

## 3. 从配置到 PDO 周期

### 配置与共享映像

1. 用户态 `ecrt_request_master → ecrt_open_master → open(/dev/EtherCATn) → EC_IOCTL_MODULE → ecrt_master_reserve/EC_IOCTL_REQUEST`。普通设备入口 `eccdev_ioctl → ec_ioctl`，根据请求类型分派。 [lib/common.c:45](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/lib/common.c:45) · [lib/master.c:44](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/lib/master.c:44) · [master/cdev.c:192](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/cdev.c:192)
2. `ecrt_master_create_domain` 创建域，`ecrt_master_slave_config` 建立期望的从站配置，`ecrt_slave_config_pdos` 配置 SyncManager/PDO 分配与映射。注册 PDO entry 时，`ec_slave_config_prepare_fmmu` 准备逻辑映射并返回域内字节偏移及位偏移。应用依据这些偏移访问过程映像。 [lib/master.c:120](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/lib/master.c:120) · [master/slave_config.c:831](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/slave_config.c:831) · [master/slave_config.c:898](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/slave_config.c:898) · [master/fmmu_config.c:42](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/fmmu_config.c:42)
3. `EC_IOCTL_ACTIVATE` 按域尺寸分配 `vmalloc` 内存并分配各域切片，内核激活通过 `ec_domain_finish` 设置逻辑基址、按最大 PDO Datagram 数据尺寸分段并建立 Datagram Pair。主口 Datagram 绑定到域映像，各备口有独立内存。每个 Pair 根据映射方向选择 LRW、LWR 或 LRD。完成后启动 OP 线程并允许重扫。 [master/ioctl.c:1940](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/ioctl.c:1940) · [master/master.c:2315](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:2315) · [master/domain.c:225](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/domain.c:225) · [master/datagram_pair.c:87](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/datagram_pair.c:87)
4. 普通字符设备走 `mmap(MAP_SHARED)`，首次触页时 `eccdev_vma_fault → vmalloc_to_page` 映射各页。`libethercat` 获取各域偏移后，`ecrt_domain_data()` 返回该切片指针。库显式触及整个映射的首字节，应用启动阶段还应触及其所有映射页和周期栈。 [lib/master.c:559](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/lib/master.c:559) · [lib/domain.c:86](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/lib/domain.c:86) · [master/cdev.c:249](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/cdev.c:249)

### 一个周期的收发调用链

~~~mermaid
sequenceDiagram
    participant A as 应用周期线程
    participant K as 字符设备与内核主站
    participant D as Domain 与 PDO 映像
    participant N as 网卡设备及驱动
    participant S as EtherCAT 从站 ESC
    A->>K: receive
    K->>N: ec_device_poll
    N-->>K: ecdev_receive（前次发帧回包）
    K->>D: 匹配 Datagram 并写输入与 WKC
    K-->>A: ioctl 返回
    A->>D: domain_process 与 domain_state
    A->>D: 读输入、计算并写输出
    A->>K: application_time 与可选 DC 同步入队
    A->>K: domain_queue
    A->>K: send
    K->>N: 打包并发送带 PDO/FSM/DC 的帧
    N->>S: 输出写入 / 输入读回 / ESC 累加 WKC
    S-->>N: 回包进入 NIC 或 socket 队列
~~~

| 路径 | 可跟踪的代码节点 |
|---|---|
| Rx 用户态 → 网卡轮询 | `lib/master.c:ecrt_master_receive → EC_IOCTL_RECEIVE → eccdev_ioctl → ec_ioctl_receive → master/ecrt_master_receive → ec_device_poll → driver poll`。先轮询各端口处理已到达帧，再清理仍处于 SENT 的超时 Datagram。 [lib/master.c:658](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/lib/master.c:658) · [master/ioctl.c:2100](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/ioctl.c:2100) · [master/master.c:2508](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:2508) · [master/device.c:463](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/device.c:463) |
| Rx 网卡 → 过程映像 | `driver poll → ecdev_receive → ec_master_receive_datagrams`。本快照按 8 位 Index、命令、数据长度和 SENT 状态匹配，复制含读操作的数据，提取返回的 WKC，标记 RECEIVED 并摘链。主口绑定域切片，输入可直接进入映像。应用紧接着调用 `EC_IOCTL_DOMAIN_PROCESS → ecrt_domain_process → ec_datagram_pair_process`，随后使用 `EC_IOCTL_DOMAIN_STATE` 取聚合结果。 [master/device.c:621](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/device.c:621) · [master/master.c:1219](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1219) · [master/ioctl.c:3516](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/ioctl.c:3516) · [master/domain.c:457](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/domain.c:457) |
| 应用与 DC | 用 `EC_READ_`/`EC_WRITE_` 和配置得到的偏移读写映像。配置使用 DC 时按固定周期位置上报 `ecrt_master_application_time`，再按设计调用 `ecrt_master_sync_reference_clock`、`ecrt_master_sync_slave_clocks`。偏差监测 Datagram 自行入队并读取结果，无有效响应时 `sync_monitor_process` 返回 `0xffffffff`。DC 诊断需单独记录。 [include/ecrt.h:1233](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/include/ecrt.h:1233) · [master/master.c:2814](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:2814) · [master/master.c:2846](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:2846) |
| Tx 域 → 主站队列 | `lib/domain.c:ecrt_domain_queue → EC_IOCTL_DOMAIN_QUEUE → ec_ioctl_domain_queue → ecrt_domain_queue → ec_master_queue_datagram`。为各端口入队，启用冗余时保留发前映像并复制备口 Datagram 数据。应用侧应在一次 Queue 与相邻 Send 之间固定输出映像。 [lib/domain.c:106](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/lib/domain.c:106) · [master/ioctl.c:3543](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/ioctl.c:3543) · [master/domain.c:648](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/domain.c:648) |
| Tx 主站 → 网卡 | `lib/master.c:ecrt_master_send → EC_IOCTL_SEND → ec_ioctl_send → master/ecrt_master_send → ec_master_send_datagrams → ec_device_tx_data/ec_device_send → ndo_start_xmit`。合入主站 FSM 和有预算的外围 Datagram，按设备和帧可用空间打包，为每个 Datagram 分配 Index，发送帧中 WKC 清零，随后标记 SENT 并记时。 [lib/master.c:645](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/lib/master.c:645) · [master/ioctl.c:2074](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/ioctl.c:2074) · [master/master.c:1010](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1010) · [master/device.c:301](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/device.c:301) |

`ec_generic` 绑定内核 `PF_PACKET/SOCK_RAW` 到指定 ifindex 与 EtherCAT Ethertype。Tx 经 `kernel_sendmsg` 进入 Linux 网络发送路径，Rx 经驱动和 Linux 网络接收路径进入 socket 队列，再用 `kernel_recvmsg(MSG_DONTWAIT)` 拉取。单次泛型轮询预算固定 10 帧。以 6.12 版原生 `igb` 为例，Tx 经 `igb_xmit_frame → igb_xmit_frame_ring`；轮询直接清 TX/RX DMA 队列，收包调用 `ecdev_receive`，已接入 EtherCAT 的设备绕过普通 `igb_poll` 的 NAPI 路径。应依据生产机 PCI ID、内核版和驱动实际构建能力选择路径。 [devices/generic.c:205](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/devices/generic.c:205) · [devices/generic.c:312](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/devices/generic.c:312) · [devices/igb/igb_main-6.12-ethercat.c:3095](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/devices/igb/igb_main-6.12-ethercat.c:3095) · [devices/igb/igb_main-6.12-ethercat.c:6673](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/devices/igb/igb_main-6.12-ethercat.c:6673) · [devices/igb/igb_main-6.12-ethercat.c:9059](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/devices/igb/igb_main-6.12-ethercat.c:9059)

## 4. WKC、丢帧、超时及自动恢复

| 事件 | 源码行为 | 应用应观察的信号 |
|---|---|---|
| 预期 WKC | 每个 Datagram 对同一从站配置的同方向映射去重。LRW 按输出计 2、输入计 1。LWR 只有输出，LRD 只有输入，各计 1。域 expected WKC 为所有 Pair 期望值之和。一个输入和一个输出方向参加同个 LRW 时，期望 3。 [master/domain.c:146](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/domain.c:146) · [master/domain.c:194](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/domain.c:194) · [master/datagram_pair.c:87](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/datagram_pair.c:87) | 建域时固化 expected WKC、域布局与配置版本。 |
| 收到回包而 WKC 偏低、偏高或为零 | 解析先复制可读载荷，再读 WKC。Pair 只累计处于 RECEIVED 的 Datagram。域合计 WKC 为零时 `EC_WC_ZERO`，非零且等于期望时 `EC_WC_COMPLETE`，其他非零值为 `EC_WC_INCOMPLETE`。因此 WKC=0 的有效回包与全丢帧在域状态可能相同。 [master/master.c:1252](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1252) · [master/datagram_pair.c:168](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/datagram_pair.c:168) · [master/domain.c:679](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/domain.c:679) | 状态须和当周期接收/超时证据及从站状态联看。应用以当周期有效性显式门控读值，映像中的字节可能来自旧周期或部分响应。 |
| 已发送而回包未匹配 | 周期每次调用 receive 时，先轮询，随后比较上次发送与本次主口 poll 时间。超过阈值的 SENT Datagram 摘链，状态为 TIMED_OUT，累计 timeout。一般 PDO 继续下一周期发送，不会在当前周期等待补包。 [master/master.c:2508](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:2508) | 跟踪归一化的过期反馈、丢包连续次数、实际回包/采纳时间，以及内核 Datagram 超时。 |
| PDO 尚在途时又排队 | 同一 Datagram 对象已在链表中时，`ec_master_queue_datagram` 增加 `skip_count`，把对象状态强制改成 QUEUED，Send 重新分配 Index。之后旧响应通常无法匹配，因此每周期的 domain miss 不一定出现等量 timeout 日志。 [master/master.c:962](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:962) · [master/master.c:1062](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1062) | 观察队列跳过、旧响应丢弃及其时序，特别是周期短于有效超时或 Rx 出现长尾时。 |
| 迟到、重复或无法匹配的回包 | 与当前 SENT 项匹配失败时增加 `unmatched`。帧或数据长度边界检查失败后拒绝相关帧并增加 `corrupted`。同一 Datagram 在收完后已摘链，重复返回通常成为 unmatched。 [master/master.c:1147](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1147) · [master/master.c:1219](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1219) | 将物理错误、未匹配、内核超时与域未达期望分开记，诊断保留时间戳和端口。 |
| Link Down | `ecrt_master_send` 将该设备队列项标 `EC_DATAGRAM_ERROR` 并摘除，轮询检查链路、清设备帧统计。仍返回 0。备用路径由设备配置和冗余编译选项决定。 [master/master.c:2474](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:2474) | 记录各口链路与状态、域 WKC、上一次合格数据时间。 |
| 驱动拒绝发送 | `ndo_start_xmit` 返回非 `NETDEV_TX_OK` 时增加 `tx_errors`。`ec_device_send()` 无返回值，组帧逻辑依然标记 SENT，后续由接收与超时路径反映。 [master/device.c:320](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/device.c:320) · [master/master.c:1107](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1107) | Tx 错误计数和最终域健康独立监测。Send/Receive 返回 0 表示调用完成。 |

`EC_IO_TIMEOUT=500 µs` 是源码常量。开启 cycle counter 时按 `cpu_khz` 换算，默认未开启，使用 `max(500 × HZ / 1,000,000, 1)` 个 jiffy。比较为严格大于。以 HZ=1000 为例，阈值为 1 tick，差值从 2 tick 起才满足超时条件。同时超时检测由 receive 调用驱动，而且先解析帧再清理。应用应单独定义以单调时钟计量的输入截止时间。 [master/globals.h:38](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/globals.h:38) · [master/master.c:154](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:154) · [master/master.c:2508](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:2508) · [configure.ac:1038](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/configure.ac:1038)

需要分别统计四种时间预算。Datagram 超时用于收发等待。外部请求注入超时常量为 10,000 µs，用于队列在带宽预算内持续无法加入发送的请求。CoE SDO 有独立的默认 1,000 ms 响应预算与可配置请求超时。AL 状态切换也有专门的超时和若干 Datagram 重试，常量 `EC_FSM_RETRIES=3`。例如 SAFEOP→OP 默认状态阶段 10 s；显式 AL 配置可覆盖默认值。 [master/master.c:94](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:94) · [master/master.c:812](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:812) · [master/sdo_request.c:38](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/sdo_request.c:38) · [master/globals.h:47](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/globals.h:47) · [master/fsm_change.c:85](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/fsm_change.c:85)

Master FSM 周期执行 AL 状态广播读请求，拓扑响应计数变化标记重扫。当允许扫描且收到变化条件，清旧从站设备列表、扫描、重新挂接配置并计算 DC。链路状态从 up 变 down 时 FSM 清从站列表和响应统计。逐站 AL 检查要求 WKC=1，可能确认 AL Error，或者按配置重新进入请求状态。错误标志会抑制重复配置，显式 `ecrt_master_reset` 对已绑定从站重新请求 OP 并清软件错误标志。运行应用需保持周期服务以让 FSM Datagram 继续走线。即使域 WKC 恢复，只有上层独立确认拓扑、数据新鲜度、AL/驱动模式和 DC 健康，并按已定义的重新启用流程判断后，才可解除输出门控。 [master/fsm_master.c:265](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/fsm_master.c:265) · [master/fsm_master.c:278](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/fsm_master.c:278) · [master/fsm_master.c:694](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/fsm_master.c:694) · [master/fsm_master.c:985](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/fsm_master.c:985) · [master/master.c:3311](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:3311) · [master/slave.c:306](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/slave.c:306)

### 诊断信息的口径

- `ecrt_master_state()` 对各端口的在线响应数求和，对 AL 状态按位 OR，任意端口有链路便置位。逐口用 `ecrt_master_link_state()`，逐站用 `ecrt_slave_config_state()`。Master 状态读数与 PDO 域聚合可能来自不同采样时点。 [master/master.c:2774](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:2774) · [master/slave_config.c:1380](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/slave_config.c:1380)
- 域 `redundancy_active` 由该周期备口 WKC>0 得出，语义是备口有贡献。多设备编译且实际配置备口才走冗余分支。输入合并会比较发前镜像与主/备返回的变化，备口变化可复制回主映像。必须用实际拓扑的断线、恢复和输入一致性测试验证。 [configure.ac:1276](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/configure.ac:1276) · [master/domain.c:484](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/domain.c:484) · [master/domain.c:565](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/domain.c:565)
- 主站按秒聚合 Tx/Rx 及其差值并做速率滤波，WKC 变化日志与 timeout/corrupted/unmatched 的聚合告警也有节流。两组指标分别对应以太帧和 Datagram，且日志阶段会清零部分临时统计。故障报告应使用周期化的应用事件和端侧指标，保留内核日志辅助定位。 [master/master.c:1285](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1285) · [master/master.c:1347](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1347) · [master/domain.c:606](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/domain.c:606)

## 5. 实时性和并发风险

| 优先级及证据 | 影响 | 改造与验收 |
|---|---|---|
| P0 过程映像和生命周期。各 ioctl 锁范围分开，`domain_process` 和 `domain_state` 无 `io_mutex`，停用可清域。Image 本身是共享映射。 [master/ioctl.c:3516](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/ioctl.c:3516) · [master/domain.c:477](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/domain.c:477) · [master/master.c:2414](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:2414) | 多线程直接发收、同周期并发写输出和停用时读旧指针，会导致代际错配、域状态和数据不一致或失效的映射访问。 | 一个 RT owner 执行完整周期。非实时侧经有界命令队列写入，并按周期读取不可变快照。停止入口先禁止新命令，等待 RT 线程退出后才停用。回归反复启停和 shutdown 竞争。 |
| P0 输入新鲜度与动作恢复。接收路径先复制载荷，丢包也可能留下旧映像。FSM 可独立回到 OP。 [master/master.c:1252](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1252) · [master/fsm_master.c:694](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/fsm_master.c:694) | 读到数值或看到 OP 后即继续使用历史轨迹，会产生错误的控制决策。 | 记录采纳周期号、输入 age、WKC、AL 和链路状态。按实际机构策略门控输出并锁存恢复条件，恢复后要求新鲜命令与重新启用。 |
| P1 网卡路径及 CPU 调度。泛型 Rx 每 poll 最多 10 帧，TX 通过内核 socket，IO 锁包含一段完整轮询与打包。 [devices/generic.c:312](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/devices/generic.c:312) · [master/ioctl.c:2074](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/ioctl.c:2074) | 背景负载、IRQ/NAPI 竞争、socket 排队和 EoE 并发会放大采纳延迟及长尾。 | 选择目标 PREEMPT_RT 配置和专用适配器，量测同硬件下 generic/native 的周期分段耗时、早晚包和 IRQ 贡献。按实测决定 CPU 和 IRQ 亲和性。 |
| P1 打包、匹配和非周期负载。队列去重及响应匹配为链表遍历，组帧按设备按帧继续遍历。外部 Datagram 预算随 send interval 设置，估算按 100 Mbit/s 字节时间并扣 10%。从站 FSM 遇到在途队首可提前返回。 [master/master.c:926](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:926) · [master/master.c:1040](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1040) · [master/master.c:1219](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1219) · [master/master.c:1451](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1451) | 从站、域、备口、DC 与邮箱流量增长后，CPU 解析和线速预算的长尾同时扩大。 | 配置预计发送周期，测量实际帧数和各阶段延迟。给非周期流量设置应用级限流与优先级。禁止在 RT owner 里做阻塞式 SDO，改用预建请求并限制并发。 |
| P1 并发发布和统计。主站 FSM 注入序号有显式内存序。外部 FSM 环索引和共享统计涉及不同上下文，正常 PDO 队列锁未覆盖这些所有更新。 [master/master.c:812](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:812) · [master/master.c:1451](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1451) · [master/master.c:1626](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1626) · [master/master.c:1285](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:1285) | 静态检查表明外部环的跨核观察顺序和统计清零一致性值得专测。当前没有显示运行故障的实测记录。 | 在目标 SMP 架构下做大量邮箱与周期并发压力，按端记录提交/完成/延迟。若维护本地内核分支，在调试内核用 KCSAN 校验环发布和统计，生产内核另做时延基线。 |
| P1 调度和日志成本。周期多次跨内核、内置 RT syslog 默认开启、用户库只显式预触首字节。同步 SDO 在请求进入忙状态后等待完成。 [configure.ac:1338](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/configure.ac:1338) · [lib/master.c:591](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/lib/master.c:591) · [master/master.c:2954](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/master/master.c:2954) | 首次缺页、打印、失控重试与 ioctl 锁等待会产生非线性抖动。 | 在线路径预分配、锁内存、预触页并使用绝对时钟唤醒。把告警写入有界缓冲后异步落盘。分别测试正常与故障负载的时延。 |

上线前按周期记录调度延迟、receive、domain_process、控制计算、queue/send 耗时、deadline miss、首个异常位置和恢复耗时，同时采集 WKC、数据年龄、逐从站 AL、链路、DC 偏差与网卡计数。至少比较空载、计划最高轴数、邮箱并发、网络故障四组。以周期 P99.9/P99.99/最大值及超期期限计数对照项目预算，硬件数值由测试确认。

## 6. 可离线验证的范围

IgH 自带 `libfakeethercat` 能模拟正常 PDO 交互，默认 master/domain 状态为健康，`domain_process` 和 `domain_queue` 为成功空操作。它适合 API 与过程映像语义冒烟。随本任务交付的 `tests/igh_faults` 将单网口的十个原始内核函数提取到用户态夹具，用固定时钟和模拟驱动重现 WKC、迟包、超时、链路状态及入队行为。应用层的输出门控由独立通信故障框架验证。IgH 内核 ioctl、实际 DMA/IRQ、从站 watchdog、DC 漂移、闭环运动及物理冗余需要对应集成台架。 [fake_lib/README.md:6](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/fake_lib/README.md:6) · [fake_lib/fakeethercat.cpp:460](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/fake_lib/fakeethercat.cpp:460) · [fake_lib/fakeethercat.cpp:1118](/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9/fake_lib/fakeethercat.cpp:1118) · [EtherLab 主站资料和版本文档](https://etherlab.org/en_GB/ethercat)

[故障注入与测试报告](04-通信故障注入与回归测试报告.md)
