# EtherCAT CiA-402 Monitor 源码分析

审查基线为 `/home/zhuzq/workspace/EtherCAT_CiA402_Monitor` 的 `main`，提交 `e3ef3cbbad4d056b8033ddf861c7a946763f0e34`。文中的文件位置相对于该检出目录。线程、时序和故障行为来自静态源码，性能上界和真实驱动器响应需要实测。

本文保留基线证据。交付版本在 `e0aae83` 实施 WKC 精确判定，在 `372dec5` 实施前台 CSP 门控和原子模式反馈。下文的源码行号对应基线，改动与剩余风险见第 6 节。

## 1. 架构、入口和所有权

本仓库把 SOEM 2.0.0（标记的上游提交 `2f73eaa803f91f8332b5c8b047ba03a1210c9a80`）编入 `soem_static`，由 `arm_soem_sdk` 静态链接，CLI `arm_maint` 再链接 SDK。IgH 在这里属于网口冲突检测对象。应用扫描 `/proc/net/packet` 和 `/sys/module/ec_master` 参数识别其他主站，常驻服务会拒绝以共用网口状态启动。底层通过 Linux `PF_PACKET/SOCK_RAW` 与网卡直接收发 EtherType `0x88A4`，入口为单网口 `ecx_init()`。`InterfaceLock` 使用绑定到 ifindex 的抽象 UNIX socket 实现同类实例互斥，外部主站检测是启动时的快照。`CMakeLists.txt:12`、`CMakeLists.txt:38`、`third_party/soem/VERSION.txt:1`、`src/soem_bus.cpp:90`、`src/soem_bus.cpp:178`、`src/soem_bus.cpp:239`、`src/persistent_bus.cpp:39`、`third_party/soem/src/ec_main.c:218`、`third_party/soem/oshw/linux/nicdrv.c:146`

| 模块 | 职责与数据归属 | 源码入口 |
| --- | --- | --- |
| `arm_maint`、Python 脚本与 `rpc` | CLI 路由常驻控制或直接维护。Python 工作流可通过子进程标准输入输出复用 `rpc` 的扫描、CoE、ESC、EEPROM 和运动会话 | `src/main.cpp:178`、`src/main.cpp:517`、`src/rpc_session.cpp:152`、`scripts/soem_rpc.py:57` |
| `ArmController`、`drive_profile`、`EepromAccess` | 从站识别、厂商适配、CiA-402 操作及 SII/EEPROM 维护。前台命令生成目标并读取反馈快照 | `src/arm_controller.cpp:33`、`src/arm_controller.cpp:46`、`src/arm_controller.cpp:204`、`src/arm_controller.cpp:742`、`src/drive_profile.cpp`、`src/eeprom_access.cpp` |
| `control_service`、`MotionControl` | 后台进程持有控制面与总线会话。运动状态机根据反馈推进 CiA-402 和 CSP 轨迹，使用任务代次跟踪命令取消 | `src/control_service.cpp:97`、`src/control_service.cpp:322`、`src/motion_control.cpp:143`、`src/motion_control.cpp:161` |
| `PersistentPdoBus`、`SoemBus` | 前者将常驻运动数据转成 SDK 缓冲区，后者持有 `ecx_contextt`、进程映像、PDO 布局和状态。运动轴使用从站一基编号 | `src/persistent_bus.cpp:11`、`src/persistent_bus.cpp:60`、`include/soem_bus.hpp:210` |
| vendored SOEM | 扫描、配置、CoE、SM/FMMU、过程数据分片、原始套接字收发 | `third_party/soem/src/ec_config.c:172`、`third_party/soem/src/ec_main.c:2421`、`third_party/soem/oshw/linux/nicdrv.c:92` |

### 线程和进程模型

| 路径 | 并发单元与运行规则 | 源码位置 |
| --- | --- | --- |
| 前台无周期维护 | CLI 主线程执行扫描、邮箱和 ESC 操作。当前 `EC_MAX_MAPT = 1`，SOEM 配置阶段走串行映射分支 | `src/main.cpp:525`、`src/soem_bus.cpp:272`、`third_party/soem/include/soem/ec_options.h:70`、`third_party/soem/src/ec_config.c:704` |
| 前台监控或运动 | 主线程执行命令、轨迹、输出和状态检查。`soem_pdo_loop` 独立运行，按标称 2 ms 复制命令、交换过程映像、提交反馈。命令、反馈和最近交换受 `pdo_mutex_` 保护，周期计数和健康状态单独使用原子变量。前台 `monitor` 的轮询间隔至少约 20 ms，约每 200 ms 输出一次 | `src/soem_bus.cpp:881`、`src/soem_bus.cpp:901`、`src/soem_bus.cpp:1024`、`src/arm_controller.cpp:239`、`src/arm_controller.cpp:306`、`src/arm_controller.cpp:817` |
| `rpc` 运动会话 | 标准输入命令逐条执行。`motion-open` 建立前台 worker，同一 RPC 循环仍可执行状态、邮箱或 ESC 调用，两条路径共享 `SoemBus` | `src/rpc_session.cpp:179`、`src/rpc_session.cpp:194`、`src/rpc_session.cpp:222`、`src/rpc_session.cpp:270`、`src/rpc_session.cpp:415`、`src/arm_controller.cpp:742` |
| 常驻 `start-pdo` 服务 | 父进程用 `flock` 串行化启动，经 pipe 获得 `READY` 或错误。`fork` 加 `setsid` 后，单个后台执行线程拥有 `PersistentPdoBus`，串行处理 PDO、CiA-402 更新和 UNIX socket 客户端。启动阶段约 500 个 2 ms 失能检查周期成功后才发布就绪 | `src/control_service.cpp:97`、`src/control_service.cpp:114`、`src/control_service.cpp:164`、`src/control_service.cpp:322`、`src/persistent_bus.cpp:55` |

```mermaid
flowchart TD
    A[arm_maint CLI] --> B[前台主线程和 RPC 命令循环]
    A --> C[常驻控制客户端]
    B --> D[ArmController 与维护操作]
    D -->|pdo_mutex 传命令和快照| E[soem_pdo_loop]
    D -->|启动状态检查与邮箱| G[SOEM context]
    C -->|AF_UNIX| F[arm_maint_pdo 单线程]
    F --> H[MotionControl 与 PersistentPdoBus]
    E --> I[SoemBus execute_one_cycle]
    H --> I
    I --> G
    G --> J[Linux PF_PACKET 与 EtherCAT 网卡]
```

## 2. 建链、映射与 PDO 完整调用链

1. **扫描和身份配置。** `SoemBus::init` 获取网口锁、打开主网口、调用 `ecx_config_init` 扫描，从站数量超过 64 时应用退出。控制器按设备身份建立轴元数据。应用在 PRE-OP 经 CoE 遍历 `0x1C12` 和 `0x1C13` 以及 PDO entry，校验 CiA-402 对象宽度、对齐、重复项。最低覆盖为 `0x6040` 控制字、`0x607A` 目标位置、`0x6041` 状态字及 `0x6064` 实际位置。非固定 CSP 设备需要配置并确认模式 8。`src/soem_bus.cpp:239`、`src/arm_controller.cpp:46`、`src/soem_bus.cpp:411`、`src/soem_bus.cpp:475`、`src/soem_bus.cpp:483`、`src/soem_bus.cpp:538`
2. **运动过程映像。** 选中伺服加入 group 1，group 0 属于 SOEM 的全从站映射入口。group 1 逻辑基地址为 0，运动轴设置 `blockLRW`，因此这一配置优先拆成 LRD 和 LWR。`ecx_config_map_group` 采用非重叠映像，配置 SM/FMMU、分片和 IO 指针，累计输入和输出 WKC，再请求 SAFE-OP。应用读初始实际位置，预填 `CW_SHUTDOWN = 0x0006` 及保位目标后请求选中轴进入 OP，要求 AL 状态及有效 PDO 同时满足条件。`include/motion_pdo_group.hpp:8`、`src/soem_bus.cpp:560`、`src/soem_bus.cpp:596`、`src/soem_bus.cpp:621`、`src/soem_bus.cpp:654`、`third_party/soem/src/ec_config.c:1063`、`third_party/soem/src/ec_config.c:1258`、`third_party/soem/src/ec_config.c:1522`
3. **周期入口。** 前台 `pdo_worker_loop()` 获取命令快照，再调用 `execute_one_cycle()`。常驻 `service()` 先从 `MotionControl::outputs()` 取输出，经 `PersistentPdoBus::cycle()` 和 `SoemBus::exchange_persistent()` 进入同一交换函数。该函数逐轴小端写入 RxPDO 控制字和目标位置，已映射的模式位写 8。保位命令取上次成功反馈的位置，重试复用这一轮已写入的映像。`src/control_service.cpp:164`、`src/persistent_bus.cpp:60`、`src/soem_bus.cpp:794`、`src/soem_bus.cpp:964`、`src/soem_bus.cpp:1042`
4. **发送。** `bounded_pdo_exchange()` 调用 `ecx_send_processdata_group()`，按组的 `IOsegment`、`Isegment` 和 `Ioffset` 构造输入 LRD，再构造输出 LWR。通用实现还保留 LRW 分支。每个分片执行 `ecx_getindex()`、`ecx_setupdatagram()`、`ecx_outframe_red()` 和 `ecx_pushindex()`，登记接收映像地址、长度和可选 DC 偏移。单网口模式的 `ecx_outframe_red()` 实际只进入主口 `ecx_outframe()` 的 `send()`。`src/soem_bus.cpp:985`、`third_party/soem/src/ec_main.c:2464`、`third_party/soem/src/ec_main.c:2548`、`third_party/soem/src/ec_base.c:66`、`third_party/soem/oshw/linux/nicdrv.c:223`、`third_party/soem/oshw/linux/nicdrv.c:275`、`third_party/soem/oshw/linux/nicdrv.c:304`
5. **接收和提交。** 应用使用 `receive_pdo_frames()` 读取 SOEM 待接收 index 栈。`ecx_waitinframe()` 以单调时钟计时，经 `ecx_waitinframe_red()` 的 `ppoll()` 和 `ecx_inframe()` 取原始 socket 返回帧。`ecx_inframe()` 匹配 EtherType 和 index，将其他仍在等待的 index 暂存，再提供 WKC。应用核对命令，复制 LRD/LRW 数据回进程映像，分别累计读写 WKC 并释放 index。交换判定健康后才从映像解码并提交 `PdoAxisFeedback`。常驻服务以成功的 `MotionFeedback` 推进运动状态机。`src/pdo_exchange.cpp:6`、`third_party/soem/oshw/linux/nicdrv.c:342`、`third_party/soem/oshw/linux/nicdrv.c:378`、`third_party/soem/oshw/linux/nicdrv.c:482`、`third_party/soem/oshw/linux/nicdrv.c:588`、`third_party/soem/osal/linux/osal.c:34`、`src/soem_bus.cpp:992`、`src/control_service.cpp:182`

```mermaid
sequenceDiagram
    participant App as 前台 worker 或常驻服务
    participant Bus as SoemBus
    participant Lib as SOEM 分片与 index 栈
    participant Net as PF_PACKET 与从站链
    App->>Bus: 命令和最近有效反馈
    Bus->>Bus: 预填 RxPDO 并建立 2 ms 交换预算
    loop 最多两次尝试且仍有时间
        Bus->>Lib: ecx_send_processdata_group
        Lib->>Net: LRD 和 LWR 分片
        Bus->>Lib: 共享剩余时间逐帧 ecx_waitinframe
        Net-->>Lib: PDO 回包及分片 WKC
        Lib-->>Bus: 匹配返回并记录计数
    end
    alt 当前尝试完整且按时
        Bus-->>App: 提交 CiA-402 反馈和周期诊断
    else 当前周期失败
        Bus-->>App: 反馈未更新，返回交换失败和诊断
    end
```

## 3. WKC、丢帧、超时和恢复

配置期从 group 1 取 `expected = 2 * outputsWKC + inputsWKC`。拆分传输中，每个 LRD 的原始 WKC 计入输入，每个 LWR 的原始 WKC 计入输出并以两倍权重计入总数。LRW 的协议 WKC 直接计入总数，兼容分支里的 `input` 字段在这种情况下代表整条 LRW 的贡献。实际判定要求 `sent && missing == 0 && total >= expected`。WKC 是从站对数据报的处理计数，返回帧数、从站数、轴是否使能需要分别观察。`src/soem_bus.cpp:596`、`src/pdo_exchange.cpp:18`、`include/pdo_exchange.hpp:8`

| 观测 | 当前判定及处置 |
| --- | --- |
| 匹配回包但 WKC 为零或偏低 | `missing` 可为零，仍按总 WKC 判失败。空回包、零计数和部分计数可用 `no_frame`、`input`、`output` 区分。所有可见帧的计数仍低于期望时，不发布新的轴反馈。`src/pdo_exchange.cpp:18`、`include/pdo_exchange.hpp:12` |
| 丢帧、晚到或命令不匹配 | 目标 index 到期未匹配时记录 `missing` 与 `no_frame`，匹配 index 但命令不同则记录 `command_mismatch`、方向和回包 WKC。出现 `missing` 时即使其余帧总数足够也判失败。应用保留第一和最后一次尝试，可看到是否恢复以及首次检测到的异常。`src/pdo_exchange.cpp:32`、`include/pdo_exchange.hpp:15` |
| 乱序回包 | NIC 层缓存其他处于 `EC_BUF_TX` 的 index 到 `EC_BUF_RCVD`，待轮到该 index 时取回。接收后应用逐个释放 index，并重置待接收栈。`third_party/soem/oshw/linux/nicdrv.c:397`、`third_party/soem/oshw/linux/nicdrv.c:444`、`src/pdo_exchange.cpp:38` |
| 一次周期内恢复 | 最多两次完整尝试，逻辑截止时间为 2000 µs。每次分配的接收预算取 1000 µs 和周期剩余时间的较小值。同一次尝试内全部分片共用接收截止时间。各尝试的计数相互独立，即使收到完整回包，超过周期截止时间也失败。`include/pdo_exchange.hpp:20`、`src/pdo_exchange.cpp:8` |
| 前台持续失败 | worker 保留上次成功反馈。连续 5 个周期失败时置不健康，尝试一次 `CW_SHUTDOWN` 并退出循环。`pdo_running_` 仍需由主线程清除及 `join`。正常前台关闭会尝试退出到 PRE-OP，关闭函数没有返回失能及 PRE-OP 的逐轴确认结果。`src/soem_bus.cpp:847`、`src/soem_bus.cpp:894`、`src/soem_bus.cpp:1068` |
| 常驻周期失败或活动时严重超时 | 同周期的重试无法恢复即退出工作循环。活动轴存在时，唤醒延迟或测得交换耗时超过 20 ms 同样触发收尾。收尾尝试发送 Shutdown，最多循环 1000 次，要求 50 个连续健康周期且活动轴反馈都是失能，随后确认总线 PRE-OP。失能判定也接受 CiA-402 的 Fault 和 Not Ready 状态。持续断链会报告失能或 PRE-OP 未确认。`src/control_service.cpp:164`、`src/control_service.cpp:295`、`src/soem_bus.cpp:812`、`include/cia402_defs.hpp:75` |

当前项目依靠周期内重试及服务退出实现故障处置。vendored SOEM 包含 `ecx_recover_slave()`、`ecx_reconfig_slave()` 和双网口初始化能力，应用周期没有连接这些路径。实际安全动作和制动时序取决于从站 watchdog、驱动器参数和设备的安全链路，应用日志只能说明软件获得了哪些反馈。`third_party/soem/src/ec_config.c:1538`、`third_party/soem/src/ec_config.c:1601`、`third_party/soem/src/ec_main.c:231`、`src/soem_bus.cpp:264`、`src/soem_bus.cpp:1082`

邮箱、ESC 寄存器和 AL 状态各用独立超时。当前头文件定义 `EC_TIMEOUTRET = 2000 µs`、`EC_TIMEOUTRET3 = 6000 µs`、`EC_TIMEOUTRXM = 700000 µs` 和 `EC_TIMEOUTSTATE = 2000000 µs`。启动按轴做状态检查或邮箱访问，因此启动的墙钟时长可远大于周期预算。`ecx_statecheck` 轮询可发出独立寄存器数据报，`ecx_srconfirm` 也具备非 PDO 的收发重试。`third_party/soem/include/soem/ec_options.h:87`、`third_party/soem/src/ec_main.c:1063`、`third_party/soem/oshw/linux/nicdrv.c:611`、`src/soem_bus.cpp:603`、`src/control_service.cpp:384`

## 4. 实时性与并发审查

| 优先级与结论 | 代码上的因果链 | 改造验收 |
| --- | --- | --- |
| **P0 前台模式反馈存在数据竞争** | worker 先启动。非固定 CSP 轴若未映射 `0x6061`，主线程确认后写入 `sdo_modes_[i]`，同一时刻 worker 可无锁读它。命令快照锁未覆盖该读写。`src/soem_bus.cpp:645`、`src/soem_bus.cpp:695`、`src/soem_bus.cpp:717`、`src/soem_bus.cpp:1017` | 由周期所有者更新配置或发布不可变快照。用不接网卡的并发替身检查启动与重配流程 |
| **P0 总线事务所有权分散** | 前台启动阶段 `ecx_writestate`、`ecx_statecheck`、CSP 邮箱可与 PDO 共享 context 和 port。`rpc` 保持 `motion-open` 后仍能进入维护分支。底层 index 和 RX 锁分别覆盖部分操作，`rxbufstat` 的部分读写采用不同锁边界或无锁。`SoemBus` 公开可变 `context()` 与 `raw_slave_mut()`，生命周期字段本身也没有跨线程同步约定。`src/soem_bus.cpp:654`、`src/rpc_session.cpp:194`、`src/rpc_session.cpp:290`、`src/rpc_session.cpp:415`、`include/soem_bus.hpp:134`、`third_party/soem/oshw/linux/nicdrv.c:223`、`third_party/soem/oshw/linux/nicdrv.c:262`、`third_party/soem/oshw/linux/nicdrv.c:378` | 单执行上下文串行拥有总线。邮箱按周期预算调度，维护写入在明确的非运行窗口执行。离线检查启动、运动、维护及关闭的交错 |
| **P0 应答质量标签不足以追踪数据新鲜度** | 前台第一次成功后置 `has_valid_pdo_ = true`，后续失败保留旧位置和 `fb.valid`，前四个失败周期仍可返回健康。`last_wkc_` 和计数在互斥区外更新，快照可能混用当前周期诊断与上轮反馈。`diagnostics()` 也未返回 `last_exchange`。`src/soem_bus.cpp:920`、`src/soem_bus.cpp:934`、`src/soem_bus.cpp:1062`、`src/soem_bus.cpp:1068` | 原子发布周期号、采样时刻、WKC、反馈年龄及故障分类。运动状态推进显式要求反馈新鲜 |
| **P0 接收时间上界和 TX 错误可见性不足** | `execute_one_cycle` 在打包轴数据后开启 2 ms 逻辑预算。发送每片用 `send(..., 0)`，组函数忽略每片返回值且在有数据时回 `1`。接收层固定 `ppoll(50 µs)`，`do-while` 至少运行一次，剩余预算为零时也会进入，每个剩余分片都可能多一次等待。2 ms 内完成判定约束不了系统调用、排队、锁等待和反馈发布的最坏耗时。`src/soem_bus.cpp:964`、`include/pdo_exchange.hpp:23`、`src/pdo_exchange.cpp:15`、`third_party/soem/src/ec_main.c:2464`、`third_party/soem/src/ec_main.c:2501`、`third_party/soem/oshw/linux/nicdrv.c:290`、`third_party/soem/oshw/linux/nicdrv.c:511` | 用统一绝对截止时间覆盖收发和必要的发布步骤，区分 socket TX 失败、无回包、迟到、WKC 偏差和进程映像无效 |
| **P1 总 WKC 可遮蔽局部异常，分片 index 边界需预检** | 当前接受 WKC 超额，未独立验证读写及各分片的期望。接收以当前 index 和命令关联回包，应用层未核对对应逻辑地址和长度。`EC_MAXBUF = 16`，`ecx_getindex` 全忙后仍返回槽位，`ecx_pushindex` 满栈停止登记。较大映像或共享 port 的并行事务需要压测。`include/pdo_exchange.hpp:12`、`src/pdo_exchange.cpp:11`、`third_party/soem/include/soem/ec_options.h:25`、`third_party/soem/src/ec_main.c:2363`、`third_party/soem/oshw/linux/nicdrv.c:223` | 启动时计算峰值在途分片和邮箱槽容量。记录超额 WKC、逐方向及逐分片观察值，并验证重排与晚到场景 |
| **P1 周期计算和控制面存在长尾** | 常驻循环在 PDO 之后处理最多 8 次 accept、最多 16 个客户端的解析、格式化及回复。`MotionControl::outputs()` 每轮构造向量，解析和结果转换生成动态对象。前台 worker 在普通 `std::mutex` 上和普通调用线程竞争快照。`src/control_service.cpp:157`、`src/control_service.cpp:183`、`src/control_service.cpp:206`、`src/motion_control.cpp:207`、`src/soem_bus.cpp:901`、`src/soem_bus.cpp:1050` | RT 热路径中禁止不可界定的堆分配、日志和控制面 I/O，以有界队列对接非 RT 控制线程，比较空闲与负载时的周期分布 |
| **P1 调度条件与时间统计尚未统一** | worker 忽略 `mlockall(MCL_CURRENT)` 和 `SCHED_FIFO/10` 的错误。常驻路径会记录失败并继续。应用未设置 CPU 亲和或驱动 IRQ 分配。前台用累加 deadline，短时超期会追赶。常驻用本轮实际起点加 2 ms，避免追赶但会累积相位偏移。常驻交换计时也未覆盖 socket 命令处理和整轮反馈转换。`src/soem_bus.cpp:1024`、`src/soem_bus.cpp:1093`、`src/control_service.cpp:145`、`src/control_service.cpp:164`、`src/control_service.cpp:291`、`src/persistent_bus.cpp:67` | 明确超期跳周期策略。报告启动调度参数、周期释放抖动、执行时间、预期与实际周期和丢 deadline 次数，并在 PREEMPT_RT 台架核查 NIC IRQ 与采样时钟 |
| **P1 前台 CSP 确认与故障收尾存在验证缺口** | 已映射 `0x6061` 的前台模式轮询到达 250 次上限，缺少显式的最终失败检查。worker 故障时尝试一次 Shutdown 后退出，`pdo_running_` 仍为真，后续前台关闭可能进入仅写命令快照并等待的分支，彼时已无 worker 继续发送。常驻故障日志用通用 `WKC不足`，底层缺失、命令不匹配、逾期和 TX 异常难以通过该日志区分。`src/soem_bus.cpp:740`、`src/soem_bus.cpp:850`、`src/soem_bus.cpp:1082`、`src/control_service.cpp:174` | 把 CSP 确认失败写入退出状态。收尾区分 `worker_alive` 和运行请求，并验证最后的失能及 PRE-OP，保留触发关闭的原始故障原因 |

当前仓库包含 `ecx_configdc()` 与 SYNC0/SYNC1 库实现。应用启动路径未建立 DC 参考和同步监控，实际应用的 2 ms 周期来自 Linux `steady_clock` 和 `sleep_until`。组内存在 DC 能力时 SOEM 发送函数可附加时钟数据报，应用接收函数也可解析其偏移。启用应用 DC 需要配置从站、确定何时采样应用时间并测量相位误差，不能由 CSP 或标称周期推导。`src/soem_bus.cpp:560`、`src/soem_bus.cpp:1031`、`third_party/soem/src/ec_dc.c:33`、`third_party/soem/src/ec_dc.c:250`、`third_party/soem/src/ec_main.c:2436`、`src/pdo_exchange.cpp:20`

## 5. 现有测试切点与故障回归范围

- `pdo_exchange_test` 用链接包装替换 `getindex`、`setbufstat`、`outframe` 和 `waitinframe`，保留真实 SOEM 组包和应用端 WKC 统计。已有用例覆盖 LRD/LWR 正常值、WKC 零、缺帧、单次及双次尝试、逾期和重发相同目标。包装层屏蔽 Linux NIC 调度、并行 slot 分配以及真实媒体状态。`CMakeLists.txt:72`、`tests/pdo_exchange_test.cpp:16`、`tests/pdo_exchange_test.cpp:49`、`tests/pdo_exchange_test.cpp:75`
- 现有 `control_lifecycle` 由测试替身构建服务并测试客户端和退出。生产路径的 `SCHED_FIFO`、真实从站的 CiA-402 状态与驱动器 watchdog 需要各自验证。布线断开、恢复后的数据新鲜性、失能确认失败和手动重启行为适合纳入后续台架验收。`CMakeLists.txt:111`、`tests/control_lifecycle_mock.cpp`、`tests/control_lifecycle_test.py`

## 6. 交付版本的变更

| 修复或新增验证 | 改动与覆盖 |
| --- | --- |
| SOEM 故障回归 `56845b9` | `tests/comm_faults` 保留生产 SOEM 组帧、NIC 收发处理、应用 WKC 统计与重试，在系统调用边界注入故障和虚拟时间。 |
| PDO 精确计数 `e0aae83` | `PdoWkcExpectation` 要求 WKC 恰好达到期望。LRD/LWR 分拆时，输入和输出各自核验。前台 OP 启动门控读取本轮 `last_exchange_.healthy`，复用这一判定。 |
| 前台 CSP 门控 `372dec5` | 用原子模式值发布未映射 `0x6061` 的 SDO 结果。启动要求本轮 PDO 交换健康且所有活动轴反馈有效，非固定 CSP 轴需显示模式 8。未确认或通信故障时启动失败并进入收尾。 |
| 剩余并发边界 | CoE/AL 与 PDO 的共享 context、逐周期数据新鲜度、每片计数验证、前台失能确认和底层时间预算均列入后续阶段。 |

[商业对标和改造路线](03-商业主站对标与改造路线.md) · [故障注入与测试报告](04-通信故障注入与回归测试报告.md)
