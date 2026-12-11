# EtherCAT 通信故障回归

测试使用仓库中的 SOEM，保留 `ecx_send_processdata_group` 的真实组帧、Linux `nicdrv.c` 的索引匹配与 `ppoll`/超时处理，以及 `receive_pdo_frames` 和 `bounded_pdo_exchange` 的生产行为。测试可执行文件使用内存传输替换 `send`、`recv`、`ppoll`，拦截 `socket`，并为 SOEM OSAL 和 C++ `steady_clock` 提供同一个虚拟单调时钟。运行只需 Linux 和支持 `--wrap` 的链接器，普通用户可运行。

## 运行

从仓库根目录执行。

```sh
cmake -S . -B build/comm-faults -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build/comm-faults --target comm_faults_test
ctest --test-dir build/comm-faults -L comm_faults --output-on-failure
```

列出场景或获取单个场景的逐周期 JSON 行。

```sh
build/comm-faults/comm_faults_test --list
build/comm-faults/comm_faults_test deadline_overrun
build/comm-faults/comm_faults_test carrier_loss_recovery
```

在支持 `--output-junit` 的 CTest 版本中导出机器可读报告。`--repeat until-fail:20` 可用于重复验证。

```sh
ctest --test-dir build/comm-faults -L comm_faults --output-junit comm-faults.xml --output-on-failure
```

## 场景与断言

| 场景 | 注入与断言 |
| --- | --- |
| `nominal_split` | LRD 与 LWR 计数按 `WKC_LRD + 2 × WKC_LWR` 汇总为 42。输入更新，输出保持，只有一次交换。 |
| `reordered_frames` | LWR 帧早于 LRD 返回。实际 NIC 驱动按索引缓存及匹配，交换完成。 |
| `short_wkc` | 两次交换分别返回 40 和 28。每次独立判断，两次都不完整。 |
| `zero_wkc` | 两个 LRW 回复的 WKC 都是 0。收到的帧数有效，健康状态为失败。 |
| `wkc_consistency` | 拒绝 WKC 44，并拒绝读写方向偏差相互抵消得到的 42。仅当独立重试的 LRD、LWR 各自达标时才恢复。 |
| `combined_wkc_consistency` | LRW 回包 43 触发重试，下一次回包恰为 42 时恢复。LRW 使用报文总 WKC。 |
| `all_frames_dropped` | 两次 LRW 都丢失。虚拟时间耗尽 2,000 µs，`EC_NOFRAME` 与输入原值保留。 |
| `missing_with_high_wkc` | LRD 的 WKC 已达 42，LWR 无响应。缺帧独立计数使两次交换均失败。 |
| `late_stale_frame` | 首次交换超时后，旧索引响应先于新索引响应到达。只有新响应更新输入。 |
| `mismatched_command` | LRD 位置收到异命令返回。记录命令及收到的 WKC，保留原输入。 |
| `carrier_loss_recovery` | `send` 返回 `ENETDOWN`，两次交换失败。虚拟链路恢复后，下一个独立交换健康。 |
| `retry_preserves_payload` | 首次丢失 LWR。重试为新索引且重复同一输出载荷，收到完整回复后健康。 |
| `deadline_overrun` | 末帧在真实驱动的最后一次固定 50 µs `ppoll` 窗口返回。聚合 WKC 为 42，外层在虚拟 2,015 µs 判定该周期失败。 |
| `separate_dc_wkc` | 帧附带 DC FRMW，末尾 WKC 与首条 PDO 的 WKC 不同。分别解码 PDO WKC 和 DC 样本。 |

每周期输出的 `first` 与 `last` 是实际重试结果。`tx_frames` 是传输调用次数，`tx_errors` 是传输调用失败次数。当前 `sent` 取自 `ecx_send_processdata_group` 的返回值，表示 SOEM 已生成发送任务，因此 `sent=true` 可与 `tx_errors>0` 同时出现。`virtual_elapsed_us` 只用于断言虚拟时间下的边界处理，实时时序和压力数据需在目标平台测量。

## 扩展方式与验证范围

在 `comm_faults_test.cpp` 增加场景，按发送顺序传入 `FrameRule`。每条规则指定期望命令、WKC、相对发送时间的回复延迟以及丢包行为。规则可组合跨重试的迟到及乱序，也可注入命令不匹配。通过 `set_carrier` 控制后续传输的 `ENETDOWN`，每次交换都会检查规则消费、发送栈及 RX 槽位释放情况。把场景名同时登记在 `cases` 与顶层 CMake 的 `comm_faults` 清单中。

离线可执行文件支持单端口、预置 PDO 映射和可选的尾随 DC FRMW。真实 NIC 和驱动内核调度、IgH 内核路径、从站重新扫描与 AL 状态恢复、CiA402 停机及实际输出均需由相应层的台架测试验证。
