# IgH 1.6.9 离线 PDO 报文回归

这个独立 CMake 工程使用已审计 IgH 1.6.9 源码中的十个原始函数，验证单网口 PDO 打包、响应匹配、域 WKC 统计和故障边界。测试直接构造模拟驱动的收包和时钟，运行只需 Linux C 编译器、CMake 3.16+ 和 Python 3。

从监控仓库根目录运行。将 `IGH_SOURCE_DIR` 指向单独解压的 1.6.9 源码树，例如本机 `/home/zhuzq/workspace/ec4c_sdk/vendor/ethercat-1.6.9`。

~~~sh
cmake -S tests/igh_faults -B build/igh-faults \
  -DIGH_SOURCE_DIR=/path/to/ethercat-1.6.9
cmake --build build/igh-faults
(cd build/igh-faults && ctest --output-on-failure)
~~~

当前适用快照的归档 SHA-256 为 `2bc4d6b69ed980b896ecae9ea6603b327562dfacd3b8c1ed4e9e599a4cc4dfc3`。提取脚本校验实际编译的三个源文件和公共头文件的完整 SHA-256。生成的函数体有原文件与行号标记，留在构建目录并沿用上游 GPL-2.0-only 许可。

| 场景 | 断言 |
|---|---|
| 正常周期 | 同帧 LRW/LWR，发送 WKC 初值，WKC 聚合，读入 LRW 和保留 LWR 输出 |
| WKC 异常 | WKC 为 0、低于期望、高于期望及完整，验证域状态和读取载荷各自的语义 |
| 超时与迟包 | 达到清理条件后域 WKC 为零，迟到原包进入 unmatched 且映像不更新 |
| 边界与 poll 顺序 | 恰好等于阈值时继续等待，越过阈值但在 poll 中先匹配的回包仍被接受 |
| 链路恢复 | 模拟适配器掉线时摘除待发数据报并报告域零，重新上线后可交换 |
| 同对象重新排队 | 遗留数据报被重新排队，`skip_count` 增加，Index 从 255 回绕到 0 并拒绝旧包 |
| 两个域同时在途 | 两包逆序到达，靠 Index 匹配各域，映像不串位 |

每项分别运行 jiffies 和 CPU cycle counter 编译分支，共 14 项。jiffies 使用模拟 `HZ=1000`。cycle counter 使用模拟 1 GHz CPU。时钟完全由测试推进。

覆盖边界为单线程、单链路、PDO 数据面的十个函数。过程映像配置和 expected WKC 由夹具提供。驱动 I/O、外部数据报注入、运行统计、Linux 内存序与锁均由模拟层处理。生产验收仍需实际内核、适配器、时钟、从站、DC、邮箱及冗余台架。
