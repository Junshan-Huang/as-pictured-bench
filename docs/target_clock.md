# 从主机事件到目标部署时间

支持离线分析和可选的串行闭环实验。[八题榜单](protocol.md#eight-scene-results)采用扣除已记录渲染暂停的任务时间，保留主机差异。目标是让相同初始状态、相同决策和相同目标延迟在不同主机速度下得到相同的物理演进。

## 谁解释什么

| 层 | 输入和职责 | 不能假定的事 |
|---|---|---|
| SimpleRUA 的 Harness 适配器 | 启动原生 CLI，解析自己的协议，按能力提供提交、请求、工具和用量证据 | 其他 CLI 有相同事件名、相同 token 口径或相同粒度 |
| SimpleRUA 的记录器 | 统一记录 H 单调时间、提交、进程退出、工具、动作、反馈及其关联 | 一段 CLI 空白全部在推理，或者两个相邻事件必然因果相关 |
| SimpleRUA 的 TargetClock 和 Camera | 只消费依赖、资源、目标延迟、控制和采样频率 | 主机暂停会阻断外部的推理、网络或其他资源 |
| AsPictured 的协议 | 从公共事件冻结决策序列和可替换的延迟，确定截止、反馈和终止语义 | 任何一个模型或 harness 的私有日志格式 |
| Panda 回放 | 按指定时刻取规划快照、提交控制、推进物理、采样，检查动作结果 | 更改时序后还会得到相同的观测 |

接入新 harness 时实现已有的 prepare 和 events，并在 SimpleRUA 的注册表登记。只有适配器需要了解原生字段。可选的 instrument(launch) 返回配置好采集的 Launch，submitted(event) 识别明确提交，model_requests(trace) 生成 ModelRequest，native_usage(trace) 提供独立的整轮用量回执，host_events(trace) 补充原生工具边界。默认都可以缺省。计时协议不按模型名或 CLI 名分支。旧版本的提交标记由原适配器从已有记录恢复。

每个 ModelRequest 用 id 区分请求。start_ns 和 end_ns 表示有证据的请求区间。points 中的时间点使用主机单调纳秒，usage 保留适配器有依据的原生统计。只有输出收件时间时可只提供 receipt。请求级记录缺失时仍能运行工具、物理和相机时间轴。未知用量保持缺失。禁止把整轮 token 平摊给各次请求。

## 计时口径

- 首张图准备完毕，agent 启动时设 T 为零。收到明确的 agent.submitted 时结束。没有提交信号时，取成功退出 agent.reaped，并记录实际使用的边界。目标截止优先于同时发生的交付。遇到中断、不完整或有歧义的历史记录直接报错。
- 在依赖都完成、独占资源空闲后才可开始工作。并发操作的汇合点取最晚完成时间。相同区间只经过一次。例如物理线程因评测落盘暂停，而 agent 的推理仍在继续，暂停不会另计费用，也不能从推理耗时扣除。
- 控制频率 250 Hz。读取规划快照和提交控制是两个事件，前者可能早数个 tick。控制向上对齐，下一步开始施加目标。曝光读取当时最后完成的物理步，同刻先完成物理步。任意时刻有 0 ≤ T − S < 4 ms，控制边界上 S = T。
- 相机从 T=0 按 30 Hz 连续曝光。第 n 次曝光取 ceil(n × 10⁹ / 30) ns，固定 10 ms 后可用。普通取图使用最近可用且采样年龄不超过 100 ms 的图。动作反馈还要求曝光时刻不早于该调用最后一个动作结束。图像传输成本单列。
- 主机物理求解、评测专用渲染、打分、归档、视频编码与线程等待没有单独的目标成本。模型、网络、工具计算、规划、图像交付以及真实机械运动有部署成本。目标设备参数仍需标定。

## 离线验证

在项目虚拟环境中执行，RUN 指向已有完整运行，OUT 使用新的实验目录。

```bash
OUT=output/$(date +%y%m%d-%H%M%S)-clock
python scripts/timeline/target.py "$RUN" "$OUT/original" --verify-original
python scripts/timeline/target.py "$RUN" "$OUT/estimate"
python scripts/timeline/target.py "$OUT/estimate/plan.json" "$OUT/normal" --physics
python scripts/timeline/target.py "$OUT/estimate/plan.json" "$OUT/slow" --physics --host-pause-ms 300
cmp "$OUT/normal/target.jsonl" "$OUT/slow/target.jsonl"
cmp <(gzip -dc "$OUT/normal/frames.jsonl.gz") <(gzip -dc "$OUT/slow/frames.jsonl.gz")
```

原时序验证逐帧比较所有物体位置、四元数、七个臂关节和两个指关节。早期轨迹没有 plan_tick 时，用规划开始前最后一个已完成的物理步恢复，任何不一致都会报出首个偏差。验证通过只说明这些状态相等。

当前提取器支持串行的动作与取图。plan.json 在互斥的动作、等图和图像交付区间之间保存 delay_ns，包含规划在内的残余 H 间隔暂作目标延迟代理，标为 host_gap_proxy。plan_ns 是其中的规划快照至提交部分。图像交付暂取 Sol 第二题的中位数 31.058525 ms，可用 --image-ns 替换。更换延迟时同步修改 latency_source。没有目标设备实测时，残余延迟可能混入主机开销，不能直接用于跨模型排名。原生请求时间用于核查，当前不额外相加。

仅使用原动作 tick 数可得到有条件的时长估计。--physics 会在思考和等待期间继续推进物理，逐次重算动作时长，保存每次曝光的物理状态。动作结果发生变化时写出 divergence_step，停止并返回非零，不继续执行依赖旧反馈的指令。此前画面也可能已经改变。要得到正式成绩，需在新观测下重新运行闭环策略。闭环模式见下节。

## 串行闭环实验

从仓库根目录激活项目环境后执行。示例使用固定延迟和脚本策略，可以直接在本地运行。受信任脚本的工具列表不含 `run`。只有同时指定 `--agent scripted` 和 `--target-profile` 的实验才省去命令沙箱预检。所有真实模型及常规套件仍需通过命令沙箱预检。使用 `--policy module:function` 可替换受信任的脚本策略。其他 harness 直接沿用各自的启动参数。

```bash
OUT=output/$(date +%y%m%d-%H%M%S)-target
as-pictured --task oi_0610 --agent scripted --target-profile configs/target-probe.toml --output "$OUT"
python scripts/timeline/audit_target.py "$OUT"/*-scripted
python scripts/timeline/export.py "$OUT"/*-scripted "$OUT/host" --speed 1
```

启用后，SimpleRUA 在每次工具请求、观测、规划和结束边界把世界推进到对应的 T。两次请求之间，物理计算可以等到下一条输入到达再补齐。在任何外部动作生效之前，已经流逝的目标时间都会反映在世界状态上。主机在补算时可以变快或变慢。每局有自己的控制器、相机队列与时钟。

| 配置 | 含义 |
|---|---|
| camera.hz、latency_ns、max_age_ns | 默认 30 Hz、10 ms、100 ms。曝光与交付分离，允许读取此前已交付的最新帧 |
| decision_ns | 每次外部决策的固定延迟，含结束前最后一段。省略时使用启动或上次桥接回复发出至下一次请求或提交的 H 差值，可能包含 CLI 和通信开销 |
| shell_ns | 每次沙箱命令的固定延迟，省略时按本机实测耗时计入 |
| plan_ns、tool_ns、image_ns | 规划或批量校验、桥接分发、图像编码和交付的目标成本。真实渲染和评测写文件期间不会再次收费 |
| decisions_ns、plans_ns | 可选的有序延迟前缀，用于复现已知输入。用尽后回到对应的单值配置 |
| limit_s | 可选的实验截止秒数。默认使用任务时限 |

固定配置是时钟测试输入。真实模型测试应另存配置，删除固定 decision_ns 和 shell_ns 后可测量本机代理值。模型内部、网络、CLI 等已经包含在外部决策区间时，不能重复加上请求遥测。要用于正式排名仍需定义目标推理设备、网络、控制器和图像传输的实测配置。

每个 target.* 事件保留 seq、call、起止纳秒和物理 tick。H 时间戳始终记录实际执行。检查 trace/session.jsonl 中 target.camera 的 frame、sample_ns、available_ns 和 ready_ns，可追踪某次反馈。视频 PTS、逐帧归档及评分使用 T。若结束时刻位于两个曝光之间，额外保存仅供评分的终局帧。它可能和前一曝光共享物理 tick。截止时尚未就绪的图像不会作为反馈交付。

`python scripts/timeline/audit_target.py RUN_A RUN_B --same` 会逐帧复算分数，核查因果关系与最终状态，并比较时间事件、物体姿态、关节、逐帧指标和交付的观测 PNG。多轨查看器按 H 播放，顶端 T 和左侧 S 对应已发布的画面。实验结果带 experimental 标记，单独存放，常规榜单会拒绝混入。

当前闭环以串行工具调用为前提。真实 CLI 若在工具执行期间继续发起后台计算，桥接层无法单独还原这部分工作的依赖。固定时延可验证调度逻辑，实际 H 代理仍可能受主机竞争影响。多局共享推理服务的资源隔离和异步因果调度属于 R4。


## 跨设备对照顺序

1. 固定两端代码、依赖、资产、物理参数、相机、脚本和目标延迟。记录实际渲染设备、驱动和并发负载。每台机器先独立重复，再跨设备比较，最后加并发。使用上面的脚本入口和 --same，H 可以不同。
2. 分别检查 T、采样和交付次序、物理状态、评分、观测。摘要不同就定位首个分歧，区分渲染差异和物理差异。相同型号双卡只覆盖同机换卡。异构设备和多机需另测。
3. 固定脚本验证通过后，再对真实模型及本地推理做重复实验，分别报告原生耗时、[请求覆盖与用量](host_logging.md)和假设的目标延迟。固定延迟不会检验模型服务争用。只要时序变化影响观测或后续动作，就要重新闭环运行。

### 三机复核记录 · 2026-12-19

对照平台为 EPYC 9354 + RTX PRO 6000、Ryzen 9950X3D + RTX 5090、Core Ultra 285K + RTX 5090。三台机器使用同一组资产、Python 3.11.15 和相同版本的依赖。每台各做两次基线、一次统一 NumPy 和 OpenBLAS 数值路径的实验、一次在此基础上关闭 PhysX 持久接触流形（PCM）的实验。两条脚本分别是 oi_0610 的空载动作和 oi_0777 的抓取、受阻回撤与释放。没有调用真实模型。

- 基线在各自机器上可重复。空载测试 T 均为 4.273117050 s，物体姿态、关节与观测 PNG 一致。跨机逐帧评分存在浮点尾数差异。固定 OpenBLAS Haswell 和禁用 NumPy 的 AVX-512 分派后，三机空载摘要一致。
- 默认 PCM 下抓取脚本的三机 T 均为 33.705450384 s。即使统一数值路径、前 3 次控制目标完全相同，Intel 主机与两台 AMD 主机仍在第 7734 步出现护肤瓶与桌面的冲量差异。触发腕力保护相差 1 步，终局香水瓶中心相差 46.83 mm。只核对总 T 会漏掉这类分歧。
- 在诊断进程中关闭 PCM 后，两条脚本均通过三机严格核对。抓取 T 变为 33.672117050 s，保护触发时刻和力值也发生变化。该实验改变接触模型，实验期间没有修改默认配置。两条脚本的结果不能推出所有场景跨设备等价。

跨设备合并前需要比较真实接触任务的状态、控制分支和交付观测。只改浮点比较容差不能解决物体终局差异。


### 后续默认设置

AsPictured 的新局在创建场景时关闭 PCM，记录实际生效的 `metadata.contact_physics.enable_pcm`。SimpleRUA 的其他环境保留原行为。旧正式局和旧回放计划缺少该字段时按开启 PCM 重建。早期手动关闭 PCM 的诊断局需要在计划副本中显式指定 `enable_pcm=false`。原始证据保持不变。统一 NumPy 和 OpenBLAS 分派仍是独立的实验条件。
