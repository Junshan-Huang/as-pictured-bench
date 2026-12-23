# R1　沿着主机时间 H 检查一次 rollout

先选一个动作。向上看谁发起了它，向下看执行时发生了哪些物理步、渲染、评分和反馈。不同轨道可以同时工作。**时间轴上的一秒只经过一次。**

本阶段只测量 H。S 是模拟世界实际推进的物理时间。T 由目标机器人、推理配置和计时协议决定。这里不估算 T，也不改变超时、控制和计分规则。总体目标及下一阶段见[开发路线图](roadmap.md)。协作与合并安排见[协作计划](coworking.md)。

## 时间基准与可见性

- H 的零点取物理进程第一帧开始采样的单调时钟读数。它包括开局图像准备、agent 启动、任务运行期间的所有暂停，以及可观测的退出收尾。场景加载、首帧之前的初始化、离线封装和回放导出不在此窗口。最后一个事件的结束时间可能晚于最后一帧。
- 使用同一台主机的 monotonic_ns。索引以 int64 保存相对零点的纳秒数。绝对读数等于 origin_ns 加相对值。第一帧 wall_ns 用于与外部日志近似对照。它和单调时钟分开读取，不提供跨机器的精确同步。
- S 取当前所示样本的 tick 除以 physics_hz。这里每步推进 4 ms 的物理世界，主机实际计算一步的时间可长可短。原视频的 PTS 使用采样 H 扣除历史相机暂停并取整到微秒。PTS 和既有 task_s 都不能代替 H 或 T。
- 在 H 时刻，回放只选择 published_ns 已到达的最后一条帧记录。复用时，像素来自 source_frame，所示 S、夹爪宽度和原评分来自当前采样。工具端只把新 RGB 及匹配状态交给 agent。查一次具体返回要用 observation 的 sampled_tick、sampled_ns 和文件名。
- 这是离线检查器。表格会预告后续事件，也会显示当前事件最终的结束时间。曲线、私有状态、评分和未来记录都不进入 agent 的观测。

## 五类事件

| 类别 | 记录的边界 | 如何解读 |
|---|---|---|
| 模型与 harness | agent.launch 从启动调用到进程创建返回。agent.session 从开始启动到收集器读完输出并等到进程退出。runner.tail 到监督器写下退出状态。message 是消息到达点 | 老记录只有 agent.exit 时，会话包含收尾。Codex 的 cli.call、cli.mcp 是原生 item 开始和完成通知的接收时间。其余 harness 可通过 Harness.host_events 增加专属事件 |
| 工具与本地计算 | tool 覆盖桥接端收到请求到构造好结果。shell 覆盖沙箱调用。validate 覆盖批动作校验。view 标记读图 | 包含等待和调度。CLI 通知可能晚于桥接端实际接收，保留这种偏移。未看到的推理、首 token、服务排队、网络和 shell 内部子步骤保持未知 |
| 动作与物理世界 | plan 覆盖成功提交前的规划和控制目标计算。motion 从任务提交给控制器到结束。waypoint 是路点。retreat 从触发保护到动作结束。physics 是每次 advance 的起止 | motion 起始 tick 表示提交时的状态，下一步才会应用目标。physics 包括控制、物理求解及相关回调。只记录送达最后一帧的步。contact 用两次相邻采样间的指尖接触状态表示，精度受相机采样间隔限制 |
| 感知与交付 | sample 读取状态，transport 覆盖发送前至主进程接收完成，render 只记录新画面，publish 覆盖发布回调。camera.wait 从请求到拿到样本，camera.png 到图像写完并记录 observation | transport 含排队及接收等待。publish 的 reuse 标记回调未更换工具端图像。PNG 写好后，模型实际读到它的时刻仍可能更晚。老帧仅有 camera.pipeline 总区间 |
| 评测与基础设施 | evaluate 计算逐帧指标，report 写入报告及整理帧元数据，encoder.wait 等待编码容量，encoder.queue 从提交到工作线程开始，encode 转换、编码并写入视频容器。camera.pause 覆盖物理进程等待相机追上的区间 | 此类事件用于解释主机负载。视频编码和评测专用评分通常没有真机成本。遇到重叠，先查真实活动和依赖，不能直接把暂停从整局扣掉 |

没有新画面时不会虚构 render。指尖标签 L、R、LR 分别表示左、右、双指有接触冲量，不能据此断言抓稳或接触了哪个物体。失败、中断时保留已有原始边界。没有结束证据的区间在索引中保留空值，查询时单列。

## 文件和接口

AsPictured 在环境元数据中开启 host_timing。物理进程把每步的两次读数随下一次采样送出，主进程及视频线程补充各自的时间戳。物理线程不为每一步单独写文件。SimpleRUA 记录通用事实，AsPictured 用每帧私有状态扩展接触事件。

| 文件 | 用途 |
|---|---|
| video/frames.jsonl | 含绝对时钟、帧来源、物理步和帧处理阶段的原始记录 |
| trace/session.jsonl 和 harness 原生日志 | 保存工具参数、原始事件、观测来源、动作结果和原生边界。按私有数据处理 |
| trace/trajectory.parquet | 逐帧姿态、关节、夹爪和原评分。用 frame 和 tick 对齐 |
| trace/host_events.parquet | 正常结束和环境终止后自动生成的事件索引。早期运行可离线生成可恢复部分 |

索引格式 simple-rua.host.v1。元数据包含 episode、clock、origin_ns、wall_ns。每行有 id、kind、name、start_ns、end_ns 和可用的 tick、frame、step、call、pid、native_id、outcome。id 在一份索引内唯一，存储顺序不代表发生顺序。用 start_ns 排序。起止相等表示瞬时点。跨进程区间的 pid 指采集端或执行端，原始记录保留各端读数。缺失项为 null。

一次 tool 可以包含多个 step。单个机器人桥接端串行处理请求，用 call 关联动作、等待和反馈。原生 item 与桥接调用使用不同的 ID 域，保留各自的证据，不能只凭时间包含就认定因果。观测还可按 tick 追到取样帧，再沿 source_frame 找到像素来源。新任务可用 write_host_events 的 extra 和 finish 回调追加事件，传入绝对单调时钟纳秒。

## 运行与查询

安装脚本固定了配套的 SimpleRUA 提交。下面命令在项目根目录激活虚拟环境后运行。RUN 指向已有的一局，OUT 指向本次离线分析目录。

```bash
OUT="$PWD/output/$(date +%y%m%d-%H%M%S)-timeline"
mkdir -p "$OUT"
python scripts/timeline/export.py "$RUN" "$OUT/episode"
python scripts/timeline/query.py "$RUN/trace/host_events.parquet" 5.77 5.82 tool plan motion physics render
```

第一条 Python 命令生成独立 HTML。若原运行没有事件索引，则在 OUT 下生成 episode.parquet，查询时使用该路径。数值窗口使用左闭右开的 H 秒。查询返回相交事件的原始起止和窗口内已知区间的并集。要分析动作占用就只选动作，加入整段会话会覆盖几乎整个窗口。

HTML 使用空格播放，方向键切帧，滚轮缩放，点底部进度条定位，选中事件后用方括号切到相邻事件。下方显示精确起止和关联信息。短条在画面上有最小宽度，数值以索引为准。HTML 内含相机视频、目标图和私有测量，适合离线复核。

导出 MP4 还需要 Playwright 的 Python 包、可用的 Google Chrome 或 Playwright Chromium、FFmpeg 和中文字体。speed 是每秒视频播放的 H 秒数，window 是下方标尺的跨度。start 和 stop 仅截取 MP4，HTML 保留整局。

```bash
python scripts/timeline/export.py "$RUN" "$OUT/full" --speed 0.4
python scripts/timeline/export.py "$RUN" "$OUT/detail" --start 5.74 --stop 5.88 --window 0.08 --speed 0.01
```

## 第二版记录与适配器边界

host_timing 设为 2 时增加下列证据。旧索引继续可读。

| 事件 | 解释 |
|---|---|
| agent.submitted、agent.reaped | 适配器确认收到最终提交，或进程被回收。提交记录不强行终止在线运行 |
| model.sampling | 包含工具等工作的外层采样。和内层请求有重叠，不能相加 |
| model.request、model.* | 适配器可选的请求区间和稀疏时间点。trace/model_requests.jsonl 保存统一结构。空文件表示无可用证据 |
| mcp.send、command.send、command | MCP 客户端 PID 和 RPC ID 对应桥接 call，批量动作共享 call，各有自己的 step。命令区间包含执行等待，不能与 motion 相加 |
| clock.sleep、clock.wake、clock.lock | 等待周期、超出预定等待的返回开销、获取锁。它们包含函数开销，不能全部解释成调度或争锁 |
| score、pose.pack、pose.write、score.return | 评分、整理和序列化、写入、返回。写入区间止于 Python 写调用返回，不证明数据已持久化到设备 |
| camera.compress、camera.write、camera.ready | PNG 编码、写文件及关闭、文件可读。此时模型可能还没收到图片 |
| camera.checked | 环境显式允许复核静态画面时，记录复核 tick。返回的 RGB 和状态仍属于原 sampled_tick。动作反馈的最小 tick 约束仍检查原图 |

Codex 适配器使用会话专属的回环 OTLP 接收器。仅保留白名单内的标识、模型名、计时和计数，通过同批次的墙钟与单调钟读数近似映射到 H。无 ID 的时间点只匹配唯一覆盖它的请求。接收端时钟误差和系统时钟跳变会限制精度。CLI 的采样区间可能包含其他工作。Claude Code 使用同一采集器和独立的字段白名单。其余适配器可沿用公共进程、工具和物理事件。

## 逐请求遥测

新局结束后自动写入两份私有文件。旧局如保留了原生遥测，可执行 `python -m simple_rua.recording.requests RUN NEW_DIRECTORY` 在新目录中重建。只有核对通过才返回零。暂停局可在新的输出目录再次核查，不改写评测原件。

- `model_requests.jsonl` 用 id 对应索引的 native_id。Codex 的 start_ns 是客户端发请求的时刻，end_ns 是观测到完成、失败或未完成响应的时刻。各次重试独立保存。缺少终点时保持空值。未配对的计数标为 unlinked_usage，不增加已完成请求数。时间轴分开展示外层采样和模型请求，入和出是本次输入、输出 token。旧版 Codex 的外层区间仍按采样展示。
- Claude Code 的 `trace/claude-timing.jsonl` 只保留请求标识、模型、时间和状态。适配器用服务端 request_id 将[官方请求 span](https://code.claude.com/docs/en/monitoring-usage#traces-beta)与流式输出关联。标记 `timing_source=claude_code.llm_request` 的起止区间覆盖含重试的逻辑请求。`attempts` 为尝试次数，`points.attempt_1` 等为各次尝试的客户端事件时间。`ttft_ms` 记录最终响应尝试到首个流事件的原生耗时。
- Claude Code 的 `sampling_start` 和 `sampling_end` 单列 CLI 观察区间，分别对应读到 requesting 状态和 message_stop 或明确错误的时间。`receipt`、`text`、`arguments`、`thinking`、`stop` 分别标记首次收件、第一段文本、参数、思考和末包的读取时间。旧局、进程被截断或原生遥测受限时，缺失的原生边界留空。保留可观测的外层采样，未结束区间的终点为空。禁止用收件时间减去 ttft_ms 回填发起时刻。
- `model_usage.json` 按状态汇总，completed_totals 仅累加全部完成请求都具备的字段。Codex 的缓存输入和推理输出分别包含在输入和输出中。native_totals 独立来自整轮回执。核对时只比较双方都报告的字段，差值见 completed_minus_native。禁止重复加总。
- 对有逐请求遥测的评测，正常提交和超时均按成功返回的请求统计 Token。请求数取 `by_status.completed`，输入、输出取 `completed_totals` 中的对应字段。超时未返回的请求不计入，也不估算。缺少整轮回执时保留 `unverified` 标记，已返回的计数照常报告。若完成请求缺少某项用量，该项保持缺失。
- verified 要求所有记录完整、输入输出可比且各可比计数差为零。mismatch 表示存在差异，partial 表示丢失、未完成或无法配对，unverified 表示缺少可比回执，unavailable 表示没有逐请求证据。timed 统计有原生起止的已完成请求，timing_sources 按来源分组，with_sampling 和 with_output_delta 分别统计完整外层采样区间和首段输出覆盖。核对通过只说明用量一致。正常结束和超时时都应检查 timed 是否等于 by_status.completed。
- text 与 arguments 只表示客户端观测到的首段文本或参数。即使有请求总时长和输出总数，也无法唯一分解排队、首 token 延迟及解码速度。模拟其他吞吐率必须注明协议假设，单独报告。默认计时、超时和评分不读取这些统计。

八题评测另有[采集配置](harnesses.md#八题评测的运行配置)。旧版 Claude Code 的七局缺失完整输出回执，公开结果在离线汇总时按上下文变化扣除工具返回量估算，保留 `output_estimated=1`。估算不写回原始逐请求日志。详见[计量说明](protocol.md#eight-scene-results)。

目标协议和复核命令见 [目标时钟](target_clock.md)。下一步是标定设备代价、测量采集开销，并在新观测下验证闭环执行。
