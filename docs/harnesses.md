# Harness 接口

一条评测记录对应一个基础模型和一个 harness。每题都新建会话。环境决定可见信息、权限、计时和评分。各适配器用原生 CLI 交付相同的任务与两张原图，保留自身的上下文管理、工具调用和图像处理开销。

## 正式评测的 Harness 选择

从 2026-12-21 起，新增的 coding agent 评测按下表选择 Harness。

| 模型提供方 | Harness |
|---|---|
| OpenAI | Codex |
| Anthropic | Claude Code |
| Google | Antigravity |
| 其他提供方（包括 DeepSeek 和 Qwen） | OpenCode |

每条成绩保留实际使用的基础模型、Harness、版本和推理强度。历史记录沿用原组合。更换 Harness 后单列结果。下方适配器清单也包括用于开发验证和复现历史评测的 CLI。

## 一局的接口

1. AsPictured 使用 SimpleRUA 的注册表建立一个 `Harness` 实例，并记录 CLI 版本。SimpleRUA 在第 0 帧生成 `Opening`。其中包含任务说明、公开机器人规格、允许的工具名、带起始图路径的初始观测和目标图路径。适配器不需要访问仿真对象、物体真值或评分器。
2. 适配器实现 `prepare(opening) -> Launch`。用 `opening.prompt()` 获得统一提示，附件模式用 `opening.prompt(attachments=True)`。`opening.images` 的顺序是目标图、起始图，路径相对本局工作区。使用 `self.robot(opening)` 或 `self.mcp_config(opening)` 取得同一台机器人允许的 MCP 工具配置。
3. `Launch` 指定命令行参数、进程环境、图片交付方式和可选的标准输入文件。凭证只通过运行环境或已有登录交给 CLI。命令行和输入文件会留档，不放凭证。临时资源和会话清理由本局的 `self.stack` 管理。
4. SimpleRUA 启动进程并保存原始 JSONL。适配器的 `events(event)` 把每条原始记录转换为零到多条 `message` 或 `agent.error`。运动、时钟和评分事件由环境记录。退出告警默认按错误处理。确有已核验的 CLI 特例时可实现 `shutdown_warning(first, info, code)`。统一审计先核验终止帧、错误数和时序。
5. 在每局的启动记录中保存 `image_delivery`。同一组合在整个题单须使用同一交付方式。交付机制变化后用新的输出目录运行。

## 当前适配器

| CLI | 开局两图 | 适配器职责 |
|---|---|---|
| Codex | 附件 | 原生 `--image`，沿用 SimpleRUA 的 Codex 配置 |
| Claude Code | 附件 | 在同一会话的首条 `stream-json` 消息中放入两个 PNG 图片块 |
| OpenCode v2 | 附件 | 每局通过 `--standalone` 建立独立会话。按顺序传入两个 `--file`，关闭自动缩放，只开放机器人 MCP 工具 |
| DeepSeek Harness | 只读路径 | 保留 headless 入口，使用机器人图片工具 |
| Qwen Code | 只读路径 | 保留 headless 入口，使用机器人图片工具 |
| Antigravity 登录版 | 只读路径 | 允许 `read_file` 直接打开本局两张原始 PNG 及本会话生成的媒体 PNG。其他路径拒绝 |
| Antigravity API 版 | 只读路径 | 通过机器人图片工具和现有 API 转发器传递图片 |

不强制模型按特定顺序调用看图工具。八题评测的[相机与机械臂标定](calibration.md)由环境提供，所有适配器共用。

## 八题评测的运行配置

模型 ID 和 CLI 版本见[版本表](../README.md#harnesses)。安装脚本固定的 SimpleRUA `158c013` 提供通用会话与工具接口。以下是八题采集时额外采用的配置，复核用量时需区分。

- Claude Opus 5.6 和 Sonnet 5.6 两组开启 `--include-partial-messages`，按消息合并流式用量，在消息结束时记录累计值。同一消息的多次快照不能相加。
- Antigravity 以会话和步骤编号去重，读取已完成的 `agent_response` 用量。步骤回执只能证明响应完成，无法还原请求发出和首 token 的准确时刻。
- DeepSeek 使用 OpenCode 和单独配置的供应商转发服务，模型 ID 为 `deepseek/deepseek-flash`。该服务未随仓库发布。下方离线测试只验证接口，无法复现线上推理。

用量缺失和超时处理见[逐请求遥测](host_logging.md#逐请求遥测)。

## 接入新 CLI

在 `external/SimpleRUA/src/simple_rua/agents/` 中写一个 `Harness` 子类，实现 `name`、`prepare` 和 `events`。将它加入同目录 `__init__.py` 的 `HARNESSES`，SimpleRUA 和 AsPictured 就都能使用它。默认以注册名加 `--version` 查询版本，可覆盖 `version()`。

通用接口定义位于 [base.py](https://github.com/Junshan-Huang/SimpleRUA/blob/158c013da36b5c52d252c45380495f6b0e91d845/src/simple_rua/agents/base.py)

AsPictured 只在 [`src/as_pictured/agents/__init__.py`](../src/as_pictured/agents/__init__.py) 里配置本地 CLI 搜索路径、批跑默认模型和推理设置。没有默认配置的模型在批跑时显式指定。

最小可运行的路径输入示例见 [`tests/test_harnesses.py`](../tests/test_harnesses.py) 中的 `ExampleHarness`。它只用于测试。实际评测还要按原生 CLI 的能力绑定机器人 MCP、限制其他读写和命令执行，并验证不会读到私有轨迹。当前接口面向单进程、标准输出为 JSONL 的 CLI。其他通信协议可以在适配器侧做转换。

## 离线检查

安装脚本使用 SimpleRUA `158c013`。运行 [README 中的离线测试](../README.md#test-a-cli-without-a-live-model)可以验证 OpenCode 2.6.3 的独立会话、图像和机器人权限。`fixture/vision` 仅向回环地址请求预设动作，结果不计入模型榜单。当前 OpenCode 适配器不读取个人登录和供应商密钥。
