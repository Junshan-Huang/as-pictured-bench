# OrganizeIt 资产对称性标注

## 操作

使用支持 WebGL 2 的桌面浏览器访问 http://127.0.0.1:8767 。若评测机在远端，先将 8767 端口转发到本地。服务只监听回环地址，三维模型、脚本和原始目标图均由本机提供。

- 左栏按资产 ID 去重，重复实例共用一条规则。点击右上方目标图可放大查看所有对应实例。
- 左图保持原始朝向，右图展示试转后的外观。两图为便于对照均按包围盒中心对齐。拖动改变两侧视角，滚轮缩放，按住空格让右图暂时回到原始朝向。
- 下方试转独立于标注。例如先沿笔身方向试转 45° 和 90°，再判断是否应允许沿该轴任意滚动。这里的 X、Y、Z 与评分器使用的物体局部稳定坐标系一致。
- 在右栏设置各轴的等价角度。180° 允许半圈，90° 同时允许 180°、270°。多条规则按旋转群闭包计算。两根不同轴都允许任意旋转时，所有朝向都等价，须额外确认。预览角误差由项目的 Symmetry 计算。
- **Enter** 确认并前进，**S** 保存到稍后列表。左右方向键切换。编辑后必须点击确认或稍后再看才会保存。刷新后从未处理的资产继续。已确认项仍可修改。
- 进度保存在运行目录的 annotations.json，页面可随时下载已保存的进度。服务重启使用原目录即可恢复。全部确认后方可导出 orientations.toml。

## 准备与启动

从已安装项目、具备 OrganizeIt 数据集的仓库根目录执行。已有标注目录直接启动服务即可。

```bash
d=output/$(date +%y%m%d-%H%M%S)-symmetry-review
mkdir -p "$d"
npm install --prefix "$d" --ignore-scripts --no-fund --no-audit three@0.180.0
uv pip install --target "$d/vendor" --no-deps trimesh==4.7.4 PyYAML==6.0.3
PYTHONPATH="$PWD/$d/vendor" .venv/bin/python scripts/symmetry/prepare.py "$d/public"
.venv/bin/python scripts/symmetry/server.py "$d" --port 8767
```

## 离线重算

导出文件中的 `[orientation_overrides]` 是每件资产的完整规则，已纳入数据集内置的自由偏航。空列表表示所有非零旋转都计入角误差，可取消内置自由偏航。直接合并进增量配置 `[symmetries]` 会丢失这一语义。

以下示例从运行中的服务下载已完成的标注。`ARCHIVE` 指向私有批次目录，目录下要有 `combined.csv`（含 host、model、run、task、frames、task_s 列），以及 `host/model/run/` 下的 `entry.json` 与 `trace/trajectory.parquet`。每个模型需覆盖完整题单。公开的成绩 CSV 不包含原始轨迹。

```bash
set -e
out=output/$(date +%y%m%d-%H%M%S)-symmetry-rescore
mkdir "$out"
curl -fsS http://127.0.0.1:8767/orientations.toml -o "$out/orientations.toml"
.venv/bin/python scripts/symmetry/rescore.py "$out/orientations.toml" \
  "${ARCHIVE:?Set ARCHIVE to the batch directory}" --out "$out/results"
```

脚本检查资产覆盖、每个模型的场景集合、帧序号及结束时间，使用记录的逐帧位姿和任务时间重算 Final Match、Efficiency Score 和 APS。结果目录包含规则快照、分场景 scenes.csv 和模型均分 ranking.csv。原始轨迹、正式配置和已有榜单均保持不变。
