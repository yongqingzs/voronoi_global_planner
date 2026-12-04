# D1M-A 端侧全局规划器性能对比测试方案（Voronoi vs SmacStraight）

本文档定义在端侧设备 **D1M-A** 上对 `voronoi_global_planner::VoronoiPlanner` 与现有 `smac_straight_planner::SmacStraightPlanner` 进行性能、资源占用与路径质量对比的测试方案。

---

## 1. 测试目标与端侧基线

### 1.1 测试目标

1. 量化 `VoronoiPlanner` 在 D1M-A（ARM64 算力平台）上的**冷缓存首帧建场耗时**与**热缓存稳态规划耗时（P50 / P95 / Max）**，并与 `SmacStraightPlanner` 对比。
2. 评估不同地图尺度（约 6 万、111 万、587 万栅格）下的 **CPU 占用与内存峰值（RSS / VmHWM）**，确认满足端侧 `expected_planner_frequency: 2.0 Hz` 及内存预算。
3. 验证同等约束下的**路径质量、居中度、全轮廓安全性（独立 Shapely 碰撞复核）**及异常边界行为（起点占格、253 软代价脱困、超时回退等）。

### 1.2 端侧软硬件环境（实测基线）

| 项目 | 端侧 D1M-A 配置 |
| --- | --- |
| 主机 / 访问 | `cat@172.1.6.7` |
| 架构 / 算力 | `aarch64`（RK3588S），8 核 CPU |
| 内存 / Swap | 7.7 GiB RAM + 2.0 GiB Swap |
| ROS 2 / Nav2 | ROS 2 Jazzy |
| 工作空间 | `/home/cat/Workspace/algor_ws` |
| 地图目录 | `/home/cat/Workspace/Maps` |

### 1.3 公平对照与安全隔离原则

- **统一实车约束**：两组对比共用 D1M-A 实车 `global_costmap` 参数：
  - `footprint`: `[[0.475, 0.225], [0.475, -0.225], [-0.475, -0.225], [-0.475, 0.225]]`（0.95 × 0.45 m）
  - `footprint_padding`: `0.02` m
  - `resolution`: `0.1` m
  - `inflation_radius`: `0.6` m，`cost_scaling_factor`: `3.0`
  - `allow_unknown`: `true`，`tolerance`: `0.1` m，`max_planning_time`: `5.0` s
  - `straightening.min_clearance`: `0.0` m，`corner_radius`: `0.4` m
- **已知设计差异（需在报告中显式标注）**：
  - `peak_cost_tolerance`：Voronoi 默认 `30`（允许圆滑路径适度跨越中轴软代价脊），SmacStraight 实车配置为 `5`。
  - Voronoi 引导参数：`voronoi_weight=4.0`、`clearance_weight=2.0`、`preferred_clearance=0.8`、`influence_distance=2.0`、`turn_penalty=0.05`、`publish_voronoi=true`（需额外测关闭 `publish_voronoi=false` 对高频重规划的影响）。
- **离线隔离执行**：测试通过独立 `ROS_DOMAIN_ID`（如 `188`）拉起 `map_server + planner_server`，不干扰端侧正在运行的巡检/导航服务。

---

## 2. 端侧构建与准入检查

目前 D1M-A `/home/cat/Workspace/algor_ws/src/voronoi_global_planner` 已有源码，但 `install/` 中尚未构建该包。测试前需在 D1M-A 以 **Release 模式**编译并运行包内单测：

```bash
ssh cat@172.1.6.7
cd /home/cat/Workspace/algor_ws
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/voronoi_global_planner \
  --packages-select voronoi_global_planner \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 端侧准入单测
colcon test --base-paths src/voronoi_global_planner \
  --packages-select voronoi_global_planner --event-handlers console_direct+
colcon test-result --test-result-base build/voronoi_global_planner --verbose
```

确认对比工具依赖（`python3 -c "import numpy, PIL, yaml, shapely"`）在端侧可用。

---

## 3. 测试矩阵设计

### 3.1 维度 A：多尺度实景地图基准（冷缓存 vs 热缓存）

选取 D1M-A `/home/cat/Workspace/Maps` 中三种典型尺度的真实地图：

| 地图代号 | 场景类型 | 分辨率 | 像素尺寸 | 栅格规模 | 重点考察 |
| --- | --- | ---: | --- | ---: | --- |
| `VVY4GdI/map_000.yaml` | 室内小图 | 0.1 m | 302 × 197 | ~5.95 万 | 基准开销、快速重规划延迟 |
| `Va4EU8X/map_000.yaml` | 港口/中型多图 | 0.1 m | 920 × 1206 | ~111 万 | 中等规模建场耗时、窄通道与多弯 |
| `VcjL4X9/map_000.yaml`（或 `VY0XOAF`） | 室外大图 | 0.1 m | 2702 × 2174 | ~587 万 | **冷缓存 `O(N)` 距离场/中轴重建瓶颈与内存峰值** |

每张地图设计 3 类典型起终点对（短距离 <15 m、中距离 20–50 m、长距离跨区 >80 m）：
1. **冷缓存测试**：每次重启 `planner_server` 后首次调用 `ComputePathToPose`，记录第 1 次耗时（包含距离场与中轴构建）。
2. **热缓存测试**：保持 `planner_server` 与地图不变，连续发送 30 次 `ComputePathToPose` 请求（固定点复测 + 随机有效点对），统计 **Mean / P50 / P95 / Max** 耗时，验证二值障碍布局缓存命中后的稳态加速比。

### 3.2 维度 B：几何与边界工况对比

| 用例编号 | 工况描述 | 预期行为与对比点 |
| --- | --- | --- |
| `B1` | 窄通道 / 侧向入口 | 对比通道居中程度、转向事件数、最长直线段、独立 Shapely 净空下界 |
| `B2` | 开放大场景长距离多弯 | 对比路径总长增幅、直线化效果、`max_shortcut_time` 是否打满 |
| `B3` | 起点处于 253 软代价格 | 验证两个规划器是否均能向低代价邻格脱困 |
| `B4` | 起点处于 254 致命障碍 | 两者均应返回 `StartOccupied`（Nav2 `error_code=205`），无路径返回 |
| `B5` | 紧贴 `max_planning_time` 压力点 | 记录是否触发后处理回退（`fallback=true`）及总耗时是否可控 |

### 3.3 维度 C：端侧资源与并发开销测试

在 ~587 万栅格大图（`VcjL4X9`）下，以 2 Hz 频率连续触发 60 次规划（共 30 s），同步采集 `planner_server` 进程指标：
- **CPU 占用**：`pidstat -u -p <planner_pid> 1 30`（关注单核打满率与平均 CPU%）
- **内存峰值**：对比规划前、冷建场后、60 次连续规划后的 `/proc/<planner_pid>/status` 中 `VmRSS` 与 `VmHWM`
- **发布开关对照**：在 Voronoi 上分别测试 `publish_voronoi: true` 与 `false` 的 CPU/序列化耗时差异

### 3.4 维度 D：实车半闭环/低速验证（A–C 通过后）

在确认端侧规划耗时与内存满足要求后：
1. 切入 `voronoi_local.yaml`（基于 D1M-A 实车参数模板），先以低速或静态路径下发模式验证行为树切图与 `local_planner` 跟踪兼容性。
2. 对比直道/弯道实车摆头次数与重规划触发时的轨迹跳变幅度。

---

## 4. 量化指标与验收标准

### 4.1 采集指标清单

| 类别 | 指标 | 数据来源 |
| --- | --- | --- |
| 时延 | 冷缓存耗时、热缓存 Mean / P50 / P95 / Max (s) | `ComputePathToPose` `planning_time` + 端到端 wall-clock |
| 路径质量 | 路径长度 (m)、转向事件数、最长直线段 (m) | `compare_global_planners.py`（0.25 m 等弧长重采样） |
| 安全性 | Shapely 复核姿态数、是否通过、障碍净空保守下界 (m) | `verify_straight_path.py`（步长 0.025 m） |
| 稳定性 | 成功率、回退率 (`fallback=true`)、错误码一致性 | `planner_server` 日志与 `results.json` |
| 资源 | 进程 CPU%（平均/峰值）、`VmRSS` / `VmHWM` (MB) | `pidstat` / `/proc/<pid>/status` |

### 4.2 参考判据

- **安全性（硬门槛）**：所有成功路径 100% 通过 `verify_straight_path.py` 全轮廓碰撞复核；负例 `B4` 均正确报 `205`。
- **实时性（端侧可用门槛）**：
  - 中/小图热缓存 P95 耗时 ≤ 0.25 s；
  - 587 万栅格大图冷缓存建场耗时 < `max_planning_time`（建议 ≤ 2.0 s），热缓存 P95 ≤ 0.50 s；若大图热缓存或冷缓存偏高，需评估降分辨率/关闭 `publish_voronoi` 或调小 `max_shortcut_time`。
- **资源预算**：大图下 `planner_server` `VmHWM` 增量可控（不触发 Swap 抖动），2 Hz 重规划不导致其余导航/定位进程出现明显调度抢占。
- **路径收益**：Voronoi 在复杂多弯/窄通道场景下，障碍净空下界应优于或持平 SmacStraight，且路径长度增幅控制在可接受范围（建议 ≤ 10%，无无意义绕行）。

---

## 5. 可执行命令模板

### 5.1 单场景对比与独立碰撞复核（基于已有脚本）

在 D1M-A 上利用 `multi_map_nav_ros2/scripts/compare_global_planners.py` 进行离线隔离对比（以 `Va4EU8X` 为例，按实际坐标替换 `--start` / `--goal`）：

```bash
cd /home/cat/Workspace/algor_ws/src/multi_map_nav_ros2
source /opt/ros/jazzy/setup.bash
source /home/cat/Workspace/algor_ws/install/setup.bash

OUT_DIR=/home/cat/Workspace/algor_ws/tmp/d1m_a_bench_$(date +%Y%m%d_%H%M%S)

/usr/bin/python3 scripts/compare_global_planners.py \
  --map /home/cat/Workspace/Maps/Va4EU8X/map_000.yaml \
  --start 0.0,0.0,0.0 \
  --goal 20.0,10.0,0.0 \
  --planners smacstraight,voronoi \
  --costmap-resolution 0.1 \
  --footprint '[[0.475, 0.225], [0.475, -0.225], [-0.475, -0.225], [-0.475, 0.225]]' \
  --footprint-padding 0.02 \
  --inflation-radius 0.6 \
  --cost-scaling-factor 3.0 \
  --allow-unknown true \
  --domain-id 188 \
  --save-costmap \
  --output "${OUT_DIR}/va4eu8x_case1"

# 独立全轮廓碰撞复核
/usr/bin/python3 scripts/verify_straight_path.py "${OUT_DIR}/va4eu8x_case1" --planner voronoi
/usr/bin/python3 scripts/verify_straight_path.py "${OUT_DIR}/va4eu8x_case1" --planner smacstraight
```

> 注：若需严格对齐实车 `voronoi_local.yaml` 与 `straight_local.yaml` 中的所有插件细节参数，可通过 `--plugin-config` 传入包含 `SmacStraight` 与 `Voronoi` 两个 ID 的临时 YAML。

### 5.2 热缓存时延与资源监控

在独立 `ROS_DOMAIN_ID=188` 拉起 `map_server + planner_server` 后，可通过以下方式采集进程资源与连续调用耗时：

```bash
# 1. 查找隔离域下的 planner_server PID
PID=$(pgrep -n -f "planner_server.*188|__node:=planner_server")

# 2. 压测期间并行监控 CPU 与内存峰值
pidstat -u -r -p "$PID" 1 35 > "${OUT_DIR}/pidstat.log" &
grep -E 'VmRSS|VmHWM' /proc/"$PID"/status

# 3. 连续 30 次调用 ComputePathToPose（建议用 Python rclpy ActionClient 记录每次 planning_time 与 wall_time）
```

---

## 6. 结果归档模板

建议测试完成后在 `voronoi_global_planner/docs/` 下新增或追加实测记录（如 `docs/d1m_a_benchmark_202612xx.md`），汇总以下表格：

| 地图（栅格数） | 场景 | 规划器 | 冷缓存 (s) | 热缓存 P50 / P95 (s) | 长度 (m) | 转向数 | 净空下界 (m) | VmHWM (MB) | Shapely 复核 |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `VVY4GdI` (~6万) | ... | SmacStraight | | | | | | | |
| `VVY4GdI` (~6万) | ... | Voronoi | | | | | | | |
| `Va4EU8X` (~111万) | ... | SmacStraight | | | | | | | |
| `Va4EU8X` (~111万) | ... | Voronoi | | | | | | | |
| `VcjL4X9` (~587万) | ... | SmacStraight | | | | | | | |
| `VcjL4X9` (~587万) | ... | Voronoi | | | | | | | |
