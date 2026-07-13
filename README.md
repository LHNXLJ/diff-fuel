# diff-fuel

FUEL 自主探索规划 + MINCO 轨迹后端（第一版）。

本项目在 [FUEL](https://github.com/HKUST-Aerial-Robotics/FUEL) 探索框架基础上，将位置轨迹后端从 B 样条替换为 [EGO-Planner-v2](https://github.com/ZJU-FAST-Lab/EGO-Planner-v2) 的 MINCO（Minimum Control）轨迹链，同时保留 FUEL 的 frontier 探索、A* 路径搜索与 truncated_path 构造逻辑。

> 详细迁移规则与阶段约束见仓库根目录 [`AGENTS.md`](AGENTS.md)。

---

## 仓库信息

| 项目 | 内容 |
|------|------|
| GitLab 项目 | `PNC / diff-fuel` |
| 网页地址 | http://192.168.100.168:1081/pnc/diff-fuel |
| HTTP 克隆 | `http://192.168.100.168:1081/pnc/diff-fuel.git` |
| SSH 克隆 | `ssh://git@192.168.100.168:1022/pnc/diff-fuel.git` |
| 默认开发分支 | **`develop`** |
| 当前版本 | **FUEL-MINCO v1** |
| 工作空间路径（开发机） | `/home/tesla/fuel_ws` |
| EGO 参考（只读，不纳入本仓库） | `/home/tesla/EGO-Planner-v2-main` |

---

## 分支说明

| 分支 | 说明 |
|------|------|
| `develop` | 日常开发主分支，包含 MINCO 迁移第一版及后续迭代 |
| `main` | 稳定/发布分支；通过 Merge Request 从 `develop` 合并 |
| `feature/minco_migration` | 历史功能分支，内容与 v1 提交同步，可保留作参考 |
| `master`（仅本地历史） | MINCO 迁移前的 FUEL 基线快照 |

---

## 版本说明（FUEL-MINCO v1）

### 已完成

- 迁移 `traj_opt`（`PolyTrajOptimizer`）、`traj_utils/PolyTraj.msg`、`dyn_a_star`、`plan_container.hpp`
- `FastPlannerManager::planExploreTrajMinco()`：truncated_path → innerPts → MINCO 优化 → fallback
- `FastExplorationFSM` 发布 `/planning/trajectory`（PolyTraj 消息）
- `traj_server` 订阅 PolyTraj，用 `minco_traj_->getPos/Vel/Acc` 执行
- MINCO 调试可视化：`/planning_vis/minco_debug`
- 执行轨迹增强：`/planning/travel_traj` 同时显示蓝色 SPHERE_LIST + LINE_STRIP
- 规划历史弱化：`minco_planned_history` 默认不发布（`manager/show_minco_planned_history=false`）
- 70% 提前 replan；`tailState` 使用沿 truncated_path 末段的非零 `tail_vel`

### 第一阶段暂未迁移

- EGO FSM / PlannerManager 整体
- EGO 地图前端
- 完整碰撞代价（`weight_obstacle` 当前为 0）
- 多机避碰、swarm bridge
- previous optimal trajectory 初始化分支
- global trajectory 复杂拼接逻辑

### FUEL 保留项

- exploration / frontier 规划
- next_pos / next_yaw 选择
- A* 路径搜索、`shortenPath()`、`truncated_path`
- 原 B 样条链路（作回滚参考，未删除）

---

## 环境要求

- Ubuntu 20.04（推荐）
- ROS1 Noetic
- Catkin 工作空间
- FUEL 原有依赖（PCL、Eigen3 等）

---

## 快速开始

### 1. 克隆仓库

```bash
git clone -b develop http://192.168.100.168:1081/pnc/diff-fuel.git fuel_ws
cd fuel_ws
```

### 2. 编译 MINCO 相关包

```bash
cd fuel_ws
catkin_make -DCMAKE_BUILD_TYPE=Release -j$(nproc) --pkg traj_opt plan_manage exploration_manager
source devel/setup.bash
```

若依赖有变更，可编译整个工作空间：

```bash
catkin_make -DCMAKE_BUILD_TYPE=Release -j$(nproc)
source devel/setup.bash
```

### 3. 运行（按现有 FUEL exploration launch）

```bash
# 示例：按你们当前使用的 exploration launch 启动
# roslaunch exploration_manager exploration.launch
```

启动后确认以下节点/话题正常：

- `exploration_node`（FSM + 规划）
- `traj_server`（轨迹执行）
- `/planning/trajectory`（PolyTraj）
- `/planning/travel_traj`（执行轨迹可视化）

---

## 架构与数据流

```
exploration (frontier / A*)
        │
        ▼
truncated_path ──► planExploreTrajMinco()
        │              │
        │              ├─► PolyTrajOptimizer (绿色 optimized)
        │              └─► MinJerkOpt fallback (橙色)
        ▼
FastExplorationFSM ──► /planning/trajectory (PolyTraj)
        │
        ▼
traj_server ──► pos_cmd (控制) + /planning/travel_traj (执行轨迹)
```

### 关键文件

| 模块 | 路径 |
|------|------|
| MINCO 规划 | `src/FUEL/fuel_planner/plan_manage/src/planner_manager.cpp` |
| 规划头文件 | `src/FUEL/fuel_planner/plan_manage/include/plan_manage/planner_manager.h` |
| FSM / PolyTraj 发布 | `src/FUEL/fuel_planner/exploration_manager/src/fast_exploration_fsm.cpp` |
| 轨迹执行 | `src/FUEL/fuel_planner/plan_manage/src/traj_server.cpp` |
| 优化器 | `src/FUEL/fuel_planner/traj_opt/src/poly_traj_optimizer.cpp` |
| 参数配置 | `src/FUEL/fuel_planner/exploration_manager/launch/algorithm.xml` |
| 迁移规则 | `AGENTS.md` |

---

## RViz 可视化说明

| Topic / Marker | 颜色 / 类型 | 含义 | 是否代表真实飞行 |
|----------------|-------------|------|------------------|
| `/planning/travel_traj` | 蓝色点 + 蓝线 | **真实执行轨迹**（`traj_cmd_` 累计 `pos_cmd`） | **是** |
| `minco_traj_optimized` | 绿色 LINE_STRIP | 当前 LBFGS 优化成功的 MINCO 轨迹 | 否（计划） |
| `minco_traj_fallback` | 橙红 LINE_STRIP | 优化失败后的 raw MinJerkOpt | 否（计划，但会执行） |
| `minco_truncated_path` | 浅蓝半透明 | A* 缩短后的输入折线 | 否 |
| `minco_inner_points` | 黄色球 | MINCO 内部约束点 | 否 |
| `minco_planned_history` | 灰紫半透明 | 历次规划 future 拼接（默认关闭） | **否** |
| `/planning_vis/trajectory` | 红色 B 样条 | 原版 B 样条显示（MINCO 模式下可能为旧数据） | 否 |
| `/planning_vis/topo_path` | 彩色细线 | 拓扑路径（exploration 模式通常不更新） | 否 |

**读图原则**：判断飞行效果优先看 `/planning/travel_traj`，不要把 `minco_planned_history` 当成执行轨迹。

---

## 关键参数（`algorithm.xml`）

| 参数 | 典型值 | 说明 |
|------|--------|------|
| `manager/polyTraj_piece_length` | `1.5` | MINCO 分段长度（米） |
| `optimization/weight_time` | `10.0` | 时间代价权重 |
| `optimization/weight_obstacle` | `0.0` | 障碍代价（第一阶段关闭） |
| `optimization/weight_feasibility` | `10000.0` | 速度/加速度/jerk 可行性惩罚 |
| `optimization/constraint_points_perPiece` | `5` | 每段约束点数 |
| `optimization/max_jer` | `4.0` | 最大 jerk |
| `manager/show_minco_planned_history` | `false`（代码默认） | 是否发布规划历史调试线 |

可在 launch 中覆盖：

```xml
<param name="manager/show_minco_planned_history" value="false" type="bool"/>
```

### MINCO replan 策略（代码内固定）

- `replan_ratio = 0.70`
- `min_execute_time = 0.6`（秒）
- 当 `t_cur >= max(0.6, 0.70 * duration)` 时触发 `PLAN_TRAJ`

---

## 调试

### 关键日志过滤

```bash
# 规划与优化
grep -E "FUEL_MINCO|FUEL_MINCO_OPT" <终端日志文件>

# 执行轨迹发布
grep "FUEL_MINCO_SERVER" <终端日志文件>
```

### 常见问题

| 现象 | 可能原因 | 处理 |
|------|----------|------|
| 橙色 `minco_traj_fallback` | LBFGS 失败或 init check ERR | 查 `[FUEL_MINCO_OPT]` 日志 |
| 轨迹看起来“不平滑” | 误看了规划 history 或 topo 残留线 | 只看 `/planning/travel_traj` |
| `git push` 报 `7897 拒绝连接` | 终端 HTTP 代理未启动 | `unset http_proxy https_proxy ALL_PROXY` 后重试 |
| 优化器 `weight_time=-1` | launch 缺参 | 检查 `algorithm.xml` MINCO 参数段 |

### 效果较好的参考标准

- 连续运行 5–10 分钟无撞墙、无卡死
- `optimized=true` 占大多数规划次数（>85%）
- 蓝色 `/planning/travel_traj` 连续延伸，replan 处仅小拐角
- 绿色 `minco_traj_optimized` 与当前飞行方向一致

---

## Git 协作与上传

### 日常开发流程

```bash
cd ~/fuel_ws
git checkout develop
git pull origin develop

# ... 修改代码、编译、测试 ...

git add <文件>
git commit -m "描述改动原因"
git push origin develop
```

### 推送到 GitLab 前（内网代理问题）

若报错 `Failed to connect to 127.0.0.1 port 7897`：

```bash
unset http_proxy https_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY all_proxy
git push origin develop
```

或单次绕过代理：

```bash
git -c http.proxy= -c https.proxy= push origin develop
```

### 认证（HTTP 推送）

推送时若提示 Username / Password：

- **Username**：GitLab 用户名
- **Password**：Personal Access Token（勾选 `write_repository`），不是网页登录密码

Token 创建：GitLab → 头像 → Edit profile → Access Tokens

### Merge Request（合并请求）

将 `develop` 合并进 `main` 的正式流程，用于代码审查与发布。日常开发在 `develop` 上进行；稳定版本再通过 MR 合并到 `main`。

---

## 已知限制（v1）

1. `weight_obstacle=0`，避障主要依赖几何 init check，未启用完整 EGO 障碍优化
2. 70% 提前 replan 导致每次规划的“完整 future”只有约 70% 被执行
3. B 样条链路保留但未删除；MINCO 模式下 `/planning_vis/trajectory` 可能显示过时数据
4. `topo_path` 在 exploration FSM 中未主动绘制，RViz 中可能是历史残留
5. `CATKIN_IGNORE` 等本地编译绕过文件不应提交到仓库

---

## 维护者

- Tesla (`2050664078@qq.com`)

---

## 参考

- FUEL: https://github.com/HKUST-Aerial-Robotics/FUEL
- EGO-Planner-v2: https://github.com/ZJU-FAST-Lab/EGO-Planner-v2
- 本仓库迁移规则: [`AGENTS.md`](AGENTS.md)
