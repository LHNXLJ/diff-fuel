# FUEL MINCO Migration Rules

## 用户背景

用户刚开始学习大型C++和ROS1工程。
所有解释必须使用中文。
不要假设用户已经理解ROS跨包依赖、CMake、消息生成、MINCO、PolyTrajOptimizer或traj_server。

## 当前目标

当前目标是将FUEL中的B样条位置轨迹后端替换为EGO-Planner-v2中的MINCO轨迹链。

FUEL保留：
- exploration/frontier规划
- next_pos和next_yaw选择
- A*路径搜索
- shortenPath()
- truncated_path

EGO迁移：
- PolyTrajOptimizer
- MinJerkOpt
- poly_traj::Trajectory
- traj_utils/PolyTraj.msg
- EGO版traj_server
- calculate_yaw逻辑

第一阶段暂不迁移：
- EGO FSM整体
- EGO PlannerManager整体
- EGO地图前端
- EGO碰撞代价
- 多机避碰代价
- swarm bridge
- previous optimal trajectory初始化分支
- global trajectory复杂拼接逻辑

## Mentor确认的truncated_path采样规则

FUEL中的truncated_path用于构造MINCO输入：

- truncated_path = P0, P1, ..., PN；
- P0是起点，PN是终点；
- 计算truncated_path折线总长度path_len；
- piece_nums = ceil(path_len / pp_.polyTraj_piece_length)；
- piece_nums至少为2；
- l = path_len / piece_nums；
- 从P0开始沿truncated_path累计相邻点欧氏距离；
- 当累计距离第一次大于等于l时，选择当前已有路径点作为第1个innerPt；
- 当累计距离第一次大于等于2l时，选择当前已有路径点作为第2个innerPt；
- 依次类推，直到选择piece_nums - 1个innerPts；
- 不进行严格等弧长插值，优先使用truncated_path中已有A*路径点；
- headState = [start_pos, start_vel, start_acc]；
- tailState = [target_pos, zero_vel, zero_acc]；
- piece_dur_vec按总时间平均分配；
- 调用PolyTrajOptimizer生成MINCO轨迹。

## 操作限制

除非用户明确要求，否则：
- 不修改/home/tesla/EGO-Planner-v2-main；
- EGO目录只能作为只读参考；
- 只允许修改/home/tesla/fuel_ws；
- 每次修改前必须先给出修改计划；
- 每次修改后必须展示diff；
- 不允许大规模重构；
- 不允许删除FUEL原B样条代码，除非用户明确确认；
- 第一阶段优先新增MINCO链路，保留B样条作为回滚参考。

## 讲解要求

每次修改或讲解必须说明：
1. 修改哪个文件；
2. 为什么改；
3. 和原B样条链路的对应关系；
4. 编译可能受影响的CMake/package.xml；
5. 如何验证；
6. 如何回滚。

无法从源码确认时，必须写“尚未确认”。