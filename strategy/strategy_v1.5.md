### 1.1 核心设计理念

- **实时感知与决策**：每帧持续接收比赛信息，计算策略后下达指令给机器人
  - **角色动态分配**：基于球位置、球员位置等因素动态分配Chaser、Supporter、Goalkeeper角色
    - **攻守平衡**：场上只有一名主动进攻球员(Chaser)，其余球员负责接应和防守
      - **分层移动控制**：路径绕行 + 行走控制 + 转向避让三层避障策略### 1.2 代码目录结构
```
src/
├── main.py                          # 进程入口 + Agent 生命周期
├── runtime.py                       # 控制循环装配层 (SoccerTeamRuntime)
│
├── behavior_tree/                   # 行为树框架
│   ├── blackboard.py                # 黑板 Key 定义 + BlackboardClient 包装
│   ├── tree.py                      # TeamStrategyTree 顶层装配
│   ├── ready_subtree.py             # READY 阶段子树
│   ├── safety_subtree.py            # SafetyGuards + SafetyOverrides
│   ├── play_subtree.py              # PLAY 子树 + 角色分支创建
│   └── nodes/
│       ├── data.py                  # 数据层叶节点
│       ├── conditions.py            # 条件叶节点
│       └── actions.py               # 动作叶节点
│
├── play/                            # PLAY 阶段策略
│   ├── playbook.py                  # Playbook 基类 + DefaultPlaybook + RoleAssignment
│   ├── role.py                      # RoleStrategy 基类 + IsRole + RoleRegistry
│   ├── default_roles.py             # Chaser/Supporter/Goalkeeper 默认角色
│   ├── nodes.py                     # AssignRoles/KickAction/MoveToTarget
│   └── registry.py                  # PlaybookRegistry
│
├── soccer_framework/                # 环境适配层
│   ├── types.py                     # 核心数据类型
│   ├── config.py                    # SoccerConfig + SoccerStrategyTuning
│   ├── game_state.py                # GameController JSON 解析
│   ├── game_controller.py           # ROS GameController topic 适配器
│   ├── ros_truth.py                 # RosTruthProvider (ROS 真值订阅)
│   ├── robot.py                     # RobotClient + TeamRobotManager
│   └── telemetry.py                 # 结构化日志
│
└── tactics/                         # 战术工具库
    ├── geometry.py                  # 坐标变换
    ├── motion.py                    # MotionController (避障+行走+踢球)
    ├── navigation.py                # Obstacle/ObstacleCollector
    ├── kick_hysteresis.py           # KickHysteresis 迟滞模型
    ├── ready_stance.py              # READY 阶段站位计算
    └── targeting/
        ├── predicates.py            # 场地谓词 + ball_claim_score 抢球评分
        ├── attack.py                # 踢球决策链 (传球/射门/带球/清球)
        ├── support.py               # 支援站位 + 队友间距推开
        ├── recovery.py              # 边线/底线恢复目标
        └── restart.py               # 对方重启避让目标```
## 二、完整开发流程
**重要修正：**日志文件实际存储在`/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/`目录下，而不是`/tmp/booster_agent/soccer_logs/`。
1**代码修改**
在本地 IDE 中修改策略代码，文件路径：`C:\Users\junsheng\BoosterStudioProjects\MyAgent\src\`↓ 自动同步2**代码同步到 agent-dev**
Booster Studio 自动将代码同步到 agent-dev 容器，容器内路径：`/workspace/src/1c17ac4d21b1c138055c210dc3d5d377/src/`↓ 编译构建3**编译构建生成 .agent 文件**
agent-dev 容器将 Python 代码打包成 .agent 文件：`com.example.myagent-1.1.0.agent`↓ 文件上传4**.agent 文件上传到 niwdx-k1**
打包后的 .agent 文件被上传到 niwdx-k1 容器的`/opt/booster/booster_agent_data/data/agents/extract/`目录↓ 启动运行5**启动仿真**
在 Booster Studio 中点击"运行"或"调试"按钮，niwdx-k1 容器通过`pyagent_x86_64`进程加载并执行 .agent 文件↓ 日志输出6**日志输出**
策略运行日志输出到**niwdx-k1 容器**的：`/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/{run_id}/`↓ 查看画面7**查看仿真画面**
通过浏览器访问：`http://localhost:32788`或 Booster Studio 内置浏览器↓ 收集日志8**收集日志**
使用`docker cp`从 niwdx-k1 容器将日志复制到本地：`C:\Users\junsheng\BoosterAgent\soccer_logs\`↓ 分析优化9**策略分析与优化**
分析日志数据，提供优化建议，修改策略代码↓ 循环迭代10**重新测试**
回到步骤1，继续优化迭代### 2.1 容器职责分工
agent-dev 容器（编译构建）
      - **代码同步**：接收从本地同步过来的 Python 源码
        - **编译构建**：将 Python 代码打包成 .agent 文件
          - **构建缓存**：`/tmp/booster_agent_build_cache/`目录存储构建产物
            - **注意**：策略代码不在此容器中运行！niwdx-k1 容器（仿真运行）
            - **仿真环境**：运行虚拟机器人物理仿真
              - **加载运行**：加载 .agent 文件并执行策略代码
                - **进程管理**：通过 ROS2 启动`pyagent_x86_64`进程运行策略
                  - **日志输出**：策略日志输出到此容器的`/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/`### 2.2 关键文件位置
``````****````| 文件 | 容器 | 路径 | 说明 || --- | --- | --- | --- || 策略源码 | agent-dev | /workspace/src/1c17ac4d21b1c138055c210dc3d5d377/src/ | 同步后的 Python 源码 || .agent 文件 | niwdx-k1 | /opt/booster/booster_agent_data/data/agents/extract/com.example.myagent/ | 打包后的策略代码 || 策略进程 | niwdx-k1 | pyagent_x86_64 | 加载和执行 .agent 文件的进程 || 策略日志（实际路径） | niwdx-k1 | /run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/{run_id}/ | 结构化日志输出目录 || ROS2日志 | niwdx-k1 | /tmp/booster_agent/com.boosterobotics.default/ros_logs/ | 系统日志 |### 2.3 Docker容器端口映射
| 容器名称 | 容器端口 | 宿主机端口 | 用途 || --- | --- | --- | --- || niwdx-k1 | 22 | 32784 | SSH连接 || niwdx-k1 | 3838 | 32770 | UDP通信 || niwdx-k1 | 6868 | 32785 | 相机流 || niwdx-k1 | 8765 | 32786 | 相机WebSocket || niwdx-k1 | 8788 | 32787 | 服务通信 || niwdx-k1 | 9876 | 32788 | WebSocket相机流（推荐） || niwdx-k1 | 16888 | 32789 | 仿真服务 || niwdx-k1 | 38383 | 32790 | 扩展服务 || niwdx-k1 | 51111 | 32791 | 控制接口 |### 2.4 浏览器查看仿真画面
**推荐方式：**在 Booster Studio 中点击"查看仿真"或"可视化"按钮，内置浏览器会自动显示仿真画面。
**手动访问方式：**

                  - **相机流页面**：`http://localhost:32788`
                    - **WebSocket相机**：`ws://localhost:32786`
                      - **WebSocket发布流**：`ws://localhost:32788/publish`### 2.5 日志收集方法
**重要：**日志在**niwdx-k1**容器中，实际路径是`/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/`，不是`/tmp/booster_agent/soccer_logs/`！
#### 方法一：使用 docker cp 命令（推荐）
```docker cp niwdx-k1:/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/ c:\Users\junsheng\BoosterAgent\soccer_logs\```
#### 方法二：查看日志目录内容
```docker exec -i niwdx-k1 bash -c "ls -la /run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/"```
#### 方法三：查看实时日志
```docker exec -i niwdx-k1 bash -c "tail -f /run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/*/*.pretty.log"```
## 三、角色分配机制
### 3.1 预设角色定义
****************| 角色 | 职责 | 场上行为 | 子树结构 || --- | --- | --- | --- || chaser | 追球、控球、射门 | 始终朝向球移动，进入踢球范围后射门 | Selector → KickBranch | MoveToTarget || supporter | 支援、接应、传球 | 站在球的侧后方，准备接应 | MoveToTarget || goalkeeper | 防守球门、禁区解围 | 站在门前，球进禁区时出击 | Selector → KickBranch | MoveToTarget || none | 静止（扩展） | 兜底 | WaitForBall |### 3.2 角色分配逻辑
```
def assign_roles(self, context: PlayContext) -> RoleAssignment:
    chaser_id = self.select_chaser(context)        # 选择追球者
    goalkeeper_id = self._configured_goalkeeper()   # 获取配置的守门员
    
    mapping = {}
    for player_id in self.kit.config.player_ids:
        if player_id == goalkeeper_id:
            mapping[player_id] = ROLE_GOALKEEPER
        elif player_id == chaser_id:
            mapping[player_id] = ROLE_CHASER
        else:
            mapping[player_id] = ROLE_SUPPORTER
    
    return RoleAssignment(mapping)```
### 3.3 ReadySlot 初始站位
| ReadySlot | 球员ID | 职责 | 追球优先级 || --- | --- | --- | --- || CENTER | 1 | 主攻手 | 最高优先（偏置-0.20） || SIDE | 2 | 边路辅助 | 次优先（偏置-0.10），只传球不射门 || KEEPER | 3 | 门将 | 球在危险区时最高优先（偏置-0.75），否则最低优先（偏置+14.0） |## 四、Chaser选择算法
追球者选择由`DefaultPlaybook.select_chaser()`实现，每帧执行一次。采用**三层筛选**过程：
### 4.1 第一层：资格筛选
筛选掉完全不适合成为Chaser的机器人：

                      - **KEEPER**：只有球进入己方禁区危险区时才可以追球
                        - **SIDE**：只有`side_should_challenge()`返回True时才可以追球
                          - **CENTER**：始终有资格追球### 4.2 第二层：代价评分
对有资格的球员计算抢球评分，分值越低越适合成为Chaser：
**评分 = 距离 + 槽位偏置**
| ReadySlot | 条件 | 公式 | 偏置 || --- | --- | --- | --- || CENTER | 无 | distance - 0.20 | -0.20（最优先） || SIDE | 无 | distance - 0.10 | -0.10（次优先） || KEEPER | 球在危险区 | distance - 0.75 | -0.75（最高优先） || KEEPER | 球不在危险区 | distance + 14.0 | +14.0（最低优先） |### 4.3 第三层：平局仲裁
当最低得分差距 < 0.15m 时，取 player_id 最小的，避免频繁切换追球者导致行为不稳定。
## 五、行为树设计
### 5.1 行为树节点状态

                          - `SUCCESS`：执行成功
                            - `FAILURE`：执行失败
                              - `RUNNING`：正在执行### 5.2 复合节点类型
| 节点类型 | 执行逻辑 | 适用场景 || --- | --- | --- || Sequence | 按顺序执行子节点，遇 FAILURE/RUNNING 终止，全部 SUCCESS 才返回成功 | 必须一步一步完成的任务流程 || Selector | 按顺序尝试子节点，遇到第一个 SUCCESS/RUNNING 即返回 | 选择第一个可行的行为 || Parallel | 同时执行多个子节点 | 并行任务 |### 5.3 顶层行为树结构
```
TeamStrategyTree
├── DataLayer (Sequence)
│   ├── UpdateClock
│   ├── UpdateWorld
│   ├── UpdateBall
│   ├── UpdateGameController
│   └── UpdateRobotStates
│
├── MatchControl (Selector)
│   ├── INITIAL -> StopAll
│   ├── READY -> ReadySubtree
│   ├── SET -> StopAll
│   ├── PLAYING -> PlaySubtree
│   └── FINISHED -> StopAll
│
├── SafetyGuards (Parallel)
│   └── 安全检查节点
│
└── CommitTeamCommands```
## 六、移动控制策略
移动行为逻辑建立在**反应式控制**基础上，分为三层策略：
### 6.1 第一层：路径绕行
从当前位置画直线到目标，若中途有障碍落在路径走廊里，在障碍侧面生成绕行via点：
```
战术目标点（场系坐标）
    │
    ▼
第一层：路径绕行（_avoidance_target）
    沿直线检测障碍物，有障碍 → 算绕行 via 点
    修改目标点，不修改控制指令```
### 6.2 第二层：行走控制
基于 Unicycle 模型，从目标点计算 vx + vyaw：

                              - **停止模式**：距离目标过近
                                - **纯转向模式**：朝向与目标方向偏差较大
                                  - **前进+跟随转向模式**：正常移动### 6.3 第三层：转向避让
检测近邻，叠加 vyaw 偏置"偏开"，不修改目标点和 vx：
```
第三层：转向避让（_apply_yaw_avoidance）
    检测近邻，叠加 vyaw 偏置"偏开"
    不修改目标点，不修改 vx
    │
    ▼
MoveIntent(vx, vy=0, vyaw)```
## 七、踢球决策链
当Chaser进入踢球范围时，执行以下决策链：
```
踢球决策链（attack.py）
1. 传球检测 -> 寻找最佳传球目标
   - 传球评分 = 通路评分 × 0.55 + 推进评分 × 0.30 + 中路偏好 × 0.15
   - 评分 >= pass_min_score(0.52) 且向前推进 >= pass_min_forward_m(0.35m) 则传球

2. 射门检测 -> 寻找最佳射门角度
   - 判断是否在射门范围内
   - 判断射门角度是否有效

3. 带球检测 -> 向前推进
   - dribble_advance_m(1.15m) 向前推进
   - dribble_center_pull(0.65) 向中线方向拉力

4. 清球检测 -> 球出界恢复```
## 八、参数配置
### 8.1 速度上限
| 参数 | 默认值 | 范围 | 说明 || --- | --- | --- | --- || max_linear_speed | 0.8 | 0.6~1.2 | 线速度上限（m/s） || max_angular_speed | 1.0 | 0.6~1.5 | 角速度上限（rad/s） |### 8.2 踢球迟滞
| 参数 | 默认值 | 范围 | 说明 || --- | --- | --- | --- || soccer_kick_enter_distance | 2.5 | 2.0~3.0 | 距球小于此值进入踢球模式（m） || soccer_kick_exit_distance | 3.0 | 2.5~3.5 | 距球大于此值退出踢球模式（m） || soccer_kick_power | 1.5 | 0.8~2.5 | 踢球力度 || soccer_kick_exit_delay_sec | 1.5 | 0.5~3.0 | 退出条件满足后延迟时间（秒） |### 8.3 传球参数
| 参数 | 默认值 | 范围 | 说明 || --- | --- | --- | --- || pass_enabled | True | True/False | 传球总开关 || pass_min_score | 0.52 | 0.40~0.70 | 传球候选最低评分 || pass_min_forward_m | 0.35 | 0.0~1.0 | 传球至少向前推进距离（m） || pass_lane_clearance | 0.75 | 0.50~1.20 | 传球路线两侧净空（m） |### 8.4 接应站位
| 参数 | 默认值 | 范围 | 说明 || --- | --- | --- | --- || support_depth_m | 1.05 | 0.50~2.00 | 接应者相对持球者的纵深（m） || support_lateral_m | 1.25 | 0.50~2.50 | 接应者横向拉开距离（m） || support_min_spacing_m | 1.15 | 0.80~1.80 | 队友间最小间距（m） |### 8.5 避障参数
| 参数 | 默认值 | 范围 | 说明 || --- | --- | --- | --- || opponent_obstacle_radius | 0.55 | 0.40~0.70 | 对手障碍半径（m） || teammate_obstacle_radius | 0.48 | 0.35~0.60 | 队友障碍半径（m） || obstacle_safety_margin | 0.22 | 0.10~0.35 | 安全余量（m） || yaw_avoid_min_distance_m | 0.78 | 0.50~1.20 | 转向避让最小距离（m） |## 九、日志系统与本地存储方案
### 9.1 日志位置
**重要：**策略代码在**niwdx-k1**容器中运行，因此日志也在这个容器中！实际路径是`/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/`。
### 9.2 日志目录结构
```
/run/3v3_runner/
├── team_1/
│   └── data/
│       └── tmp/
│           └── booster_agent/
│               └── soccer_logs/
│                   └── {run_id}/
│                       ├── soccersim.team1.jsonl     # 结构化日志（JSONL格式）
│                       └── soccersim.team1.pretty.log # 美化日志（人类可读）
└── team_2/
    └── data/
        └── tmp/
            └── booster_agent/
                └── soccer_logs/
                    └── {run_id}/
                        ├── soccersim.team2.jsonl
                        └── soccersim.team2.pretty.log```
### 9.3 环境变量配置
| 环境变量 | 说明 | 默认值 || --- | --- | --- || SOCCER_LOG | 日志模式：jsonl/on/true/1 或 off/none/false/0 | jsonl || SOCCER_LOG_DIR | 日志目录路径 | /tmp/booster_agent/soccer_logs（实际被容器映射覆盖） || SOCCER_LOG_FILE | 指定日志文件路径（覆盖SOCCER_LOG_DIR） | 无 || SOCCER_PRETTY_LOG | 是否生成美化日志 | on || SOCCER_RUN_ID | 运行ID（用于关联多通道日志） | 自动生成 |### 9.4 日志文件格式

                                  - **JSONL 格式**：`{run_id}/soccersim.teamX.jsonl`，适合程序解析
                                    - **Pretty 格式**：`{run_id}/soccersim.teamX.pretty.log`，适合人工查看### 9.5 日志内容示例
**control_summary 事件（每帧输出）：**
```
{
  "event": "control_summary",
  "message": "Soccer control state=PLAYING p1:center kick, p2:supporter hold, p3:goalkeeper guard",
  "state": "PLAYING",
  "ball": {"x": 6.61, "y": -1.503, "age_sec": 0.007, "confidence": 1.0},
  "players": [
    {"player_id": 1, "ready_slot": "center", "pose": {"x": 5.713, "y": -3.599, "theta": 1.151},
     "command": {"reason": "center kick", "intent": "kick", "kick_direction": 0.166}},
    {"player_id": 2, "ready_slot": "side", "pose": {"x": -0.251, "y": -3.215, "theta": 1.136},
     "command": {"reason": "supporter hold", "intent": "move", "vx": 0.8}},
    {"player_id": 3, "ready_slot": "keeper", "pose": {"x": -5.285, "y": -1.332, "theta": 1.696},
     "command": {"reason": "goalkeeper guard", "intent": "move", "vx": 0.703}}
  ]
}```
## 十、策略优化建议
### 10.1 进攻优化

                                    - **增大传球阈值**：降低`pass_min_score`鼓励更多传球配合
                                      - **增加带球推进**：增大`dribble_advance_m`让带球更进取
                                        - **调整支援站位**：减小`support_depth_m`让接应者更靠近球### 10.2 防守优化

                                        - **收紧避障半径**：减小`opponent_obstacle_radius`更敢贴身防守
                                          - **调整门将出击**：修改`goalkeeper_challenge_margin_m`调整出击时机### 10.3 稳定性优化

                                          - **减小速度上限**：降低`max_linear_speed`减少急停超调
                                            - **增大踢球退出延迟**：增大`soccer_kick_exit_delay_sec`避免频繁切换## 十一、策略优化计划书
### 11.1 优化目标
通过持续改进策略代码，实现以下目标：

                                            - **提高进球效率**：增加进攻威胁，提升射门成功率
                                              - **加强防守稳定性**：减少失球，提高禁区保护能力
                                                - **提升团队协作**：优化传球配合，实现多点进攻
                                                  - **增强环境适应性**：应对不同对手策略，提高比赛胜率### 11.2 优化阶段规划
********************| 阶段 | 时间 | 重点任务 | 预期成果 || --- | --- | --- | --- || 第一阶段 | 第1-2周 | 基础测试与数据收集 | 建立日志分析体系，获取比赛数据 || 第二阶段 | 第3-4周 | 角色分配优化 | 改进Chaser选择算法，提升抢球效率 || 第三阶段 | 第5-6周 | 进攻战术优化 | 优化传球和射门决策，增加进攻手段 || 第四阶段 | 第7-8周 | 防守战术优化 | 改进门将策略，加强禁区保护 || 第五阶段 | 第9-10周 | 综合优化与测试 | 整合优化，提高整体胜率 |### 11.3 详细修改计划
#### 11.3.1 角色分配优化
**修改文件：**`src/play/playbook.py`

                                                  - **优化Chaser选择算法**：
                                                  - 引入速度因素：考虑球员当前速度，正在朝向球移动的球员优先
                                                    - 加入位置评估：考虑球员与球的连线方向，避免选到背向球的球员
                                                      - 动态调整ReadySlot偏置：根据场上局势实时调整各角色优先级
                                                        - **改进Supporter分配逻辑**：
                                                        - 根据Chaser位置动态分配支援位置
                                                          - 考虑防守需求，确保至少一名Supporter留在后方#### 11.3.2 进攻战术优化
**修改文件：**`src/tactics/targeting/attack.py`

                                                          - **传球优化**：
                                                          - 增加传球目标预测：考虑队友移动趋势
                                                            - 优化传球路线选择：避开对手拦截区域
                                                              - 提高长传能力：增加传球距离范围
                                                                - **射门优化**：
                                                                - 改进射门角度计算：考虑球门宽度和守门员位置
                                                                  - 增加头球射门：利用身高优势
                                                                    - 优化射门时机：选择最佳射门时刻
                                                                      - **带球优化**：
                                                                      - 增加盘带技巧：绕过防守球员
                                                                        - 优化带球路线：朝向球门方向推进#### 11.3.3 防守战术优化
**修改文件：**`src/play/default_roles.py`

                                                                        - **门将策略优化**：
                                                                        - 动态出击时机：根据球位置和速度决定是否出击
                                                                          - 站位优化：根据场上局势调整守门位置
                                                                            - 增加扑救动作：针对不同射门类型
                                                                              - **后卫防守优化**：
                                                                              - 人盯人防守：根据对手位置分配防守任务
                                                                                - 区域防守：覆盖关键防守区域
                                                                                  - 协防配合：队友间互相支援#### 11.3.4 移动控制优化
**修改文件：**`src/tactics/motion.py`

                                                                                  - **路径规划优化**：
                                                                                  - 引入A*算法：实现更智能的避障路径
                                                                                    - 动态路径更新：实时调整路线
                                                                                      - **速度控制优化**：
                                                                                      - 自适应速度：根据距离和目标调整速度
                                                                                        - 急停优化：减少超调### 11.4 比赛信息获取与分析
#### 11.4.1 数据采集点
通过结构化日志系统采集以下关键信息：
********************| 数据类型 | 关键字段 | 用途 || --- | --- | --- || 球信息 | 位置、速度、方向 | 分析控球率、传球成功率 || 球员信息 | 位置、速度、角色、动作 | 分析角色分配效果、移动效率 || 比赛状态 | 比分、时间、阶段 | 分析比赛走势、关键时刻表现 || 战术决策 | 传球目标、射门角度、带球路线 | 分析决策质量、优化策略 || 执行结果 | 踢球成功/失败、进球、失球 | 评估策略有效性 |#### 11.4.2 数据存储位置
日志文件存储在**niwdx-k1**容器中：

                                                                                        - **策略日志（实际路径）**：`/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/{run_id}/`
                                                                                          - **ROS2系统日志**：`/tmp/booster_agent/com.boosterobotics.default/ros_logs/`#### 11.4.3 数据格式
日志采用JSONL格式，每条记录包含：
```
{
  "ts_unix_ns": 1625097600000000000,      // 时间戳(纳秒)
  "monotonic_sec": 123.456,                // 单调时间(秒)
  "run_id": "abc123",                      // 运行ID
  "source": "soccersim",                   // 数据源
  "level": "INFO",                         // 日志级别
  "event": "ball_update",                  // 事件名称
  "message": "球位置更新",                  // 消息
  "field_ball_x": 1.5,                     // 球X坐标
  "field_ball_y": 0.0,                     // 球Y坐标
  "field_ball_vx": 0.5,                    // 球X速度
  "field_ball_vy": 0.3                     // 球Y速度
}```
#### 11.4.4 数据反馈流程
```
比赛运行 → 日志生成(niwdx-k1) → docker cp复制 → 策略分析 → 参数调整 → 代码修改 → 重新测试
    │               │                 │            │            │            │            │
    ▼               ▼                 ▼            ▼            ▼            ▼            ▼
  仿真环境      容器内日志        本地文件      效果评估    优化决策    代码更新    验证效果```
### 11.5 需要用户提供的信息
为了进行策略优化，需要用户运行比赛后提供以下数据：

                                                                                          - **完整日志文件**：从 niwdx-k1 容器复制的`.jsonl`和`.pretty.log`文件
                                                                                            - **比赛录像/截图**：关键比赛时刻的画面
                                                                                              - **比赛结果**：比分、控球率、射门次数等统计数据
                                                                                                - **观察报告**：用户观察到的问题和改进建议### 11.6 优化评估指标
****************| 评估维度 | 指标 | 目标值 || --- | --- | --- || 进攻效率 | 进球数/比赛 | ≥ 2球 ||  | 射门成功率 | ≥ 20% ||  | 传球成功率 | ≥ 70% || 防守能力 | 失球数/比赛 | ≤ 1球 ||  | 禁区保护率 | ≥ 80% || 团队协作 | 平均传球次数/进攻 | ≥ 3次 ||  | 角色切换次数/比赛 | ≤ 10次 || 移动效率 | 到达目标时间 | ≤ 3秒 ||  | 避障成功率 | ≥ 95% |### 11.7 风险与应对
****************| 风险 | 影响 | 应对措施 || --- | --- | --- || 策略过拟合 | 对特定对手有效，泛化能力差 | 测试多种对手策略，保持策略通用性 || 参数调优困难 | 参数众多，难以找到最优组合 | 采用实验设计方法，逐步优化 || 行为不稳定 | 机器人频繁切换动作，表现失常 | 增加迟滞机制，减少状态切换 || 计算开销过大 | 决策延迟影响实时性 | 优化算法复杂度，使用高效数据结构 |## 十二、版本历史
****``| 版本 | 日期 | 变更内容 || --- | --- | --- || v1.0 | 2026-07-12 | 初始版本，包含完整策略文档和本地日志方案 || v1.1 | 2026-07-12 | 整合策略优化计划书，增加优化阶段规划和数据反馈流程 || v1.2 | 2026-07-12 | 日志路径改回默认地址，本地存储方案作为备选 || v1.3 | 2026-07-12 | 整合完整开发流程，增加Docker容器端口映射、浏览器查看仿真画面方式、日志收集方法 || v1.4 | 2026-07-12 | 修正运行流程：明确agent-dev负责编译构建，niwdx-k1负责运行和日志输出；修复日志目录自动创建问题 || v1.5 | 2026-07-12 | 修正日志路径：确认日志实际存储在/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/目录下；添加日志内容示例；更新日志收集命令 |**策略文件位置：**`strategy/strategy_v1.5.html`
**日志路径（容器内）：**`/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/`
**日志路径（本地）：**`C:\Users\junsheng\BoosterAgent\soccer_logs\`
**日志复制命令：**`docker cp niwdx-k1:/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/ c:\Users\junsheng\BoosterAgent\soccer_logs\`