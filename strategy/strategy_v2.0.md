## 一、探索过程总结
### 1.1 项目结构探索
探索发现
- **项目类型**：基于 Booster Agent Framework Python API 的机器人3v3足球仿真赛策略项目
  - **代码架构**：Playbook → Role → Command 三层架构，基于 Behavior Tree 执行引擎
    - **核心模块**：behavior_tree（行为树）、play（角色策略）、soccer_framework（环境适配）、tactics（战术工具）
      - **主要文件**：main.py（入口）、runtime.py（控制循环）、playbook.py（角色分配）、default_roles.py（角色策略）、motion.py（移动控制）、telemetry.py（日志系统）### 1.2 运行环境探索
探索发现
      - **双容器架构**：agent-dev（编译构建）和 niwdx-k1（仿真运行）
        - **运行流程**：本地代码 → agent-dev 编译生成 .agent 文件 → niwdx-k1 加载运行
          - **进程名称**：pyagent_x86_64（加载和执行 .agent 文件的进程）
            - **容器通信**：通过 Docker 网络和 ROS2 进行通信### 1.3 日志系统探索
探索发现
            - **日志位置问题**：最初以为日志在`/tmp/booster_agent/soccer_logs/`，实际被容器映射到`/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/`
              - **日志格式**：JSONL 格式（程序解析）和 Pretty 格式（人工查看）
                - **日志内容**：包含球位置、机器人状态、角色分配、控制指令等详细信息
                  - **日志收集**：使用`docker cp`从 niwdx-k1 容器复制到本地### 1.4 比赛规则探索
探索发现
                  - **场地尺寸**：长14m × 宽9m
                    - **队伍配置**：每队3名机器人（center、side、keeper）
                      - **比赛阶段**：INITIAL → READY → SET → PLAYING → FINISHED
                        - **定位球**：THROW_IN、GOAL_KICK、FREE_KICK、PENALTY_KICK、CORNER_KICK### 1.5 角色分配机制探索
探索发现
                        - **角色类型**：Chaser（追球者）、Supporter（支援者）、Goalkeeper（守门员）
                          - **Chaser选择**：三层筛选（资格筛选 → 代价评分 → 平局仲裁）
                            - **ReadySlot偏置**：CENTER(-0.20)、SIDE(-0.10)、KEEPER(危险区-0.75/非危险区+14.0)
                              - **角色切换**：每帧重新评估，避免频繁切换### 1.6 移动控制探索
探索发现
                              - **三层避障**：路径绕行 → 行走控制 → 转向避让
                                - **Unicycle模型**：基于 vx + vyaw 的运动控制
                                  - **踢球决策链**：传球检测 → 射门检测 → 带球检测 → 清球检测
                                    - **参数可调**：速度上限、避障半径、踢球力度等均可配置### 1.7 关键问题解决
问题与解决方案| 问题 | 原因 | 解决方案 || --- | --- | --- || 找不到日志文件 | 日志路径被容器映射重定向 | 确认实际路径为 /run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/ || 日志目录不存在 | 代码运行时目录未自动创建 | 在telemetry.py中添加目录自动创建逻辑（已恢复，下次修改可启用） || 策略代码无法手动启动 | 代码被打包成.agent文件 | 通过Booster Studio平台启动 || 容器停止 | 超时或异常退出 | 使用docker start重新启动 |## 二、代码目录结构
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
## 三、正式开发工作流
**从 v2.0 开始，我们采用以下工作流：**

                                    - 我修改代码
                                      - 你运行测试
                                        - 我读取日志文件
                                          - 我分析日志，修改代码
                                            - 你重新编译运行1**代码修改**
我根据分析结果修改策略代码↓2**编译构建**
Booster Studio 自动同步代码到 agent-dev 容器，编译生成 .agent 文件↓3**运行测试**
你在 Booster Studio 中点击"运行"，niwdx-k1 容器执行策略↓4**收集日志**
使用 docker cp 复制日志到本地：
`docker cp niwdx-k1:/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/ c:\Users\junsheng\BoosterAgent\soccer_logs\`↓5**日志分析**
我读取日志文件，分析策略表现，识别问题和改进点↓6**策略优化**
我根据分析结果修改代码，重复步骤1-5### 3.1 角色分配机制
************| 角色 | 职责 | 场上行为 || --- | --- | --- || chaser | 追球、控球、射门 | 始终朝向球移动，进入踢球范围后射门 || supporter | 支援、接应、传球 | 站在球的侧后方，准备接应 || goalkeeper | 防守球门、禁区解围 | 站在门前，球进禁区时出击 |### 3.2 参数配置
| 类别 | 参数 | 默认值 | 说明 || --- | --- | --- | --- || 速度 | max_linear_speed | 0.8 | 线速度上限 (m/s) || max_angular_speed | 1.0 | 角速度上限 (rad/s) || 踢球 | soccer_kick_enter_distance | 2.5 | 进入踢球模式距离 (m) || soccer_kick_power | 1.5 | 踢球力度 || soccer_kick_exit_delay_sec | 1.5 | 退出延迟时间 (s) || 传球 | pass_min_score | 0.52 | 传球最低评分 || pass_min_forward_m | 0.35 | 传球推进距离 (m) || pass_lane_clearance | 0.75 | 传球路线净空 (m) || 避障 | opponent_obstacle_radius | 0.55 | 对手障碍半径 (m) || teammate_obstacle_radius | 0.48 | 队友障碍半径 (m) || yaw_avoid_min_distance_m | 0.78 | 转向避让距离 (m) || 支援 | support_depth_m | 1.05 | 支援纵深 (m) || support_lateral_m | 1.25 | 支援横向距离 (m) || support_min_spacing_m | 1.15 | 队友最小间距 (m) |### 3.3 日志系统
日志位置
                                            - **容器内路径**：`/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/{run_id}/`
                                              - **本地路径**：`C:\Users\junsheng\BoosterAgent\soccer_logs\`
                                                - **日志文件**：`soccersim.team1.jsonl`（JSONL格式）、`soccersim.team1.pretty.log`（美化格式）### 3.4 日志收集命令
```docker cp niwdx-k1:/run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/ c:\Users\junsheng\BoosterAgent\soccer_logs\```
### 3.5 仿真画面查看

                                                - **推荐方式**：在 Booster Studio 中点击"查看仿真"按钮
                                                  - **手动访问**：`http://localhost:32788`## 四、第一次策略优化任务
**首次优化目标**：基于日志分析，提升进攻效率，增加进球机会。
### 4.1 需要收集的数据

                                                  - **完整比赛日志**：至少一场完整比赛的日志文件
                                                    - **比赛结果**：比分、控球率、射门次数等
                                                      - **观察报告**：你观察到的问题（如传球失败、射门时机不好等）### 4.2 优化方向
| 优化方向 | 修改文件 | 预期效果 || --- | --- | --- || 角色分配优化 | playbook.py | 提高抢球效率 || 进攻战术优化 | attack.py | 增加传球配合，提升射门成功率 || 移动控制优化 | motion.py | 提高避障和移动效率 || 防守战术优化 | default_roles.py | 加强禁区保护 |### 4.3 日志增强（可选）
如果日志数据不充足，可以考虑增加以下日志输出：

                                                      - **传球候选信息**：记录所有传球候选及其评分
                                                        - **射门角度分析**：记录射门角度和守门员位置
                                                          - **避障路径信息**：记录避障时的路径规划
                                                            - **角色切换原因**：记录角色切换的具体原因## 五、版本管理规范
### 5.1 版本命名规则
********| 版本号 | 含义 | 示例 || --- | --- | --- || vX.0 | 大版本更新，包含架构变更或重大功能 | v2.0、v3.0 || vX.Y | 小版本更新，包含策略优化或参数调整 | v2.1、v2.2 |### 5.2 版本更新流程

                                                            - **创建新版本文件**：每次更新创建新的策略文档，如`strategy_v2.1.html`
                                                              - **保留旧版本**：不删除或覆盖任何已有版本文件
                                                                - **标注改动内容**：在新版本中清晰标注本次更新的具体内容
                                                                  - **更新版本历史**：在版本历史表中记录变更内容### 5.3 版本历史
********| 版本 | 日期 | 变更内容 || --- | --- | --- || v1.0 | 2026-07-12 | 初始版本，包含完整策略文档和本地日志方案 || v1.1 | 2026-07-12 | 整合策略优化计划书，增加优化阶段规划和数据反馈流程 || v1.2 | 2026-07-12 | 日志路径改回默认地址，本地存储方案作为备选 || v1.3 | 2026-07-12 | 整合完整开发流程，增加Docker容器端口映射、浏览器查看仿真画面方式、日志收集方法 || v1.4 | 2026-07-12 | 修正运行流程：明确agent-dev负责编译构建，niwdx-k1负责运行和日志输出；修复日志目录自动创建问题 || v1.5 | 2026-07-12 | 修正日志路径：确认实际存储在 /run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/ 目录下；添加日志内容示例；更新日志收集命令 || v2.0 | 2026-07-12 | 大版本更新：整合所有探索过程总结；代码恢复到初始状态；建立正式开发工作流；定义版本管理规范；规划第一次策略优化任务 |### 5.4 策略文档目录
```
strategy/
├── strategy_v1.0.html    # 初始版本
├── strategy_v1.1.html    # 整合策略优化计划书
├── strategy_v1.2.html    # 日志路径改回默认
├── strategy_v1.3.html    # 整合开发流程
├── strategy_v1.4.html    # 修正运行流程
├── strategy_v1.5.html    # 修正日志路径
└── strategy_v2.0.html    # 大版本更新（当前版本）```
**策略文件位置：**`strategy/strategy_v2.0.html`
**代码状态：**已恢复到初始版本
**工作流已建立：**修改代码 → 运行测试 → 分析日志 → 优化策略
**下一步：**请运行比赛，收集完整日志，然后我将进行第一次策略优化