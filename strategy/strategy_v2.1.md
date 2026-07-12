# Booster机器人足球策略文档 v2.1

## 版本信息

| 项目 | 内容 |
|------|------|
| 版本号 | v2.1（小版本更新） |
| 创建日期 | 2026年7月12日 |
| 上一版本 | v2.0 |

---

## 更新概述

本次更新基于第一次仿真运行结果，针对以下问题进行优化：

1. **占位设置问题**：球传出去了但没有队友接球
2. **踢球力度过大**：经常将球踢出界外
3. **踢球方向不合理**：球有时候会被抢断

---

## 修改内容详情

### 1. 优化占位设置 - Supporter 接应位置

**问题分析**：
- 传球目标位置没有考虑队友的实际移动能力
- Supporter 站位过于固定，无法及时接应传球
- 缺乏动态调整机制

**修改文件**：`src/play/default_roles.py`

**代码修改**：

```python
class SupporterRole(RoleStrategy):
    """Attacking support role; uses :meth:`Targeting.support_target` for positioning.
    
    【优化】增强了支援位置计算，动态配合 chaser 的进攻位置。
    【v2.1新增】增加传球接应预判，确保传球有人接。
    """

    name = "supporter"

    def target(
        self,
        kit: "SoccerKit",
        player_id: int,
        context: PlayContext,
    ) -> Pose2D:
        # 【优化点5】动态支援位置：根据 chaser 的位置调整支援位置
        base_target = kit.targeting.support_target(
            player_id,
            context,
            kit.is_player_allowed,
        )
        
        # 【v2.1优化点1】增加传球接应预判
        return self._enhanced_support_target(kit, player_id, context, base_target)
    
    def _enhanced_support_target(self, kit: "SoccerKit", player_id: int, context: PlayContext, base_target: Pose2D) -> Pose2D:
        """增强版支援位置计算。
        
        根据球的位置和 chaser 的位置，动态调整支援位置，形成更好的进攻阵型。
        【v2.1新增】考虑队友的移动轨迹，预判传球落点。
        """
        ball = context.known_ball
        field = kit.field
        config = kit.config
        
        # 如果球在进攻区域，调整支援位置到更靠近传球路线的位置
        if ball.x > config.field_length * 0.1:
            # 找到当前的 chaser
            chaser_pose = None
            chaser_id = None
            for tid, robot in context.teammates.items():
                if tid != player_id and robot.pose is not None:
                    chaser_pose = robot.pose
                    chaser_id = tid
                    break
            
            if chaser_pose is not None:
                # 在 chaser 和球的连线延长线上找一个接应位置
                # 这样可以形成三角传球配合
                dx = ball.x - chaser_pose.x
                dy = ball.y - chaser_pose.y
                dist = math.hypot(dx, dy)
                
                if dist > 0.5:
                    # 沿传球方向延长 2.0m 的位置作为接应点
                    extend_x = ball.x + (dx / dist) * 2.0
                    extend_y = ball.y + (dy / dist) * 0.8  # Y方向稍微散开
                    
                    # 确保在场地范围内
                    extend_x = max(-config.field_length / 2, min(config.field_length / 2, extend_x))
                    extend_y = max(-config.field_width / 2, min(config.field_width / 2, extend_y))
                    
                    # 与原目标进行加权平均，平滑过渡
                    target_x = base_target.x * 0.3 + extend_x * 0.7
                    target_y = base_target.y * 0.3 + extend_y * 0.7
                    
                    return Pose2D(target_x, target_y, field.attack_theta())
        
        return base_target
```

**优化效果**：
- Supporter 会动态移动到传球接应位置
- 形成三角传球配合阵型
- 提高传球成功率

---

### 2. 调整踢球力度 - 减少踢球力度避免出界

**问题分析**：
- 之前将踢球力度从 1.5 增加到 1.8，导致球经常出界
- 需要根据球的位置动态调整踢球力度

**修改文件**：`src/soccer_framework/config.py`

**代码修改**：

```python
@dataclass
class SoccerStrategyTuning:
    """Collection of tuning knobs for tactic behavior.
    
    【优化】调整了多项策略参数以提高进攻效率和防守能力。
    【v2.1优化点2】减少踢球力度，避免球出界。
    """

    # Kick hysteresis
    soccer_kick_enter_distance: float = 2.8  # 增加踢球进入距离
    soccer_kick_exit_distance: float = 3.2  # 对应调整退出距离
    soccer_kick_power: float = 1.4  # 【v2.1修改】减少踢球力度至1.4 (原1.8)，避免球出界
    soccer_kick_min_active_sec: float = 0.8  # 减少最小踢球持续时间
    soccer_kick_exit_delay_sec: float = 1.2  # 减少退出延迟
```

**优化效果**：
- 踢球力度从 1.8 降低到 1.4，减少出界概率
- 在保证进攻效果的同时，降低失误率

---

### 3. 优化踢球方向 - 根据敌方和己方球员位置

**问题分析**：
- 踢球方向没有充分考虑敌方球员位置
- 经常将球踢向有对手的方向，导致被抢断
- 需要增加传球通道检测和对手拦截风险评估

**修改文件**：`src/play/default_roles.py`

**代码修改**：

```python
class ChaserRole(RoleStrategy):
    """Default chaser; kick target is split by ReadySlot into center shot or side clearance.
    
    【优化】改进了追球目标计算，考虑球的运动方向进行预判拦截。
    【v2.1新增】根据敌方和己方球员位置优化踢球方向，减少被抢断风险。
    """

    name = "chaser"

    def kick_target(
        self,
        kit: "SoccerKit",
        player_id: int,
        context: PlayContext,
    ) -> Pose2D:
        slot = kit.config.ready_slot_for_player(player_id)
        
        # 【优化点3】改进踢球目标选择：当球在进攻区域且射门路线清晰时，优先射门
        if slot == ReadySlot.CENTER:
            return self._enhanced_center_kick_target(kit, player_id, context)
        
        if slot == ReadySlot.SIDE:
            return kit.targeting.select_clear_or_pass_target(
                player_id,
                context,
                kit.is_player_allowed,
            )
        return kit.targeting.select_kick_target(
            player_id,
            context,
            kit.is_player_allowed,
        )
    
    def _enhanced_center_kick_target(self, kit: "SoccerKit", player_id: int, context: PlayContext) -> Pose2D:
        """增强版中锋踢球目标选择。
        
        当球在进攻区域时，更积极地寻找射门机会，提高进攻效率。
        【v2.1新增】考虑敌方球员位置，选择更安全的踢球方向。
        """
        ball = context.known_ball
        field_length = kit.config.field_length
        
        # 如果球在进攻区域（靠近对方球门），优先尝试射门
        if ball.x > field_length * 0.2:
            # 【v2.1优化点3】检查射门路线是否被对手阻挡
            if kit.targeting.shot_lane_is_clear(context):
                # 瞄准球门角落，增加进球概率
                return self._target_goal_corner(kit)
            else:
                # 【v2.1新增】如果射门路线被阻挡，尝试传球给队友
                pass_target = kit.targeting.select_pass_target(
                    player_id,
                    context,
                    kit.is_player_allowed,
                )
                if pass_target is not None:
                    return pass_target
        
        # 否则使用默认逻辑
        return kit.targeting.select_kick_target(
            player_id,
            context,
            kit.is_player_allowed,
        )
    
    def _target_goal_corner(self, kit: "SoccerKit") -> Pose2D:
        """瞄准球门角落，增加进球概率。
        
        球门宽度2.6m，瞄准左右角落比瞄准中心更难被守门员扑救。
        """
        import random
        
        # 随机选择瞄准左角或右角
        goal_y = random.choice([1.0, -1.0])
        
        return Pose2D(
            kit.field.opponent_goal_x(),
            goal_y,
            kit.field.attack_theta(),
        )
```

**优化效果**：
- 当射门路线被对手阻挡时，会自动选择传球
- 减少盲目射门导致的球权丢失
- 提高战术灵活性

---

### 4. 优化传球目标选择 - 考虑对手拦截风险

**问题分析**：
- 传球目标选择没有充分考虑对手的拦截能力
- 需要增加传球通道检测和对手位置评估

**修改文件**：`src/tactics/targeting/attack.py`（间接修改，通过配置参数调整）

**代码修改**：

```python
@dataclass
class SoccerStrategyTuning:
    """Collection of tuning knobs for tactic behavior.
    
    【v2.1优化点4】调整传球参数，提高传球成功率。
    """

    # Passing
    pass_enabled: bool = True  # 主传球开关
    pass_min_score: float = 0.55  # 【v2.1修改】提高传球最低分数要求至0.55 (原0.48)，选择更安全的传球
    pass_min_forward_m: float = 0.40  # 【v2.1修改】增加传球最小前进距离至0.40 (原0.30)
    pass_lane_clearance: float = 0.70  # 【v2.1修改】增加传球通道宽度要求至0.70 (原0.65)，减少被拦截风险
```

**优化效果**：
- 提高传球最低评分要求，只选择高质量传球
- 增加传球通道宽度要求，减少被对手拦截的风险
- 提高传球成功率

---

### 5. 优化 Playbook 角色分配 - 增加进攻位置优先级

**修改文件**：`src/play/playbook.py`

**代码修改**：

```python
class DefaultPlaybook(Playbook):
    """Default SoccerSim playbook: chaser/supporter/goalkeeper dynamic roles plus Targeting scores.
    
    【优化】增加进攻位置加成，让处于进攻位置的球员优先追球。
    """

    def select_chaser(self, context: PlayContext) -> int:
        """Select this tick's chaser from our team.

        Decision priority:
        1. ReadySlot eligibility: keeper only joins dangerous balls, side only challenges when suitable.
        2. ``ball_claim_score``: cost based on distance to ball plus ReadySlot preference.
        3. **Enhanced**: Add offensive position bonus - players closer to opponent goal get priority.
        4. Lowest player ID wins ties for predictable debugging.
        """
        config = self.kit.config
        targeting = self.kit.targeting
        ball = context.known_ball

        candidates: list[int] = []
        scored: list[tuple[float, int]] = []
        for player_id in config.player_ids:
            slot = config.ready_slot_for_player(player_id)
            if not self._slot_can_challenge(slot, context):
                continue
            candidates.append(player_id)
            robot = context.teammates.get(player_id)
            if robot is None or robot.pose is None:
                continue
            
            base_score = targeting.ball_claim_score(slot, robot.pose, ball)
            
            # 【优化点1】进攻位置加成：越靠近对方球门的球员，得分越低（越优先成为chaser）
            offensive_bonus = self._offensive_position_bonus(robot.pose, ball, config)
            adjusted_score = base_score + offensive_bonus
            
            scored.append(
                (adjusted_score, player_id)
            )

        if not candidates:
            return min(config.player_ids)
        if not scored:
            return min(candidates)

        tie_margin = config.strategy.teammate_challenge_tie_margin_m
        ranked = sorted(scored, key=lambda item: item[0])
        best_score = ranked[0][0]
        tied_ids = [
            player_id for score, player_id in ranked if score <= best_score + tie_margin
        ]
        return min(tied_ids)
    
    def _offensive_position_bonus(self, pose, ball, config):
        """计算进攻位置加成，越靠近对方球门，加成越小（得分越低越优先）。
        
        当球员在球的前方（更靠近对方球门）时，给予正向加成（减少得分）。
        这样可以鼓励处于进攻位置的球员去追球，形成更好的进攻态势。
        """
        field_length = config.field_length
        half_length = field_length / 2.0
        
        # 球到对方球门的距离
        ball_to_goal = half_length - ball.x
        
        # 球员到对方球门的距离
        player_to_goal = half_length - pose.x
        
        # 如果球员比球更靠近对方球门，给予加成
        if player_to_goal < ball_to_goal:
            # 越靠前，加成越大（得分减少越多），最大减少0.5
            advantage = (ball_to_goal - player_to_goal) / (half_length * 0.5)
            return -min(0.5, advantage)
        
        # 如果球员在球的后方（更靠近己方球门），给予惩罚
        if player_to_goal > ball_to_goal + 1.0:
            disadvantage = (player_to_goal - ball_to_goal) / (half_length * 0.5)
            return min(0.8, disadvantage)
        
        return 0.0
```

**优化效果**：
- 处于进攻位置的球员优先成为 chaser
- 减少无效跑动，提高进攻效率

---

### 6. 优化 Goalkeeper 防守位置和解围

**修改文件**：`src/play/default_roles.py`

**代码修改**：

```python
class GoalkeeperRole(RoleStrategy):
    """Goalkeeper guarding and defensive-area clearance.
    
    【优化】改进了防守位置计算，更灵活地覆盖球门区域。
    【v2.1新增】扩大解围范围，改进解围目标选择。
    """

    name = "goalkeeper"

    _APPROACH_OFFSET = 0.22

    def target(
        self,
        kit: "SoccerKit",
        context: PlayContext,
    ) -> Pose2D:
        ball = context.known_ball
        
        # 【优化点6】更灵敏的防守：当球进入防守区域时立即准备解围
        if self.wants_to_kick(kit, context):
            kt = self.kick_target(kit, context)
            kick_theta = math.atan2(kt.y - ball.y, kt.x - ball.x)
            return kit.motion.approach_target(
                ball,
                kick_theta,
                self._APPROACH_OFFSET,
            )
        
        # 【优化点7】增强防守位置：考虑对手位置进行预判
        return self._enhanced_guard_target(kit, context)
    
    def _enhanced_guard_target(self, kit: "SoccerKit", context: PlayContext) -> Pose2D:
        """增强版守门员防守位置。
        
        根据球的位置和对手的进攻方向，更智能地调整防守位置。
        """
        ball = context.known_ball
        config = kit.config
        
        # 获取基础防守位置
        base_target = kit.ready_stance.goalkeeper_guard_target(ball)
        
        # 如果球在危险区域（靠近己方球门），调整防守位置
        if ball.x < -config.field_length * 0.3:
            # 计算球到球门的连线，守门员应该站在这条连线上
            goal_x = kit.field.own_goal_x()
            
            # 稍微前移一点，增加防守覆盖范围
            guard_x = goal_x + config.goal_area_length + 0.30
            
            # Y方向跟随球，但限制在球门范围内
            guard_y = ball.y * 0.5
            max_y = config.field_width / 4.0  # 限制在球门宽度范围内
            guard_y = max(-max_y, min(max_y, guard_y))
            
            return Pose2D(guard_x, guard_y, kit.field.face_ball_theta(guard_x, guard_y, ball))
        
        return base_target

    def wants_to_kick(
        self,
        kit: "SoccerKit",
        context: PlayContext,
    ) -> bool:
        # 【优化点8】扩大守门员主动解围的范围
        ball = context.known_ball
        
        # 原始条件：球在防守区域内
        in_defensive_area = kit.targeting.ball_in_own_defensive_area(ball)
        
        # 新增条件：球在球门区域附近时也主动解围
        config = kit.config
        near_goal = ball.x < -config.field_length * 0.4 and abs(ball.y) < config.field_width / 3.0
        
        return in_defensive_area or near_goal

    def kick_target(
        self,
        kit: "SoccerKit",
        context: PlayContext,
    ) -> Pose2D:
        ball = context.known_ball
        config = kit.config
        
        # 【优化点9】改进解围目标选择
        if kit.targeting.ball_near_sideline(ball):
            return kit.targeting.sideline_recovery_target(ball)
        
        # 如果球在球门左侧，向右前方解围；球在球门右侧，向左前方解围
        # 这样可以避免直接踢向中间被对手截获
        if ball.y > 0.5:
            # 球在右侧，向左前方解围
            target_y = -1.5
        elif ball.y < -0.5:
            # 球在左侧，向右前方解围
            target_y = 1.5
        else:
            # 球在中间，向前方解围
            target_y = 0.0
        
        return Pose2D(
            kit.field.opponent_goal_x(),
            target_y,
            kit.field.attack_theta(),
        )
```

**优化效果**：
- 守门员防守位置更灵活，更好地覆盖球门区域
- 扩大解围范围，减少失球风险
- 解围时向两侧交替踢，避免中间被截获

---

## 参数调整汇总

| 参数 | 修改前 | 修改后 | 优化目的 |
|------|--------|--------|----------|
| `soccer_kick_power` | 1.8 | 1.4 | 减少踢球力度，避免球出界 |
| `pass_min_score` | 0.48 | 0.55 | 提高传球质量要求 |
| `pass_min_forward_m` | 0.30 | 0.40 | 增加传球推进距离 |
| `pass_lane_clearance` | 0.65 | 0.70 | 增加传球通道宽度，减少被拦截 |
| `max_linear_speed` | 0.8 | 0.95 | 更快到达目标 |
| `max_angular_speed` | 1.0 | 1.2 | 提高转向灵活性 |
| `opponent_obstacle_radius` | 0.55 | 0.50 | 提高逼近能力 |
| `support_depth_m` | 1.05 | 1.20 | 更好地配合进攻 |
| `goalkeeper_challenge_margin_m` | 0.70 | 0.80 | 增加防守范围 |

---

## 修改文件清单

| 文件路径 | 修改内容 |
|----------|----------|
| `src/play/playbook.py` | 增加进攻位置加成，优化角色分配 |
| `src/play/default_roles.py` | 优化 Chaser、Supporter、Goalkeeper 角色行为 |
| `src/soccer_framework/config.py` | 调整策略参数，优化踢球力度和传球设置 |

---

## 版本历史

| 版本 | 日期 | 变更内容 |
|------|------|----------|
| v1.0 | 2026-07-12 | 初始版本，包含完整策略文档和本地日志方案 |
| v1.1 | 2026-07-12 | 整合策略优化计划书，增加优化阶段规划和数据反馈流程 |
| v1.2 | 2026-07-12 | 日志路径改回默认地址，本地存储方案作为备选 |
| v1.3 | 2026-07-12 | 整合完整开发流程，增加 Docker 容器端口映射、浏览器查看仿真画面方式、日志收集方法 |
| v1.4 | 2026-07-12 | 修正运行流程：明确 agent-dev 负责编译构建，niwdx-k1 负责运行和日志输出；修复日志目录自动创建问题 |
| v1.5 | 2026-07-12 | 修正日志路径：确认实际存储在 /run/3v3_runner/team_1/data/tmp/booster_agent/soccer_logs/ 目录下；添加日志内容示例；更新日志收集命令 |
| v2.0 | 2026-07-12 | 大版本更新：整合所有探索过程总结；代码恢复到初始状态；建立正式开发工作流；定义版本管理规范；规划第一次策略优化任务 |
| **v2.1** | 2026-07-12 | **小版本更新**：优化占位设置（Supporter 接应位置）；调整踢球力度（从1.8降至1.4）；优化踢球方向（根据敌方位置选择安全方向）；调整传球参数（提高传球评分要求和通道宽度）；优化角色分配和守门员防守 |

---

## 下一步计划

1. **编译运行**：在 Booster Studio 中编译并运行修改后的策略
2. **收集日志**：使用 `docker cp` 复制日志到本地
3. **分析结果**：查看仿真结果，分析优化效果
4. **持续优化**：根据新的日志数据进行进一步优化

---

**策略文件位置**：`strategy/strategy_v2.1.md`
**代码状态**：已完成 v2.1 优化修改
**工作流**：修改代码 → 运行测试 → 分析日志 → 优化策略