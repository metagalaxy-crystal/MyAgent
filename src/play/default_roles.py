"""Default dynamic role implementations for SoccerSim.

Each role extends :class:`RoleStrategy` and assembles its subtree through
:meth:`build_subtree`. Methods such as ``target``, ``wants_to_kick``, and
``kick_target`` are implementation helpers for role utility nodes, not
base-class contracts.
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

import py_trees

from ..soccer_framework import PlayContext, Pose2D, ReadySlot
from .nodes import AttackSubtreeConfig, MoveToTarget, build_attack_subtree
from .role import RoleStrategy

if TYPE_CHECKING:
    from ..runtime import SoccerKit


# ----------------------------------------------------------------------
# Chaser: approach and kick the ball
# ----------------------------------------------------------------------

# Approach alignment distance behind the ball while chasing, in meters.
_CHASER_APPROACH_OFFSET = 0.4

# When ball is moving fast, we extend approach offset to intercept better.
_CHASER_FAST_APPROACH_OFFSET = 0.6


class ChaserRole(RoleStrategy):
    """Chaser role: chase the ball, dribble toward opponent goal, pass to supporter, or shoot.
    
    策略：
    1. 追逐球，抢球
    2. 带球向对方球门推进
    3. 如果前方遇到多名敌人拦路，寻找最佳传球角度，将球向supporter一侧传出
    4. 尽量传向+x方向，如果+x方向没有空隙，那就-x方向（自家球门方向侧）
    5. 如果处于较近处，且存在较好的射门空挡，可以寻求射门
    6. 射门力度根据距离对方球门的位置而定，越远的时候踢球速度越大
    """

    name = "chaser"

    # 带球状态判定阈值（球距离机器人小于此值认为是带球状态）
    _DRIBBLING_THRESHOLD = 0.8
    # 射门距离阈值（球距离对方球门小于此值认为可以射门）
    _SHOT_DISTANCE_THRESHOLD = 5.0
    # 传球距离阈值（优先传给距离球较近的队友）
    _PASS_DISTANCE_THRESHOLD = 5.0

    def target(
        self,
        kit: "SoccerKit",
        player_id: int,
        context: PlayContext,
    ) -> Pose2D:
        ball = context.known_ball
        
        # 如果球距离机器人很近，认为处于带球状态，目标是对方球门方向
        if self._is_dribbling(kit, player_id, context):
            return self._dribble_target(kit, player_id, context)
        
        # 否则，追向球
        kt = self.kick_target(kit, player_id, context)
        kick_theta = math.atan2(kt.y - ball.y, kt.x - ball.x)
        
        return kit.motion.approach_target(
            ball,
            kick_theta,
            _CHASER_APPROACH_OFFSET,
        )
    
    def _is_dribbling(self, kit: "SoccerKit", player_id: int, context: PlayContext) -> bool:
        """判断是否处于带球状态：球距离机器人很近。"""
        ball = context.known_ball
        robot = context.teammates.get(player_id)
        
        if robot is None or robot.pose is None:
            return False
        
        distance = math.hypot(robot.pose.x - ball.x, robot.pose.y - ball.y)
        return distance < self._DRIBBLING_THRESHOLD
    
    def _dribble_target(self, kit: "SoccerKit", player_id: int, context: PlayContext) -> Pose2D:
        """带球状态下的目标：向对方球门推进。"""
        ball = context.known_ball
        goal_x = kit.field.opponent_goal_x()
        
        # 目标是球前方的一个点，向对方球门方向推进
        dribble_x = ball.x + 0.5  # 向前推进0.5m
        dribble_y = ball.y
        
        # 如果前方有障碍物，稍微调整方向
        dribble_y = self._avoid_obstacles_dribble(kit, player_id, context, dribble_y)
        
        return Pose2D(dribble_x, dribble_y, kit.field.attack_theta())
    
    def _avoid_obstacles_dribble(self, kit: "SoccerKit", player_id: int, context: PlayContext, target_y: float) -> float:
        """带球时避免障碍物，调整Y方向。"""
        ball = context.known_ball
        
        # 检查前方是否有对手
        for opponent in context.opponents.values():
            if opponent.pose is not None:
                # 对手在前方且距离很近
                if opponent.pose.x > ball.x and abs(opponent.pose.x - ball.x) < 2.0:
                    # 如果对手在球的正前方，稍微调整Y方向
                    if abs(opponent.pose.y - ball.y) < 0.5:
                        # 向对手的反方向调整
                        if opponent.pose.y > ball.y:
                            target_y -= 0.5
                        else:
                            target_y += 0.5
        
        return target_y

    def kick_target(
        self,
        kit: "SoccerKit",
        player_id: int,
        context: PlayContext,
    ) -> Pose2D:
        """选择踢球目标：优先射门，其次传球给supporter。"""
        ball = context.known_ball
        config = kit.config
        
        # 1. 如果球在进攻区域且距离对方球门较近，尝试射门
        if self._should_shoot(kit, context):
            return self._shoot_target(kit, context)
        
        # 2. 如果前方有多名敌人拦路，寻找最佳传球角度传给supporter
        if self._should_pass(kit, player_id, context):
            pass_target = self._find_pass_target(kit, player_id, context)
            if pass_target is not None:
                return pass_target
        
        # 3. 否则，带球向前推进
        return self._dribble_forward_target(kit, context)
    
    def _should_shoot(self, kit: "SoccerKit", context: PlayContext) -> bool:
        """判断是否应该射门：球在进攻区域、距离对方球门较近、射门路线清晰。"""
        ball = context.known_ball
        goal_x = kit.field.opponent_goal_x()
        
        # 球距离对方球门的距离
        distance_to_goal = math.hypot(goal_x - ball.x, -ball.y)
        
        # 条件：球在进攻区域且距离球门较近
        in_attack_area = ball.x > 0
        close_to_goal = distance_to_goal < self._SHOT_DISTANCE_THRESHOLD
        shot_lane_clear = kit.targeting.shot_lane_is_clear(context)
        
        return in_attack_area and close_to_goal and shot_lane_clear
    
    def _shoot_target(self, kit: "SoccerKit", context: PlayContext) -> Pose2D:
        """射门目标：瞄准球门角落，考虑守门员位置。"""
        ball = context.known_ball
        config = kit.config
        
        goal_x = kit.field.opponent_goal_x()
        goal_width = config.goal_width
        half_goal_width = goal_width / 2.0
        
        # 寻找对方守门员的位置
        goalkeeper_y = 0.0
        found_keeper = False
        
        for opponent in context.opponents.values():
            if opponent.pose is not None:
                if opponent.pose.x > ball.x and abs(opponent.pose.x - goal_x) < 4.0:
                    goalkeeper_y = opponent.pose.y
                    found_keeper = True
                    break
        
        # 如果找到了守门员，瞄准守门员的反方向
        if found_keeper:
            if goalkeeper_y > 0.3:
                goal_y = -half_goal_width + 0.4
            elif goalkeeper_y < -0.3:
                goal_y = half_goal_width - 0.4
            else:
                goal_y = half_goal_width - 0.4 if ball.y < 0 else -half_goal_width + 0.4
        else:
            # 没有找到守门员，根据球的位置选择角落
            if ball.y > 0:
                goal_y = -half_goal_width + 0.4
            else:
                goal_y = half_goal_width - 0.4
        
        goal_y = max(-half_goal_width + 0.4, min(half_goal_width - 0.4, goal_y))
        
        return Pose2D(goal_x, goal_y, kit.field.attack_theta())
    
    def _should_pass(self, kit: "SoccerKit", player_id: int, context: PlayContext) -> bool:
        """判断是否应该传球：前方有多名敌人拦路。"""
        ball = context.known_ball
        config = kit.config
        
        # 统计前方的对手数量
        opponents_ahead = 0
        for opponent in context.opponents.values():
            if opponent.pose is not None:
                # 对手在球的前方（x方向）
                if opponent.pose.x > ball.x:
                    # 对手在球的附近（y方向）
                    if abs(opponent.pose.y - ball.y) < 3.0:
                        opponents_ahead += 1
        
        # 如果前方有2名或更多对手，应该传球
        return opponents_ahead >= 2
    
    def _find_pass_target(self, kit: "SoccerKit", player_id: int, context: PlayContext) -> Pose2D | None:
        """寻找最佳传球目标：传给supporter，尽量传向+x方向。"""
        ball = context.known_ball
        config = kit.config
        
        # 找到supporter
        supporter_pose = None
        min_supporter_dist = float('inf')
        
        for tid, robot in context.teammates.items():
            if tid != player_id and robot.pose is not None:
                dist = math.hypot(robot.pose.x - ball.x, robot.pose.y - ball.y)
                if dist < min_supporter_dist:
                    min_supporter_dist = dist
                    supporter_pose = robot.pose
        
        if supporter_pose is None:
            return None
        
        # 检查传给supporter的通道是否清晰
        obstacles = kit.motion._obstacles.opponent_obstacles(context)
        lane_score = kit.targeting.lane_clear_score(
            ball.x, ball.y,
            supporter_pose.x, supporter_pose.y,
            obstacles
        )
        
        # 如果通道清晰，传给supporter
        if lane_score >= 0.4:
            return Pose2D(supporter_pose.x, supporter_pose.y, 0.0)
        
        # 如果+x方向没有空隙，尝试传给-x方向（自家球门方向侧）
        # 找一个向-x方向的安全传球位置
        safe_pass_x = ball.x - 2.0
        safe_pass_y = ball.y + 1.5 if supporter_pose.y > ball.y else ball.y - 1.5
        
        # 限制在场地范围内
        safe_pass_x = max(-config.field_length / 2 + 1.0, safe_pass_x)
        safe_pass_y = max(-config.field_width / 2 + 0.5, min(config.field_width / 2 - 0.5, safe_pass_y))
        
        return Pose2D(safe_pass_x, safe_pass_y, 0.0)
    
    def _dribble_forward_target(self, kit: "SoccerKit", context: PlayContext) -> Pose2D:
        """带球向前推进的目标：向对方球门方向。"""
        ball = context.known_ball
        goal_x = kit.field.opponent_goal_x()
        
        # 向对方球门方向推进
        dx = goal_x - ball.x
        dy = -ball.y  # 向球门中心靠拢
        dist = math.hypot(dx, dy)
        
        if dist < 0.1:
            return Pose2D(goal_x, 0.0, kit.field.attack_theta())
        
        # 向前推进一段距离
        advance_dist = 3.0
        target_x = ball.x + (dx / dist) * advance_dist
        target_y = ball.y + (dy / dist) * advance_dist
        
        return Pose2D(target_x, target_y, kit.field.attack_theta())

    def _approach_reason(self, kit: "SoccerKit", player_id: int) -> str:
        slot = kit.config.ready_slot_for_player(player_id)
        return f"{slot.value} approach ball"

    def _kick_reason(
        self,
        kit: "SoccerKit",
        player_id: int,
        target: Pose2D,
    ) -> str:
        slot = kit.config.ready_slot_for_player(player_id)
        default = "side clear" if slot == ReadySlot.SIDE else "center kick"
        return kit.targeting.kick_reason(target, default=default)

    def build_subtree(
        self,
        kit: "SoccerKit",
        player_id: int,
    ) -> py_trees.behaviour.Behaviour:
        return build_attack_subtree(
            kit,
            player_id,
            AttackSubtreeConfig(
                target_fn=lambda context: self.target(kit, player_id, context),
                kick_target_fn=lambda context: self.kick_target(
                    kit,
                    player_id,
                    context,
                ),
                reason_fn=lambda: self._approach_reason(kit, player_id),
                kick_reason_fn=lambda target: self._kick_reason(
                    kit,
                    player_id,
                    target,
                ),
            ),
        )


# ----------------------------------------------------------------------
# Supporter: attacking support position
# ----------------------------------------------------------------------


class SupporterRole(RoleStrategy):
    """Supporter role: assist defense, wait at a position a few meters from chaser.
    
    策略：
    1. 在距离chaser几米的位置等待，两人位置的连线几乎与两个球门位置垂直
    2. 当chaser带球向对方球门推进时，supporter保持支援位置
    3. 如果chaser传球，supporter上前找球接球
    4. 根据判定当球距离supporter比距离crasher更近的时候，两者身份会互换
    5. 如果都离球较远，则加速跑动前去接球
    """

    name = "supporter"

    # 支援距离（距离chaser的距离）
    _SUPPORT_DISTANCE = 3.0
    # 接球距离阈值（球距离supporter小于此值认为需要上前接球）
    _RECEIVE_THRESHOLD = 2.0
    # 角色互换阈值（球距离supporter比距离chaser近多少时互换角色）
    _ROLE_SWAP_THRESHOLD = 0.5

    def target(
        self,
        kit: "SoccerKit",
        player_id: int,
        context: PlayContext,
    ) -> Pose2D:
        ball = context.known_ball
        config = kit.config
        
        # 找到当前的 chaser
        chaser_pose, chaser_id = self._find_chaser(kit, player_id, context)
        
        if chaser_pose is None:
            # 如果找不到chaser，使用默认支援位置
            return kit.targeting.support_target(
                player_id,
                context,
                kit.is_player_allowed,
            )
        
        # 检查是否需要上前接球（球距离supporter很近）
        robot = context.teammates.get(player_id)
        if robot is not None and robot.pose is not None:
            dist_to_ball = math.hypot(robot.pose.x - ball.x, robot.pose.y - ball.y)
            
            # 如果球距离supporter很近，上前接球
            if dist_to_ball < self._RECEIVE_THRESHOLD:
                return self._receive_ball_target(kit, player_id, context)
            
            # 如果球距离supporter比距离chaser更近很多，角色可能互换（由playbook处理）
            # 这里只需要准备好接球
            chaser_dist_to_ball = math.hypot(chaser_pose.x - ball.x, chaser_pose.y - ball.y)
            if dist_to_ball < chaser_dist_to_ball - self._ROLE_SWAP_THRESHOLD:
                return self._receive_ball_target(kit, player_id, context)
        
        # 否则，保持支援位置：距离chaser几米，连线与球门垂直
        return self._support_position(kit, player_id, context, chaser_pose)
    
    def _find_chaser(self, kit: "SoccerKit", player_id: int, context: PlayContext) -> tuple[Pose2D | None, int | None]:
        """找到当前的chaser：距离球最近的队友。"""
        ball = context.known_ball
        
        chaser_pose = None
        chaser_id = None
        min_dist = float('inf')
        
        for tid, robot in context.teammates.items():
            if tid != player_id and robot.pose is not None:
                dist = math.hypot(robot.pose.x - ball.x, robot.pose.y - ball.y)
                if dist < min_dist:
                    min_dist = dist
                    chaser_pose = robot.pose
                    chaser_id = tid
        
        return chaser_pose, chaser_id
    
    def _support_position(self, kit: "SoccerKit", player_id: int, context: PlayContext, chaser_pose: Pose2D) -> Pose2D:
        """计算支援位置：距离chaser几米，连线与球门垂直。
        
        两个球门在x轴上，所以与球门垂直意味着连线应该在y方向（横向）。
        supporter应该在chaser的侧面，形成横向支援。
        """
        ball = context.known_ball
        field = kit.field
        config = kit.config
        
        # 确定supporter应该在chaser的哪一侧
        # 根据player_id的奇偶性决定，避免两个supporter在同一侧
        side = 1.0 if player_id % 2 == 0 else -1.0
        
        # 支援位置：在chaser的侧面，距离_SUPPORT_DISTANCE米
        support_x = chaser_pose.x
        support_y = chaser_pose.y + side * self._SUPPORT_DISTANCE
        
        # 考虑球的位置，稍微调整支援位置
        # 如果球在chaser的上方，supporter去下方，反之亦然
        if ball.y > chaser_pose.y + 0.5:
            support_y = chaser_pose.y - side * self._SUPPORT_DISTANCE
        elif ball.y < chaser_pose.y - 0.5:
            support_y = chaser_pose.y + side * self._SUPPORT_DISTANCE
        
        # 确保在场地范围内
        support_x = max(-config.field_length / 2 + 1.0, min(config.field_length / 2 - 1.0, support_x))
        support_y = max(-config.field_width / 2 + 0.5, min(config.field_width / 2 - 0.5, support_y))
        
        return Pose2D(support_x, support_y, field.face_ball_theta(support_x, support_y, ball))
    
    def _receive_ball_target(self, kit: "SoccerKit", player_id: int, context: PlayContext) -> Pose2D:
        """上前接球的目标位置。"""
        ball = context.known_ball
        
        # 目标是球的位置，准备接球
        kt = Pose2D(kit.field.opponent_goal_x(), 0.0, 0.0)
        kick_theta = math.atan2(kt.y - ball.y, kt.x - ball.x)
        
        return kit.motion.approach_target(
            ball,
            kick_theta,
            _CHASER_APPROACH_OFFSET,
        )

    def build_subtree(
        self,
        kit: "SoccerKit",
        player_id: int,
    ) -> py_trees.behaviour.Behaviour:
        return MoveToTarget(
            kit,
            player_id,
            lambda context: self.target(kit, player_id, context),
            reason_fn=lambda: "supporter hold",
            hold_vyaw=0.12,
        )


# ----------------------------------------------------------------------
# Defender: extension defensive position, defaulting to supporter target
# ----------------------------------------------------------------------


class DefenderRole(RoleStrategy):
    """Extension defensive role; default implementation reuses the supporter target."""

    name = "defender"

    def __init__(self) -> None:
        super().__init__()
        self._fallback = SupporterRole()

    def target(
        self,
        kit: "SoccerKit",
        player_id: int,
        context: PlayContext,
    ) -> Pose2D:
        return self._fallback.target(kit, player_id, context)

    def build_subtree(
        self,
        kit: "SoccerKit",
        player_id: int,
    ) -> py_trees.behaviour.Behaviour:
        return MoveToTarget(
            kit,
            player_id,
            lambda context: self.target(kit, player_id, context),
            reason_fn=lambda: "defender hold",
            hold_vyaw=0.12,
        )


# ----------------------------------------------------------------------
# Goalkeeper: guard the goal and clear dangerous balls
# ----------------------------------------------------------------------


class GoalkeeperRole(RoleStrategy):
    """Goalkeeper guarding and defensive-area clearance.
    
    【优化】改进了防守位置计算，更灵活地覆盖球门区域。
    """

    name = "goalkeeper"

    # Approach alignment distance for goalkeeper challenges, tighter than the chaser, in meters.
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

    def _guard_reason(self) -> str:
        return "goalkeeper guard"

    def _kick_reason(
        self,
        kit: "SoccerKit",
        target: Pose2D,
    ) -> str:
        return kit.targeting.kick_reason(target, default="goalkeeper clear")

    def build_subtree(
        self,
        kit: "SoccerKit",
        player_id: int,
    ) -> py_trees.behaviour.Behaviour:
        return build_attack_subtree(
            kit,
            player_id,
            AttackSubtreeConfig(
                target_fn=lambda context: self.target(kit, context),
                kick_target_fn=lambda context: self.kick_target(kit, context),
                wants_kick_fn=lambda context: self.wants_to_kick(kit, context),
                reason_fn=self._guard_reason,
                kick_reason_fn=lambda target: self._kick_reason(kit, target),
                hold_vyaw=0.12,
            ),
        )
