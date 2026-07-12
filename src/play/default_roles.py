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

from ..soccer_framework import BallState, PlayContext, Pose2D, ReadySlot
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
    """Chaser role: chase ball, dribble toward opponent goal, pass to supporter, or shoot.
    
    策略：
    1. 追逐球，抢球
    2. 当球在机器人周围很近时进入带球状态
    3. 带球向对方球门推进
    4. 如果前方较近处出现对方机器人，将球向supporter一侧、+x方向传出
    5. 进入指定区域时射门
    """

    name = "chaser"

    # 带球状态判定阈值（球距离机器人小于此值认为是带球状态）
    _DRIBBLING_THRESHOLD = 0.8
    # 前方对手检测距离（较近处出现对手）
    _OPPONENT_AHEAD_DISTANCE = 2.5
    # 射门区域阈值（球距离对方球门小于此值认为可以射门）
    _SHOT_DISTANCE_THRESHOLD = 4.5
    # 传球距离阈值
    _PASS_DISTANCE = 3.0

    def target(
        self,
        kit: "SoccerKit",
        player_id: int,
        context: PlayContext,
    ) -> Pose2D:
        ball = context.known_ball
        config = kit.config
        
        # 如果球距离机器人很近，认为处于带球状态，目标是对方球门方向
        if self._is_dribbling(kit, player_id, context):
            return self._dribble_target(kit, player_id, context)
        
        # 【优化】当足球距离我方crasher大于1/3个足球场长度时，以最快速度追球
        robot = context.teammates.get(player_id)
        if robot is not None and robot.pose is not None:
            dist_to_ball = math.hypot(robot.pose.x - ball.x, robot.pose.y - ball.y)
            if dist_to_ball > config.field_length / 3:
                # 快速追球：直接朝向球移动，使用更大的偏移量
                kick_theta = math.atan2(ball.y - robot.pose.y, ball.x - robot.pose.x)
                fast_target = kit.motion.approach_target(
                    ball,
                    kick_theta,
                    _CHASER_FAST_APPROACH_OFFSET,
                )
                return self._avoid_teammate_collision(kit, player_id, context, fast_target)
        
        # 否则，追向球
        kt = self.kick_target(kit, player_id, context)
        kick_theta = math.atan2(kt.y - ball.y, kt.x - ball.x)
        
        base_target = kit.motion.approach_target(
            ball,
            kick_theta,
            _CHASER_APPROACH_OFFSET,
        )
        
        # 【优化】避免与队友碰撞：任意两人之间距离不小于1m
        safe_target = self._avoid_teammate_collision(kit, player_id, context, base_target)
        
        # 确保crasher与守门员距离保持在大于1.5m
        safe_target = self._keep_distance_from_goalkeeper(kit, player_id, context, safe_target)
        
        return safe_target
    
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
        dribble_x = ball.x + 0.6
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
                if opponent.pose.x > ball.x and opponent.pose.x - ball.x < self._OPPONENT_AHEAD_DISTANCE:
                    # 如果对手在球的正前方，稍微调整Y方向
                    if abs(opponent.pose.y - ball.y) < 0.6:
                        # 向对手的反方向调整
                        target_y = ball.y + 0.5 if opponent.pose.y > ball.y else ball.y - 0.5
        
        return target_y
    
    def _avoid_teammate_collision(self, kit: "SoccerKit", player_id: int, context: PlayContext, target: Pose2D) -> Pose2D:
        """避免与队友碰撞：任意两人之间距离不小于1m。"""
        robot = context.teammates.get(player_id)
        if robot is None or robot.pose is None:
            return target
        
        min_distance = 1.0  # 最小安全距离
        
        for tid, teammate in context.teammates.items():
            if tid != player_id and teammate.pose is not None:
                dist = math.hypot(robot.pose.x - teammate.pose.x, robot.pose.y - teammate.pose.y)
                
                if dist < min_distance:
                    # 如果距离队友太近，调整目标位置
                    dx = robot.pose.x - teammate.pose.x
                    dy = robot.pose.y - teammate.pose.y
                    dist_norm = math.hypot(dx, dy)
                    
                    if dist_norm > 0.01:
                        # 向远离队友的方向移动
                        offset_x = (dx / dist_norm) * (min_distance - dist)
                        offset_y = (dy / dist_norm) * (min_distance - dist)
                        
                        target = Pose2D(
                            target.x + offset_x,
                            target.y + offset_y,
                            target.theta
                        )
        
        return target
    
    def _keep_distance_from_goalkeeper(self, kit: "SoccerKit", player_id: int, context: PlayContext, target: Pose2D) -> Pose2D:
        """确保crasher与守门员距离保持在大于1.5m。"""
        robot = context.teammates.get(player_id)
        if robot is None or robot.pose is None:
            return target
        
        # 获取守门员ID
        keeper_id = kit.config.goalkeeper_player_id()
        if keeper_id is None:
            return target
        
        # 获取守门员位置
        keeper = context.teammates.get(keeper_id)
        if keeper is None or keeper.pose is None:
            return target
        
        min_distance = 1.5  # crasher与守门员最小距离
        
        # 计算crasher与守门员的距离
        dist = math.hypot(robot.pose.x - keeper.pose.x, robot.pose.y - keeper.pose.y)
        
        if dist < min_distance:
            # 如果距离守门员太近，调整目标位置
            dx = robot.pose.x - keeper.pose.x
            dy = robot.pose.y - keeper.pose.y
            dist_norm = math.hypot(dx, dy)
            
            if dist_norm > 0.01:
                # 向远离守门员的方向移动
                offset_x = (dx / dist_norm) * (min_distance - dist)
                offset_y = (dy / dist_norm) * (min_distance - dist)
                
                target = Pose2D(
                    target.x + offset_x,
                    target.y + offset_y,
                    target.theta
                )
        
        return target

    def kick_target(
        self,
        kit: "SoccerKit",
        player_id: int,
        context: PlayContext,
    ) -> Pose2D:
        """选择踢球目标：优先射门，其次传球给supporter。"""
        ball = context.known_ball
        
        # 1. 如果进入射门区域，射门
        if self._should_shoot(kit, context):
            return self._shoot_target(kit, context)
        
        # 2. 如果前方较近处有对手，传球给supporter（+x方向）
        if self._should_pass(kit, player_id, context):
            pass_target = self._find_pass_target(kit, player_id, context)
            if pass_target is not None:
                return pass_target
        
        # 3. 否则，带球向前推进
        return self._dribble_forward_target(kit, context)
    
    def _should_shoot(self, kit: "SoccerKit", context: PlayContext) -> bool:
        """判断是否应该射门：进入指定区域。"""
        ball = context.known_ball
        goal_x = kit.field.opponent_goal_x()
        
        # 球距离对方球门的距离
        distance_to_goal = math.hypot(goal_x - ball.x, -ball.y)
        
        # 条件：球在进攻区域且距离球门较近
        in_attack_area = ball.x > 0
        close_to_goal = distance_to_goal < self._SHOT_DISTANCE_THRESHOLD
        
        return in_attack_area and close_to_goal
    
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
        """判断是否应该传球：前方较近处出现对方机器人。"""
        ball = context.known_ball
        
        # 检查前方是否有对手
        for opponent in context.opponents.values():
            if opponent.pose is not None:
                # 对手在球的前方（x方向）且距离很近
                if opponent.pose.x > ball.x and opponent.pose.x - ball.x < self._OPPONENT_AHEAD_DISTANCE:
                    # 对手在球的附近（y方向）
                    if abs(opponent.pose.y - ball.y) < 1.5:
                        return True
        
        return False
    
    def _find_pass_target(self, kit: "SoccerKit", player_id: int, context: PlayContext) -> Pose2D | None:
        """寻找最佳传球目标：向supporter侧偏移30°方向传球，尽量传向+x方向。"""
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
        
        # 计算向+x方向的基准角度
        base_angle = 0.0  # +x方向
        
        # 计算球到supporter的方向
        dx_supporter = supporter_pose.x - ball.x
        dy_supporter = supporter_pose.y - ball.y
        
        # 判断supporter在球的哪一侧（上侧或下侧）
        if dy_supporter > 0:
            # supporter在球的上侧，向上偏移30°
            pass_angle = base_angle + math.radians(30)
        else:
            # supporter在球的下侧，向下偏移30°
            pass_angle = base_angle - math.radians(30)
        
        # 计算传球目标位置（距离球3.0m）
        pass_distance = 3.0
        pass_x = ball.x + math.cos(pass_angle) * pass_distance
        pass_y = ball.y + math.sin(pass_angle) * pass_distance
        
        # 限制在场地范围内
        pass_x = max(-config.field_length / 2 + 1.0, min(config.field_length / 2 - 1.0, pass_x))
        pass_y = max(-config.field_width / 2 + 0.5, min(config.field_width / 2 - 0.5, pass_y))
        
        # 检查传球通道是否清晰
        obstacles = kit.motion._obstacles.opponent_obstacles(context)
        lane_score = kit.targeting.lane_clear_score(
            ball.x, ball.y,
            pass_x, pass_y,
            obstacles
        )
        
        if lane_score >= 0.35:
            return Pose2D(pass_x, pass_y, 0.0)
        
        # 如果通道不清晰，尝试调整角度
        for offset in [-math.radians(15), math.radians(15)]:
            adjusted_angle = pass_angle + offset
            adjusted_x = ball.x + math.cos(adjusted_angle) * pass_distance
            adjusted_y = ball.y + math.sin(adjusted_angle) * pass_distance
            
            adjusted_x = max(-config.field_length / 2 + 1.0, min(config.field_length / 2 - 1.0, adjusted_x))
            adjusted_y = max(-config.field_width / 2 + 0.5, min(config.field_width / 2 - 0.5, adjusted_y))
            
            lane_score = kit.targeting.lane_clear_score(
                ball.x, ball.y,
                adjusted_x, adjusted_y,
                obstacles
            )
            
            if lane_score >= 0.35:
                return Pose2D(adjusted_x, adjusted_y, 0.0)
        
        return None
    
    def _dribble_forward_target(self, kit: "SoccerKit", context: PlayContext) -> Pose2D:
        """带球向前推进的目标：向对方球门方向，增加带球深度。"""
        ball = context.known_ball
        goal_x = kit.field.opponent_goal_x()
        
        # 向对方球门方向推进
        dx = goal_x - ball.x
        dy = -ball.y
        dist = math.hypot(dx, dy)
        
        if dist < 0.1:
            return Pose2D(goal_x, 0.0, kit.field.attack_theta())
        
        # 【优化】增加带球推进深度，从3.0m增加到5.0m，让chaser更深入对方半场
        advance_dist = 5.0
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
    4. 根据判定当球距离supporter比距离chaser更近的时候，两者身份会互换（由playbook处理）
    5. 如果都离球较远，则加速跑动前去接球
    """

    name = "supporter"

    # 支援距离（距离chaser的距离）
    _SUPPORT_DISTANCE = 3.0
    # 接球距离阈值（球距离supporter小于此值认为需要上前接球）
    _RECEIVE_THRESHOLD = 2.0

    def target(
        self,
        kit: "SoccerKit",
        player_id: int,
        context: PlayContext,
    ) -> Pose2D:
        ball = context.known_ball
        
        # 找到当前的 chaser
        chaser_pose, chaser_id = self._find_chaser(kit, player_id, context)
        
        # 如果没有找到chaser，使用默认支援位置
        if chaser_pose is None:
            base_target = kit.targeting.support_target(
                player_id,
                context,
                kit.is_player_allowed,
            )
            return self._avoid_teammate_collision(kit, player_id, context, base_target)
        
        # 检查是否需要上前接球（球距离supporter很近）
        robot = context.teammates.get(player_id)
        if robot is not None and robot.pose is not None:
            dist_to_ball = math.hypot(robot.pose.x - ball.x, robot.pose.y - ball.y)
            
            # 如果球距离supporter很近，上前接球
            if dist_to_ball < self._RECEIVE_THRESHOLD:
                return self._receive_ball_target(kit, player_id, context)
            
            # 如果球距离supporter比距离chaser更近，准备接球（角色互换由playbook处理）
            chaser_dist_to_ball = math.hypot(chaser_pose.x - ball.x, chaser_pose.y - ball.y)
            if dist_to_ball < chaser_dist_to_ball:
                return self._receive_ball_target(kit, player_id, context)
        
        # 否则，保持支援位置：距离chaser几米，连线与球门垂直
        # 不管球距离多远，supporter只需要跟上chaser即可
        base_target = self._support_position(kit, player_id, context, chaser_pose)
        safe_target = self._avoid_teammate_collision(kit, player_id, context, base_target)
        
        return safe_target
    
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
        
        【优化】确保supporter和chaser在x方向上的距离差异不超过2m。
        如果差异过大，supporter加速向chaser同x坐标方向移动。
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
        
        # 【优化】检查supporter当前位置与chaser在x方向的距离差异
        robot = context.teammates.get(player_id)
        max_x_diff = 2.0  # x方向最大距离差异
        if robot is not None and robot.pose is not None:
            x_diff = abs(robot.pose.x - chaser_pose.x)
            if x_diff > max_x_diff:
                # 如果x方向距离差异过大，让supporter向chaser同x坐标方向移动
                # 目标x坐标接近chaser的x坐标
                support_x = chaser_pose.x
        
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
        
        base_target = kit.motion.approach_target(
            ball,
            kick_theta,
            _CHASER_APPROACH_OFFSET,
        )
        
        return self._avoid_teammate_collision(kit, player_id, context, base_target)
    
    def _avoid_teammate_collision(self, kit: "SoccerKit", player_id: int, context: PlayContext, target: Pose2D) -> Pose2D:
        """避免与队友碰撞：任意两人之间距离不小于1m。"""
        robot = context.teammates.get(player_id)
        if robot is None or robot.pose is None:
            return target
        
        min_distance = 1.0  # 最小安全距离
        
        for tid, teammate in context.teammates.items():
            if tid != player_id and teammate.pose is not None:
                dist = math.hypot(robot.pose.x - teammate.pose.x, robot.pose.y - teammate.pose.y)
                
                if dist < min_distance:
                    # 如果距离队友太近，调整目标位置
                    dx = robot.pose.x - teammate.pose.x
                    dy = robot.pose.y - teammate.pose.y
                    dist_norm = math.hypot(dx, dy)
                    
                    if dist_norm > 0.01:
                        # 向远离队友的方向移动
                        offset_x = (dx / dist_norm) * (min_distance - dist)
                        offset_y = (dy / dist_norm) * (min_distance - dist)
                        
                        target = Pose2D(
                            target.x + offset_x,
                            target.y + offset_y,
                            target.theta
                        )
        
        return target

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
    
    策略：
    1. 守门状态：当守门员到球门的距离小于球到球门的距离时
       - 朝向限制为+x方向，上下偏移15°
       - y轴活动区域限制在球门框范围内
       - 当守门员与球门x轴方向距离变大时，y轴活动范围线性增加
       - 增量为2*tan(15°)*deltax，不超过最大活动范围
    
    2. 自由活动状态：当守门员到球门的距离大于球到球门的距离时
       - x轴活动范围缩小为原来的1/2
       - 策略与现有代码一致
    
    3. 返回守门状态：当球在x轴上的范围大于2/3守门员的x方向活动范围时
    """

    name = "goalkeeper"

    # Approach alignment distance for goalkeeper challenges, tighter than the chaser, in meters.
    _APPROACH_OFFSET = 0.22
    
    # 守门状态朝向限制（上下偏移15°）
    _GUARD_ANGLE_LIMIT = math.radians(15)
    # 自由活动状态x轴范围缩小比例（缩小一半）
    _FREE_X_SCALE = 0.125
    # 返回守门状态的球位置阈值（2/3活动范围）
    _RETURN_GUARD_THRESHOLD = 2.0 / 3.0

    def target(
        self,
        kit: "SoccerKit",
        context: PlayContext,
    ) -> Pose2D:
        ball = context.known_ball
        config = kit.config
        goal_x = kit.field.own_goal_x()
        
        # 计算守门员到球门的距离和球到球门的距离
        keeper_id = config.goalkeeper_player_id()
        if keeper_id is None:
            return self._default_goalkeeper_target(kit, context)
        robot = context.teammates.get(keeper_id)
        if robot is None or robot.pose is None:
            # 如果没有守门员位置信息，使用默认逻辑
            if self.wants_to_kick(kit, context):
                kt = self.kick_target(kit, context)
                kick_theta = math.atan2(kt.y - ball.y, kt.x - ball.x)
                return kit.motion.approach_target(
                    ball,
                    kick_theta,
                    self._APPROACH_OFFSET,
                )
            return self._default_goalkeeper_target(kit, context)
        
        keeper_dist_to_goal = abs(robot.pose.x - goal_x)
        ball_dist_to_goal = abs(ball.x - goal_x)
        
        # 判断是否处于守门状态
        in_guard_state = keeper_dist_to_goal < ball_dist_to_goal
        
        # 如果球在x轴上的范围大于2/3守门员的x方向活动范围，返回守门状态
        max_keeper_x_range = config.field_length * 0.3  # 假设守门员最大x活动范围
        if abs(ball.x - goal_x) > max_keeper_x_range * self._RETURN_GUARD_THRESHOLD:
            in_guard_state = True
        
        if in_guard_state:
            # 守门状态：限制朝向和活动范围
            return self._guard_state_target(kit, context, robot.pose)
        else:
            # 自由活动状态：x轴范围缩小为原来的1/2
            return self._free_state_target(kit, context)
    

    def _default_goalkeeper_target(self, kit: "SoccerKit", context: PlayContext) -> Pose2D:
        """默认守门员目标：当无法获取守门员位置信息时使用。"""
        ball = context.known_ball
        config = kit.config
        goal_x = kit.field.own_goal_x()
        
        # 站在球门前方，跟随球的Y位置
        guard_x = goal_x + config.goal_area_length + 0.30
        guard_y = ball.y * 0.5
        half_goal_width = config.goal_width / 2.0
        guard_y = max(-half_goal_width, min(half_goal_width, guard_y))
        
        return Pose2D(guard_x, guard_y, 0.0)

    def _guard_state_target(self, kit: "SoccerKit", context: PlayContext, keeper_pose: Pose2D) -> Pose2D:
        """守门状态目标：限制朝向和活动范围。"""
        ball = context.known_ball
        config = kit.config
        goal_x = kit.field.own_goal_x()
        
        # 计算deltax：守门员与球门x轴方向的距离
        deltax = abs(keeper_pose.x - goal_x)
        
        # y轴活动范围：基础为球门宽度，增量为2*tan(15°)*deltax
        half_goal_width = config.goal_width / 2.0
        y_range_increment = 2 * math.tan(self._GUARD_ANGLE_LIMIT) * deltax
        max_y = min(half_goal_width + y_range_increment, config.field_width / 4.0)
        
        # Y方向跟随球，但限制在计算出的范围内
        guard_y = ball.y * 0.5
        guard_y = max(-max_y, min(max_y, guard_y))
        
        # X方向：保持在球门前方
        guard_x = goal_x + config.goal_area_length + 0.30
        
        # 朝向限制：+x方向，上下偏移15°
        target_theta = self._clamp_guard_theta(kit, ball, guard_x, guard_y)
        
        return Pose2D(guard_x, guard_y, target_theta)
    
    def _clamp_guard_theta(self, kit: "SoccerKit", ball: BallState, guard_x: float, guard_y: float) -> float:
        """限制守门状态的朝向：+x方向，上下偏移15°。"""
        # 计算球方向的角度
        ball_theta = math.atan2(ball.y - guard_y, ball.x - guard_x)
        
        # 限制在+x方向±15°范围内
        clamped_theta = max(
            -self._GUARD_ANGLE_LIMIT,
            min(self._GUARD_ANGLE_LIMIT, ball_theta)
        )
        
        return clamped_theta
    
    def _free_state_target(self, kit: "SoccerKit", context: PlayContext) -> Pose2D:
        """自由活动状态目标：站在球和球门连线上，面朝球。
        
        规则：
        1. 守门员站在球和球门的连线上
        2. 面朝球
        3. 守门员和球门距离不小于球门与球的距离的2/3
        4. x轴范围缩小为原来的1/2
        """
        ball = context.known_ball
        config = kit.config
        goal_x = kit.field.own_goal_x()
        goal_y = 0.0  # 球门中心y坐标
        
        # 计算球到球门的距离
        ball_dist_to_goal = math.hypot(ball.x - goal_x, ball.y - goal_y)
        
        # 守门员和球门距离不小于球距离球门的2/3
        min_keeper_dist_to_goal = ball_dist_to_goal * (2.0 / 3.0)
        
        # 计算球和球门的连线方向
        dx = ball.x - goal_x
        dy = ball.y - goal_y
        
        if ball_dist_to_goal < 0.1:
            # 球在球门附近，守门员保持在球门前方
            keeper_x = goal_x + config.goal_area_length + 0.30
            keeper_y = 0.0
        else:
            # 站在球和球门连线上，距离球门至少为min_keeper_dist_to_goal
            keeper_x = goal_x + (dx / ball_dist_to_goal) * min_keeper_dist_to_goal
            keeper_y = goal_y + (dy / ball_dist_to_goal) * min_keeper_dist_to_goal
        
        # x轴范围缩小为原来的1/2
        max_x_offset = (config.field_length * 0.3) * self._FREE_X_SCALE
        keeper_x = max(
            goal_x - max_x_offset,
            min(goal_x + max_x_offset, keeper_x)
        )
        
        # Y方向限制在场地范围内
        keeper_y = max(-config.field_width / 4.0, min(config.field_width / 4.0, keeper_y))
        
        # 面朝球
        face_ball_theta = math.atan2(ball.y - keeper_y, ball.x - keeper_x)
        
        return Pose2D(keeper_x, keeper_y, face_ball_theta)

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
        
        # 【优化】球在守门员身前很近时，立即踢球
        ball_near_keeper = self._ball_near_goalkeeper(kit, context)
        
        return in_defensive_area or near_goal or ball_near_keeper
    
    def _ball_near_goalkeeper(self, kit: "SoccerKit", context: PlayContext) -> bool:
        """判断球是否在守门员身前很近的位置。
        
        当球距离守门员很近时，守门员应该立即把球踢出去，避免球被对手抢走。
        """
        ball = context.known_ball
        config = kit.config
        
        keeper_id = config.goalkeeper_player_id()
        if keeper_id is None:
            return False
        robot = context.teammates.get(keeper_id)
        if robot is None or robot.pose is None:
            return False
        
        # 计算球到守门员的距离
        dist_to_keeper = math.hypot(ball.x - robot.pose.x, ball.y - robot.pose.y)
        
        # 判断球是否在守门员身前（+x方向）
        ball_in_front = ball.x > robot.pose.x
        
        # 球在身前且距离很近时，应该踢球
        return ball_in_front and dist_to_keeper < 1.2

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
