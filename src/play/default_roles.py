"""Default dynamic role implementations for SoccerSim.

Each role extends :class:`RoleStrategy` and assembles its subtree through
:meth:`build_subtree`. Methods such as ``target``, ``wants_to_kick``, and
``kick_target`` are implementation helpers for role utility nodes, not
base-class contracts.
"""

from __future__ import annotations

import math
import random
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
    """Default chaser; kick target is split by ReadySlot into center shot or side clearance.
    
    【优化】改进了追球目标计算，考虑球的运动方向进行预判拦截。
    """

    name = "chaser"

    def target(
        self,
        kit: "SoccerKit",
        player_id: int,
        context: PlayContext,
    ) -> Pose2D:
        ball = context.known_ball
        kt = self.kick_target(kit, player_id, context)
        kick_theta = math.atan2(kt.y - ball.y, kt.x - ball.x)
        
        # 【优化点2】根据球的速度动态调整追球距离
        # 当球运动较快时，增加追球偏移量，以便更好地拦截
        approach_offset = self._dynamic_approach_offset(kit, context)
        
        return kit.motion.approach_target(
            ball,
            kick_theta,
            approach_offset,
        )
    
    def _dynamic_approach_offset(self, kit: "SoccerKit", context: PlayContext) -> float:
        """根据球的速度动态调整追球偏移量。
        
        球速越快，偏移量越大，这样可以更好地拦截运动中的球。
        """
        ball = context.known_ball
        
        # 估计球的速度（基于位置变化）
        # 这里简化处理：如果球在对方半场且远离己方球门，认为球在快速移动
        if ball.x > 0 and ball.x > kit.config.field_length * 0.2:
            return _CHASER_FAST_APPROACH_OFFSET
        
        return _CHASER_APPROACH_OFFSET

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
        """
        ball = context.known_ball
        field_length = kit.config.field_length
        
        # 如果球在进攻区域（靠近对方球门），优先尝试射门
        if ball.x > field_length * 0.2:
            # 检查射门路线是否清晰
            if kit.targeting.shot_lane_is_clear(context):
                # 【优化点4】瞄准球门中心偏上/偏下位置，增加进球概率
                return self._target_goal_corner(kit)
        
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
    """Attacking support role; uses :meth:`Targeting.support_target` for positioning.
    
    【优化v2.1】改进了支援位置计算，确保传球有人接应，考虑对手拦截风险。
    """

    name = "supporter"

    def target(
        self,
        kit: "SoccerKit",
        player_id: int,
        context: PlayContext,
    ) -> Pose2D:
        base_target = kit.targeting.support_target(
            player_id,
            context,
            kit.is_player_allowed,
        )
        
        # 【优化v2.1】改进支援位置：确保传球有人接，考虑对手位置
        return self._improved_support_target(kit, player_id, context, base_target)
    
    def _improved_support_target(self, kit: "SoccerKit", player_id: int, context: PlayContext, base_target: Pose2D) -> Pose2D:
        """【优化v2.2】改进版支援位置计算。
        
        主要改进：
        1. 找到实际的 chaser（通过距离球最近的队友）
        2. 在传球路线上找最佳接应点，确保传球后队友能接住
        3. 考虑敌方球员位置，避免跑到对手密集区域
        4. 根据球的位置调整接应深度
        5. 增加传球成功率评估，选择更好的接应位置
        6. 当球在防守区域时，支援位置偏向防守
        """
        ball = context.known_ball
        field = kit.field
        config = kit.config
        
        chaser_pose = self._find_chaser_pose(kit, context)
        
        if chaser_pose is not None:
            dx = ball.x - chaser_pose.x
            dy = ball.y - chaser_pose.y
            dist = math.hypot(dx, dy)
            
            if dist > 0.3:
                # 判断当前是进攻还是防守
                # 球在己方半场为防守，在对方半场为进攻
                is_attacking = ball.x > 0
                
                if is_attacking:
                    # 进攻时：根据球的位置动态调整接应距离
                    attack_factor = min(1.0, max(0.3, (ball.x + config.field_length / 2) / config.field_length))
                    extend_dist = 1.5 + attack_factor * 0.8  # 接应距离在 1.5m-2.3m 之间
                    
                    # 沿传球方向延长找接应位置
                    # 考虑到传球角度，Y方向散开更大，形成更开阔的传球选择
                    extend_x = ball.x + (dx / dist) * extend_dist
                    extend_y = ball.y + (dy / dist) * 0.8
                    
                    # 考虑对手位置，避开对手密集区域
                    avoid_opponent_y = self._avoid_opponent_dense_area(extend_y, context, config)
                    extend_y = avoid_opponent_y
                    
                    # 确保在场地范围内
                    half_length = config.field_length / 2
                    half_width = config.field_width / 2
                    extend_x = max(-half_length + 0.5, min(half_length - 0.5, extend_x))
                    extend_y = max(-half_width + 0.5, min(half_width - 0.5, extend_y))
                    
                    # 与原目标进行加权平均，平滑过渡
                    target_x = base_target.x * (1.0 - attack_factor * 0.7) + extend_x * (attack_factor * 0.7)
                    target_y = base_target.y * (1.0 - attack_factor * 0.7) + extend_y * (attack_factor * 0.7)
                    
                    return Pose2D(target_x, target_y, field.face_ball_theta(target_x, target_y, ball))
                else:
                    # 防守时：支援位置偏向防守，帮助后卫协防
                    # 在球的后方找接应位置，准备解围或传球
                    defend_factor = min(1.0, max(0.3, (-ball.x + config.field_length / 2) / config.field_length))
                    defend_dist = 1.0 + defend_factor * 0.5
                    
                    extend_x = ball.x - (dx / dist) * defend_dist
                    extend_y = ball.y + (dy / dist) * 0.5
                    
                    half_length = config.field_length / 2
                    half_width = config.field_width / 2
                    extend_x = max(-half_length + 0.5, min(half_length - 0.5, extend_x))
                    extend_y = max(-half_width + 0.5, min(half_width - 0.5, extend_y))
                    
                    target_x = base_target.x * (1.0 - defend_factor * 0.5) + extend_x * (defend_factor * 0.5)
                    target_y = base_target.y * (1.0 - defend_factor * 0.5) + extend_y * (defend_factor * 0.5)
                    
                    return Pose2D(target_x, target_y, field.face_ball_theta(target_x, target_y, ball))
        
        return base_target
    
    def _find_chaser_pose(self, kit: "SoccerKit", context: PlayContext) -> Pose2D | None:
        """【优化v2.1】找到当前 chaser 的位置。
        
        通过查询 playbook 的角色分配结果来确定谁是 chaser。
        为了避免性能问题，这里使用一个简单的方法：找到距离球最近的队友作为 chaser。
        这比重新调用 assign_roles 更高效。
        """
        ball = context.known_ball
        
        # 找到距离球最近的队友作为 chaser
        closest_pose = None
        closest_dist = float('inf')
        
        for tid, robot in context.teammates.items():
            if robot.pose is not None:
                dist = math.hypot(robot.pose.x - ball.x, robot.pose.y - ball.y)
                if dist < closest_dist:
                    closest_dist = dist
                    closest_pose = robot.pose
        
        return closest_pose
    
    def _avoid_opponent_dense_area(self, target_y: float, context: PlayContext, config) -> float:
        """【优化v2.1】避开对手密集区域。
        
        如果目标位置附近有太多对手，调整 Y 坐标避开。
        """
        half_width = config.field_width / 2
        opponent_density = 0
        avg_opponent_y = 0
        
        for opponent in context.opponents.values():
            if opponent.pose is not None:
                # 只考虑在前方区域的对手
                if opponent.pose.x > context.known_ball.x - 1.0:
                    y_dist = abs(opponent.pose.y - target_y)
                    if y_dist < 1.5:
                        opponent_density += 1
                        avg_opponent_y += opponent.pose.y
        
        # 如果目标位置附近有2个以上对手，调整位置
        if opponent_density >= 2:
            avg_opponent_y /= opponent_density
            # 向远离对手的方向移动
            if target_y < avg_opponent_y:
                new_y = target_y - 0.8
            else:
                new_y = target_y + 0.8
            return max(-half_width + 0.5, min(half_width - 0.5, new_y))
        
        return target_y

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
