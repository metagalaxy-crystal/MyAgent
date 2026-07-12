"""Support-position targets plus teammate-spacing pushout.

SafetyGuards ensure PLAY support targets only run with fresh ball and
GameController data; support then stays behind the ball by ``support_depth_m``
and ``support_lateral_m`` and pushes away from teammates to avoid stacking.
"""

from __future__ import annotations

import math

from ...soccer_framework import (
    Pose2D,
    SoccerConfig,
    PlayContext,
)
from ..geometry import clamp
from ..geometry import TeamFieldFrame
from .attack import PlayerAllowed


__all__ = ["support_target"]


def support_target(
    config: SoccerConfig,
    field: TeamFieldFrame,
    player_id: int,
    context: PlayContext,
    is_player_allowed: PlayerAllowed,
) -> Pose2D:
    """Compute this tick's supporter target Pose2D.

    Stay behind the ball by ``support_depth_m`` and laterally split by player_id parity, clamped to our half.
    Pushout: use :func:`_spaced_support_target` to avoid overlapping other supporters.
    
    【优化】动态支援位置计算：
    1. 根据球的位置调整支援深度：球在进攻区域时，支援者更靠前
    2. 根据球位置调整横向位置：确保形成三角形配合
    3. 进攻区域时，支援者移动到传球接应位置
    """

    ball = context.known_ball
    
    # 根据球的位置动态调整支援策略
    if ball.x > 0:
        # 【优化1】球在进攻区域（对方半场）：支援者更靠前，准备接应传球
        depth = config.strategy.support_depth_m * 0.6
        lateral = config.strategy.support_lateral_m * 1.2
    elif ball.x > -config.field_length * 0.2:
        # 【优化2】球在中场区域：中等支援深度
        depth = config.strategy.support_depth_m * 0.8
        lateral = config.strategy.support_lateral_m * 1.0
    else:
        # 球在防守区域：标准支援深度
        depth = config.strategy.support_depth_m
        lateral = config.strategy.support_lateral_m
    
    side = 1.0 if player_id % 2 == 0 else -1.0
    lateral_offset = lateral * side
    
    # 【优化3】进攻区域时，调整支援位置到传球路线上
    if ball.x > config.field_length * 0.1:
        # 计算传球接应位置：在球和对方球门连线的侧前方
        goal_x = field.opponent_goal_x()
        dx = goal_x - ball.x
        dy = -ball.y  # 向球门中心方向
        dist = math.hypot(dx, dy)
        
        if dist > 0.5:
            # 在球前方约2.5m处找接应点
            support_x = ball.x + (dx / dist) * 2.5 + lateral_offset * 0.3
            support_y = ball.y + (dy / dist) * 2.5 + lateral_offset
            
            # 限制在场地范围内
            support_x = field.own_half_x(support_x, margin=0.35)
            support_y = clamp(
                support_y,
                -config.field_width / 2.0 + 0.45,
                config.field_width / 2.0 - 0.45,
            )
        else:
            # 球已经在球门附近，支援者退到后方
            support_x = ball.x - depth
            support_y = ball.y + lateral_offset
            support_x = field.own_half_x(support_x, margin=0.35)
            support_y = clamp(
                support_y,
                -config.field_width / 2.0 + 0.45,
                config.field_width / 2.0 - 0.45,
            )
    else:
        # 防守区域：标准支援位置
        support_x = ball.x - depth
        support_x = field.own_half_x(support_x, margin=0.35)
        support_y = clamp(
            ball.y + lateral_offset,
            -config.field_width / 2.0 + 0.45,
            config.field_width / 2.0 - 0.45,
        )
    
    target = field.clamp_inside_field(
        Pose2D(support_x, support_y, field.face_ball_theta(support_x, support_y, ball))
    )
    return _spaced_support_target(
        config,
        field,
        player_id,
        context,
        target,
        is_player_allowed,
    )


# Teammate spacing pushout


def _spaced_support_target(
    config: SoccerConfig,
    field: TeamFieldFrame,
    player_id: int,
    context: PlayContext,
    target: Pose2D,
    is_player_allowed: PlayerAllowed,
) -> Pose2D:
    """If target is closer than min_spacing to the nearest teammate, push it along "teammate -> target" out to ``min_spacing``.

    Steps:
    1. Find the nearest legal teammate.
    2. If distance is large enough, do nothing.
    3. Otherwise scale the "teammate -> target" unit vector to min_spacing.
    4. Clamp inside the field and finally face the ball.

    Degenerate case: when target almost overlaps the teammate, no direction can
    be scaled, so fall back to ``lane_sign`` based on which side of the ball target
    is on; if target is exactly on the ball, split by player_id parity.

    In extreme corners with teammate pressure, clamping can make the final target
    slightly closer than min_spacing. With at most three teammates this is rare; if
    strict final distance is needed, iterate once more after clamping.
    """

    min_spacing = config.strategy.support_min_spacing_m
    if min_spacing <= 0.0:
        return target

    ball = context.known_ball
    game = context.known_game
    teammate_poses = tuple(
        robot.pose
        for teammate_id, robot in context.teammates.items()
        if teammate_id != player_id
        and robot.pose is not None
        and is_player_allowed(game, teammate_id)
    )
    if not teammate_poses:
        return target

    closest = min(
        teammate_poses,
        key=lambda pose: math.hypot(pose.x - target.x, pose.y - target.y),
    )
    dx = target.x - closest.x
    dy = target.y - closest.y
    distance = math.hypot(dx, dy)
    if distance >= min_spacing:
        return target

    if distance <= 1e-6:
        # Target overlaps the nearest teammate; use the original lane_sign fallback direction.
        lane_sign = 1.0 if target.y >= ball.y else -1.0
        if abs(target.y - ball.y) < 1e-6:
            lane_sign = 1.0 if player_id % 2 == 0 else -1.0
        dx, dy = 0.0, lane_sign
        distance = 1.0

    scale = min_spacing / distance
    pushed = field.clamp_inside_field(
        Pose2D(
            closest.x + dx * scale,
            closest.y + dy * scale,
            target.theta,
        )
    )
    return Pose2D(
        pushed.x,
        pushed.y,
        field.face_ball_theta(pushed.x, pushed.y, ball),
    )
