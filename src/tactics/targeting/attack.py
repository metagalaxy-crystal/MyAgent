"""Chase/kick decisions and pass scoring.

Callers first use :mod:`predicates` to rule out sideline/recovery cases, then use
this module to choose this tick's kick target:

center view: pass, then shoot, then dribble
side view: pass if possible, otherwise clear, without shooting
choose best passing teammate by score
generic lane-obstacle score
"""

from __future__ import annotations

import math
from collections.abc import Callable

from ...soccer_framework import (
    BallState,
    GameControlState,
    Pose2D,
    SetPlay,
    SoccerConfig,
    PlayContext,
)
from ..geometry import clamp
from ..navigation import Obstacle, ObstacleCollector
from ..geometry import TeamFieldFrame
from . import recovery
from .predicates import ball_near_sideline


__all__ = [
    "PlayerAllowed",
    "best_pass_target",
    "dribble_target",
    "kick_reason",
    "lane_clear_score",
    "select_clear_or_pass_target",
    "select_kick_target",
    "shot_lane_is_clear",
    "should_make_restart_touch",
]


# Shared with upper layers: test whether a teammate can legally join tactics, excluding penalized/substitute players.
PlayerAllowed = Callable[[GameControlState, int], bool]


# Top-level selection


def select_kick_target(
    config: SoccerConfig,
    field: TeamFieldFrame,
    obstacles: ObstacleCollector,
    player_id: int,
    context: PlayContext,
    is_player_allowed: PlayerAllowed,
) -> Pose2D:
    """【优化v2.1】Decide this tick's aim target for a center chaser.

    Decision order: sideline recovery, restart touch, best pass, clear shot lane,
    and finally dribble forward.
    
    改进：增加对手位置检测，选择更安全的踢球方向。
    """

    ball = context.known_ball
    if ball_near_sideline(config, ball):
        return recovery.sideline_recovery_target(config, field, ball)

    game = context.known_game
    if should_make_restart_touch(config, game):
        teammate = best_pass_target(
            config, obstacles,
            player_id, context, is_player_allowed,
        )
        if teammate is not None:
            return Pose2D(teammate.x, teammate.y, 0.0)
        return dribble_target(config, field, ball)

    teammate = best_pass_target(
        config, obstacles,
        player_id, context, is_player_allowed,
    )
    if teammate is not None:
        return Pose2D(teammate.x, teammate.y, 0.0)

    if shot_lane_is_clear(config, field, obstacles, context):
        # 【优化v2.1】根据对手位置选择射门方向
        return _select_safe_shot_target(config, field, context)
    return dribble_target(config, field, ball)


def _select_safe_shot_target(config: SoccerConfig, field: TeamFieldFrame, context: PlayContext) -> Pose2D:
    """【优化v2.2】选择更安全的射门目标。
    
    根据敌方守门员的位置选择球门角落，增加进球概率。
    如果球门被封堵，则选择传球或带球。
    同时考虑球到球门的距离，确保射门力度合适。
    """
    ball = context.known_ball
    goal_x = field.opponent_goal_x()
    goal_y = 0.0
    goal_width = config.goal_width
    
    # 找到敌方守门员的位置（距离敌方球门最近的对手）
    keeper_y = 0.0
    keeper_found = False
    min_dist_to_goal = float('inf')
    
    for opponent in context.opponents.values():
        if opponent.pose is not None:
            dist_to_goal = math.hypot(opponent.pose.x - goal_x, opponent.pose.y - goal_y)
            if dist_to_goal < min_dist_to_goal:
                min_dist_to_goal = dist_to_goal
                keeper_y = opponent.pose.y
                keeper_found = True
    
    if keeper_found:
        # 守门员在球门中心偏上，瞄准左下角；反之瞄准右下角
        # 增加偏移量，更靠近球门边缘，提高进球概率
        if keeper_y > 0:
            target_y = -goal_width / 2.5
        else:
            target_y = goal_width / 2.5
    else:
        target_y = 0.0
    
    # 检查射门路线是否被其他对手阻挡
    blocked = False
    for opponent in context.opponents.values():
        if opponent.pose is not None:
            dist_to_lane = _distance_to_line_segment(
                opponent.pose.x, opponent.pose.y,
                ball.x, ball.y,
                goal_x, target_y
            )
            if dist_to_lane < 0.5:
                blocked = True
                break
    
    if blocked:
        # 尝试另一个角落
        target_y = -target_y
        
        # 再次检查
        for opponent in context.opponents.values():
            if opponent.pose is not None:
                dist_to_lane = _distance_to_line_segment(
                    opponent.pose.x, opponent.pose.y,
                    ball.x, ball.y,
                    goal_x, target_y
                )
                if dist_to_lane < 0.5:
                    # 两个角落都被阻挡，瞄准球门中心附近
                    target_y = 0.0
                    break
    
    return Pose2D(goal_x, target_y, 0.0)


def select_clear_or_pass_target(
    config: SoccerConfig,
    field: TeamFieldFrame,
    obstacles: ObstacleCollector,
    player_id: int,
    context: PlayContext,
    is_player_allowed: PlayerAllowed,
) -> Pose2D:
    """Side-lane view: pass if possible, otherwise clear toward the opponent goal without shooting or dribbling.

    Side chasers prefer clearing toward the middle rather than dribbling along the sideline into pressure.
    """

    ball = context.known_ball
    if ball_near_sideline(config, ball):
        return recovery.sideline_recovery_target(config, field, ball)

    teammate = best_pass_target(
        config, obstacles,
        player_id, context, is_player_allowed,
    )
    if teammate is not None:
        return Pose2D(teammate.x, teammate.y, 0.0)
    return Pose2D(field.opponent_goal_x(), 0.0, 0.0)


# Restart touch


def should_make_restart_touch(
    config: SoccerConfig,
    game: GameControlState,
) -> bool:
    """Whether our team should actively touch the ball on restart: kickoff, throw-in, or indirect free kick."""

    return game.is_kickoff_for_team(config.team_id) or (
        game.is_restart_for_team(config.team_id)
        and game.set_play in {SetPlay.THROW_IN, SetPlay.INDIRECT_FREE_KICK}
    )


# Pass scoring


def best_pass_target(
    config: SoccerConfig,
    obstacles: ObstacleCollector,
    player_id: int,
    context: PlayContext,
    is_player_allowed: PlayerAllowed,
) -> Pose2D | None:
    """【优化v2.1】Select this tick's best legal passing target; return ``None`` when no candidate qualifies.

    Score weights are lane clearance 0.55, forward gain 0.30, center pull 0.15,
    minus distance penalty. Candidates below ``pass_min_score`` are discarded.
    
    改进：增加对手拦截风险评估，优先选择对手少的方向传球。
    """

    if not config.strategy.pass_enabled:
        return None
    ball = context.known_ball
    game = context.known_game
    candidates: list[tuple[float, Pose2D]] = []
    for teammate_id, robot in context.teammates.items():
        if teammate_id == player_id or robot.pose is None:
            continue
        if not is_player_allowed(game, teammate_id):
            continue
        forward_gain = robot.pose.x - ball.x
        if forward_gain < config.strategy.pass_min_forward_m:
            continue
        
        # 【优化v2.1】增加对手拦截风险评估
        opponent_risk = _calculate_pass_interception_risk(
            config, ball, robot.pose, context.opponents
        )
        
        lane_score = lane_clear_score(
            config,
            ball.x,
            ball.y,
            robot.pose.x,
            robot.pose.y,
            obstacles.opponent_obstacles(context),
        )
        
        # 【优化v2.1】考虑对手风险后调整路线评分
        lane_score = lane_score * (1.0 - opponent_risk * 0.3)
        
        distance = math.hypot(robot.pose.x - ball.x, robot.pose.y - ball.y)
        field_score = clamp(
            forward_gain / max(1.0, config.field_length),
            0.0,
            1.0,
        )
        center_score = 1.0 - clamp(
            abs(robot.pose.y) / (config.field_width / 2.0),
            0.0,
            1.0,
        )
        
        # 【优化v2.1】调整评分权重，降低距离惩罚，增加传球机会
        score = 0.50 * lane_score + 0.30 * field_score + 0.15 * center_score
        score -= clamp(distance / 15.0, 0.0, 0.20)  # 降低距离惩罚
        
        if score >= config.strategy.pass_min_score:
            candidates.append((score, robot.pose))
    if not candidates:
        return None
    return max(candidates, key=lambda item: item[0])[1]


def _calculate_pass_interception_risk(
    config: SoccerConfig,
    ball: BallState,
    target_pose: Pose2D,
    opponents: dict[int, any],
) -> float:
    """【优化v2.1】计算传球被对手拦截的风险。
    
    风险值在 [0, 1] 之间，0 表示安全，1 表示极高风险。
    考虑对手在传球路线附近的位置和数量。
    """
    risk = 0.0
    opponent_count = 0
    
    for opponent in opponents.values():
        if opponent.pose is None:
            continue
        
        # 计算对手到传球路线的最短距离
        opp_pose = opponent.pose
        dist_to_lane = _distance_to_line_segment(
            opp_pose.x, opp_pose.y,
            ball.x, ball.y,
            target_pose.x, target_pose.y
        )
        
        # 对手必须在传球路线附近才有拦截风险
        if dist_to_lane < 1.2:  # 增加拦截范围
            # 计算对手在传球方向上的位置
            lane_dx = target_pose.x - ball.x
            lane_dy = target_pose.y - ball.y
            lane_len = math.hypot(lane_dx, lane_dy)
            
            if lane_len > 0:
                # 计算对手在传球路线上的投影
                opp_rel_x = opp_pose.x - ball.x
                opp_rel_y = opp_pose.y - ball.y
                projection = (opp_rel_x * lane_dx + opp_rel_y * lane_dy) / lane_len
                
                # 只有在传球路线中间的对手才有拦截风险
                if projection > 0.1 and projection < lane_len - 0.1:
                    # 距离越近，风险越高
                    risk += (1.0 - dist_to_lane / 1.2)
                    opponent_count += 1
    
    # 归一化风险值
    if opponent_count > 0:
        risk = min(1.0, risk / opponent_count)
    
    return risk


def _distance_to_line_segment(
    px: float, py: float,
    x1: float, y1: float,
    x2: float, y2: float
) -> float:
    """计算点到线段的最短距离。"""
    dx = x2 - x1
    dy = y2 - y1
    len_sq = dx * dx + dy * dy
    
    if len_sq == 0:
        return math.hypot(px - x1, py - y1)
    
    t = max(0, min(1, ((px - x1) * dx + (py - y1) * dy) / len_sq))
    nearest_x = x1 + t * dx
    nearest_y = y1 + t * dy
    
    return math.hypot(px - nearest_x, py - nearest_y)


def shot_lane_is_clear(
    config: SoccerConfig,
    field: TeamFieldFrame,
    obstacles: ObstacleCollector,
    context: PlayContext,
) -> bool:
    """Treat a shot lane as directly shootable when clearance score is at least 0.55."""

    ball = context.known_ball
    return lane_clear_score(
        config,
        ball.x,
        ball.y,
        field.opponent_goal_x(),
        0.0,
        obstacles.opponent_obstacles(context),
    ) >= 0.55


def lane_clear_score(
    config: SoccerConfig,
    start_x: float,
    start_y: float,
    target_x: float,
    target_y: float,
    obstacles: tuple[Obstacle, ...],
) -> float:
    """Generic lane-obstacle score in [0, 1], where 1 is clear and 0 is blocked.

    Project each obstacle onto the lane; if it lies within the segment and inside
    lateral clearance, reduce score proportionally. Multiple obstacles take the worst score.
    """

    if not obstacles:
        return 1.0
    seg_dx = target_x - start_x
    seg_dy = target_y - start_y
    seg_len = math.hypot(seg_dx, seg_dy)
    if seg_len < 1e-6:
        return 0.0
    dir_x = seg_dx / seg_len
    dir_y = seg_dy / seg_len
    left_x = -dir_y
    left_y = dir_x
    score = 1.0
    for obstacle in obstacles:
        rel_x = obstacle.x - start_x
        rel_y = obstacle.y - start_y
        along = rel_x * dir_x + rel_y * dir_y
        if along <= 0.0 or along >= seg_len:
            continue
        lateral = abs(rel_x * left_x + rel_y * left_y)
        clearance = max(config.strategy.pass_lane_clearance, obstacle.radius)
        if lateral < clearance:
            score = min(score, clamp(lateral / clearance, 0.0, 1.0))
    return score


# Dribble and reason text


def dribble_target(
    config: SoccerConfig,
    field: TeamFieldFrame,
    ball: BallState,
) -> Pose2D:
    """Simple dribble target: advance by ``dribble_advance_m`` along ``+x`` and pull ``y`` toward center."""

    target_x = ball.x + config.strategy.dribble_advance_m
    target_y = ball.y * config.strategy.dribble_center_pull
    return field.clamp_inside_field(
        Pose2D(target_x, target_y, field.attack_theta())
    )


def kick_reason(
    config: SoccerConfig,
    target: Pose2D,
    default: str = "chaser kick",
) -> str:
    """Choose the reason suffix from whether target points at the opponent goal center.

    When target is near the goal mouth, keep ``default``; otherwise append
    ``" to target"`` so logs distinguish shooting from pass/clear targets.
    """

    if abs(target.x) >= config.field_length / 2.0 - 0.2 and abs(target.y) < 0.2:
        return default
    return f"{default} to target"
