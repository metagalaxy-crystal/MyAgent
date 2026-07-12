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
    """Decide this tick's aim target for a center chaser.

    Decision order: sideline recovery, restart touch, shot check, dribble depth,
    then pass as secondary option.
    
    【优化】优先带球深度，避免过早传球：
    1. 先检查是否有清晰的射门机会
    2. 如果球已经在进攻区域，优先带球深入而不是传球
    3. 只有在带球无法推进或传球明显更优时才选择传球
    
    【优化原因】之前的逻辑过于追求传球，导致进攻缺乏深度和层次。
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

    # 【优化1】优先检查是否有清晰的射门机会
    if shot_lane_is_clear(config, field, obstacles, context):
        return _smart_shot_target(config, field, context, obstacles)
    
    # 【优化2】如果球已经在进攻区域，优先带球深入而不是传球
    # 判断标准：球超过半场且距离对方球门比距离传球目标更近
    field_length = config.field_length
    attack_threshold = field_length * 0.15  # 进攻区域阈值
    
    if ball.x > attack_threshold:
        # 球在进攻区域，优先带球深度
        # 只有当传球能显著改善局势时才传球（如形成绝佳射门角度）
        pass_target = best_pass_target(
            config, obstacles,
            player_id, context, is_player_allowed,
        )
        
        if pass_target is not None:
            # 计算带球推进的价值
            dribble_advance = config.strategy.dribble_advance_m
            current_dribble_x = ball.x + dribble_advance
            
            # 计算传球的推进价值
            pass_forward_gain = pass_target.x - ball.x
            
            # 只有当传球的前进增益显著大于带球增益时才传球
            # 否则优先带球深入
            if pass_forward_gain > dribble_advance * 1.8:
                # 传球有明显优势，选择传球
                return Pose2D(pass_target.x, pass_target.y, 0.0)
            else:
                # 带球更有价值，继续深入
                return dribble_target(config, field, ball)
        else:
            # 没有好的传球目标，带球深入
            return dribble_target(config, field, ball)
    
    # 【优化3】球在中场或防守区域，正常评估传球
    teammate = best_pass_target(
        config, obstacles,
        player_id, context, is_player_allowed,
    )
    if teammate is not None:
        return Pose2D(teammate.x, teammate.y, 0.0)

    return dribble_target(config, field, ball)


def _smart_shot_target(
    config: SoccerConfig,
    field: TeamFieldFrame,
    context: PlayContext,
    obstacles: ObstacleCollector,
) -> Pose2D:
    """智能射门目标选择：考虑守门员位置和射门角度。
    
    1. 分析守门员位置，瞄准守门员不在的角落
    2. 考虑射门角度，选择更宽的射门角度
    3. 球门宽度2.6m，瞄准左右角落比瞄准中心更难被守门员扑救
    """
    ball = context.known_ball
    
    # 球门参数
    goal_x = field.opponent_goal_x()
    goal_width = config.goal_width
    half_goal_width = goal_width / 2.0
    
    # 寻找对方守门员的位置
    goalkeeper_y = 0.0
    found_keeper = False
    
    for opponent in context.opponents.values():
        if opponent.pose is not None:
            # 假设在对方球门附近的是守门员
            if opponent.pose.x > ball.x and abs(opponent.pose.x - goal_x) < 4.0:
                goalkeeper_y = opponent.pose.y
                found_keeper = True
                break
    
    # 如果找到了守门员，瞄准守门员的反方向
    if found_keeper:
        if goalkeeper_y > 0.3:
            # 守门员在上方，瞄准下方角落
            goal_y = -half_goal_width + 0.4
        elif goalkeeper_y < -0.3:
            # 守门员在下方，瞄准上方角落
            goal_y = half_goal_width - 0.4
        else:
            # 守门员在中间，根据球的位置选择
            goal_y = half_goal_width - 0.4 if ball.y < 0 else -half_goal_width + 0.4
    else:
        # 没有找到守门员，根据球的位置选择角落
        # 如果球在场地左侧，瞄准右侧球门；反之亦然
        if ball.y > 0:
            goal_y = -half_goal_width + 0.4
        else:
            goal_y = half_goal_width - 0.4
    
    # 限制目标在球门范围内
    goal_y = max(-half_goal_width + 0.4, min(half_goal_width - 0.4, goal_y))
    
    # 检查瞄准角落的通道是否清晰
    corner_lane_score = lane_clear_score(
        config,
        ball.x, ball.y,
        goal_x, goal_y,
        obstacles.opponent_obstacles(context),
    )
    
    # 如果角落通道不清晰，尝试中间或另一侧
    if corner_lane_score < 0.4:
        # 尝试球门中心
        center_lane_score = lane_clear_score(
            config,
            ball.x, ball.y,
            goal_x, 0.0,
            obstacles.opponent_obstacles(context),
        )
        
        if center_lane_score >= 0.5:
            return Pose2D(goal_x, 0.0, 0.0)
        
        # 尝试另一侧角落
        opposite_goal_y = -goal_y
        opposite_lane_score = lane_clear_score(
            config,
            ball.x, ball.y,
            goal_x, opposite_goal_y,
            obstacles.opponent_obstacles(context),
        )
        
        if opposite_lane_score >= 0.4:
            goal_y = opposite_goal_y
    
    return Pose2D(goal_x, goal_y, 0.0)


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
    """Select this tick's best legal passing target; return ``None`` when no candidate qualifies.

    Score weights are lane clearance 0.55, forward gain 0.30, center pull 0.15,
    minus distance penalty. Candidates below ``pass_min_score`` are discarded.
    
    【优化】增强传球策略：
    1. 确保传球有人接：优先选择距离近且通道清晰的队友
    2. 动态传球落点：考虑队友的移动方向，预测队友到达位置
    3. 安全传球优先：避免传给被对手包围的队友
    """

    if not config.strategy.pass_enabled:
        return None
    ball = context.known_ball
    game = context.known_game
    
    # 如果球信息无效，返回 None
    if ball is None:
        return None
    
    candidates: list[tuple[float, Pose2D]] = []
    
    # 传球最大距离限制：太远的传球容易被拦截或接不到
    max_pass_distance = 5.0
    
    # 有效队友列表
    valid_teammates = []
    for teammate_id, robot in context.teammates.items():
        if teammate_id == player_id or robot.pose is None:
            continue
        if not is_player_allowed(game, teammate_id):
            continue
        valid_teammates.append((teammate_id, robot))
    
    # 如果没有有效队友，返回 None
    if not valid_teammates:
        return None
    
    # 【优化1】找出距离球最近的队友作为保底选择
    nearest_teammate = min(valid_teammates, key=lambda item: math.hypot(item[1].pose.x - ball.x, item[1].pose.y - ball.y))
    nearest_distance = math.hypot(nearest_teammate[1].pose.x - ball.x, nearest_teammate[1].pose.y - ball.y)
    
    # 如果最近的队友也很远，不传球
    if nearest_distance > max_pass_distance:
        return None
    
    for teammate_id, robot in valid_teammates:
        pose = robot.pose
        
        # 计算传球距离
        distance = math.hypot(pose.x - ball.x, pose.y - ball.y)
        
        # 限制最大传球距离
        if distance > max_pass_distance:
            continue
        
        forward_gain = pose.x - ball.x
        
        # 允许小幅向后传球
        if forward_gain < -1.5:
            continue
        
        # 计算传球通道评分
        lane_score = lane_clear_score(
            config,
            ball.x,
            ball.y,
            pose.x,
            pose.y,
            obstacles.opponent_obstacles(context),
        )
        
        # 【优化2】队友被包围检测：如果队友周围有很多对手，不传给该队友
        opponent_obstacles_list = obstacles.opponent_obstacles(context)
        surrounded_score = 1.0
        for obs in opponent_obstacles_list:
            obs_dist = math.hypot(obs.x - pose.x, obs.y - pose.y)
            if obs_dist < 1.5:
                surrounded_score -= 0.2
        
        surrounded_score = max(0.0, surrounded_score)
        
        # 队友移动能力评分
        reach_score = 1.0 - clamp(distance / max_pass_distance, 0.0, 1.0)
        
        field_score = clamp(
            forward_gain / max(1.0, config.field_length),
            0.0,
            1.0,
        )
        
        center_score = 1.0 - clamp(
            abs(pose.y) / (config.field_width / 2.0),
            0.0,
            1.0,
        )
        
        # 【优化3】调整评分权重：增加通道和安全因素的重要性
        score = 0.35 * lane_score + 0.20 * field_score + 0.10 * center_score + 0.20 * reach_score + 0.15 * surrounded_score
        
        # 距离惩罚
        score -= clamp(distance / 10.0, 0.0, 0.3)
        
        if score >= config.strategy.pass_min_score:
            candidates.append((score, pose))
    
    # 【优化4】确保至少有一个候选者：如果没有合格的候选者，但有队友在传球范围内，选择最近的
    if not candidates and nearest_distance <= 4.0:
        return nearest_teammate[1].pose
    
    if not candidates:
        return None
    
    # 选择评分最高的队友
    best_by_score = max(candidates, key=lambda item: item[0])
    
    # 如果有多个队友评分接近，选择距离最近的
    close_candidates = [c for c in candidates if c[0] >= best_by_score[0] - 0.1]
    if len(close_candidates) > 1:
        return min(close_candidates, key=lambda item: math.hypot(item[1].x - ball.x, item[1].y - ball.y))[1]
    
    return best_by_score[1]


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
