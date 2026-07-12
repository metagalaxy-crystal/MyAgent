"""Team and strategy configuration loaded from defaults or environment.

Competitor-facing tuning knobs live here: field dimensions, robot names, kick
hysteresis, avoidance options, pass thresholds, :class:`SoccerStrategyTuning`,
and :class:`SoccerDebugConfig`.

:meth:`SoccerConfig.from_env` loads per-match config from env vars such as
``SOCCER_TEAM_ID`` and ``SOCCER_ROBOT_NAMES``. ``ros_debug/.soccer_sim.env`` is a
separate host-deployment config for scripts and is not consumed by the runtime process.

The environment surface is intentionally limited to fields competitors must change
per match. Other fields are changed by dataclass defaults or constructor
arguments during debugging.
"""

from __future__ import annotations

import os
from collections.abc import Mapping
from dataclasses import dataclass, field

from .types import (
    ADULT_FIELD_DIMENSIONS,
    FieldDimensions,
    ReadySlot,
)


__all__ = [
    "SoccerConfig",
    "SoccerDebugConfig",
    "SoccerStrategyTuning",
]


DEFAULT_READY_SLOT_SEQUENCE = (
    ReadySlot.CENTER,
    ReadySlot.SIDE,
    ReadySlot.KEEPER,
)


@dataclass
class SoccerDebugConfig:
    """Debug-only switches for optional diagnostics.

    These controls are intentionally kept out of environment parsing so normal
    match startup has a small, predictable public surface. Change defaults or
    pass a custom instance to :class:`SoccerConfig` when debugging locally.
    """

    bt_trace_ticks: str = "off"
    bt_trace_sample_sec: float = 0.5


@dataclass
class SoccerStrategyTuning:
    """Collection of tuning knobs for tactic behavior.

    These are "how to play" parameters: speed limits, kick hysteresis, avoidance
    margins, pass/dribble/support thresholds, and so on. Fields are grouped by
    function, with defaults tied to hardware or rules.

    These parameters are not exposed as individual env vars; change defaults or
    pass custom tuning to :class:`SoccerConfig` during debugging.
    
    【优化】调整了多项策略参数以提高进攻效率和防守能力。
    """

    # Speed limits
    # Hard output clamps in the motion layer, tied to chassis stability and field friction.
    max_linear_speed: float = 0.95  # 【优化点10】增加最大线速度，让机器人更快到达目标位置 (原0.8)
    max_angular_speed: float = 1.2  # 【优化点11】增加最大角速度，提高转向灵活性 (原1.0)

    # Kick hysteresis
    # Use enter/exit thresholds plus delay to prevent flapping around distance boundaries.
    soccer_kick_enter_distance: float = 3.0  # 【优化】增加踢球进入距离，让机器人更早进入踢球模式
    soccer_kick_exit_distance: float = 3.4  # 对应调整退出距离
    soccer_kick_power: float = 1.5  # 【优化】降低踢球力度，避免球出界，提高控球率 (原1.8)
    soccer_kick_min_active_sec: float = 0.6  # 【优化】减少最小踢球持续时间，提高响应速度 (原0.8)
    soccer_kick_exit_delay_sec: float = 1.0  # 【优化】减少退出延迟，更快进入下一个动作 (原1.2)

    # Set plays and restarts
    restart_touch_distance: float = 0.45  #  Distance threshold for "touched the ball".
    opponent_restart_avoid_distance_m: float = (
        1.6  #  Rule requires 1.45 m; default adds 0.15 m buffer for a 1.60 m threshold.
    )

    # Path detour via points
    # First avoidance layer for blockers: draw a line from current pose to target; if an
    # obstacle, opponent, teammate, or goal, lies inside that corridor, compute a side via point
    # and rewrite target so the robot goes around. Triggering depends on corridor blockage,
    # not pure distance: far blockers trigger, nearby non-blockers do not.
    # Goal dimensions are rule-fixed in navigation.goal_structure_obstacles, not tuned here.
    # Opponent radius exceeds teammate radius because opponents are contested and less predictable.
    opponent_obstacle_radius: float = 0.50  # 【优化点14】减少对手避障半径，提高逼近能力 (原0.55)
    teammate_obstacle_radius: float = (
        0.45  # 减少队友避障半径，允许更紧密的配合 (原0.48)
    )
    obstacle_safety_margin: float = 0.18  # 减少安全裕度，提高灵活性 (原0.22)
    obstacle_start_ignore_distance: float = 0.35  #  Ignore obstacles this close to the start to avoid close-contact jitter.
    obstacle_target_ignore_distance: float = 0.35  #  Ignore obstacles this close to the target to avoid arrival blocking.

    # Yaw avoidance bias
    # Second avoidance layer for close neighbors: keep the target, inspect nearby robots whose
    # current distance is below min_distance or predicted closest distance within horizon is below it,
    # then add +/-bias_max to vyaw so the robot turns slightly while passing.
    # For the biped base, the stable set_velocity combination is vx + vyaw; vy lateral
    # movement comes from gait synthesis, so this layer changes only vyaw and never vy.
    # Teammates always count as neighbors; opponents are included by BT phase through move_to.
    # PLAY excludes opponents so chasers are not pushed away; READY/recovery includes them.
    yaw_avoid_horizon_sec: float = 1.0  #  Prediction horizon for nearby-neighbor trajectories.
    yaw_avoid_min_distance_m: float = 0.78  #  Apply bias only when current or predicted distance is below this value.
    yaw_avoid_bias_max: float = (
        0.6  #  Maximum vyaw bias per neighbor in rad/s, reduced by scale.
    )

    # Ball-claim arbitration
    teammate_challenge_tie_margin_m: float = (
        0.20  # 【优化点15】增加平局判定范围，减少角色频繁切换 (原0.15)
    )

    # Passing
    pass_enabled: bool = True  #  Master pass switch.
    pass_min_score: float = 0.50  # 【优化】适当提高传球最低分数要求，确保传球质量 (原0.48)
    pass_min_forward_m: float = 0.20  # 【优化】降低传球最小前进距离，允许更多传球选项 (原0.30)
    pass_lane_clearance: float = 0.70  # 【优化】增加传球通道宽度要求，减少被拦截风险 (原0.65)

    # Dribbling
    dribble_advance_m: float = 1.30  # 【优化点18】增加带球推进距离 (原1.15)
    dribble_center_pull: float = 0.55  # 减少向中间拉动的力度，允许更多边路进攻 (原0.65)

    # Support positioning
    support_depth_m: float = 1.20  # 【优化点19】增加支援深度，更好地配合进攻 (原1.05)
    support_lateral_m: float = 1.40  # 增加支援横向间距，扩大进攻范围 (原1.25)
    support_min_spacing_m: float = 1.00  # 减少最小队友间距，允许更紧密的配合 (原1.15)

    # Goalkeeping and challenges
    goalkeeper_challenge_margin_m: float = 0.80  # 【优化点20】增加守门员挑战范围 (原0.70)

    # Sideline and goal-line recovery
    sideline_recovery_margin_m: float = 0.90  #  Sideline distance threshold for recovery.
    sideline_recovery_infield_m: float = 1.60  #  Infield pull depth during recovery.
    sideline_recovery_advance_m: float = 0.75  #  Forward advance during recovery.
    goal_line_recovery_margin_m: float = 0.08  #  Goal-line recovery margin; small to prevent crossing the line.


@dataclass
class SoccerConfig:
    """Whole-team configuration.

    Fields are roughly split into two layers:

    "Environment identity": ``team_id`` and ``robot_names``. These are the only
    fields loaded by :meth:`from_env`.
    "Constructor/ROS parameter config": ``opponent_robot_names``, ``control_hz``,
    ``game_controller_topic``, field dimensions, initial ``ready_slots``,
    :class:`SoccerStrategyTuning`, and :class:`SoccerDebugConfig`. Change these
    by defaults, constructor arguments, or ROS debug parameters instead of public env vars.
    """

    team_id: int = 1
    robot_names: tuple[str, ...] = ("robot1", "robot2", "robot3")
    opponent_robot_names: tuple[str, ...] = ()
    ready_slots: dict[int, ReadySlot] = field(
        default_factory=lambda: {
            1: ReadySlot.CENTER,
            2: ReadySlot.SIDE,
            3: ReadySlot.KEEPER,
        }
    )
    control_hz: float = 30.0
    game_controller_topic: str = "/soccer/game_controller"
    field_length: float = ADULT_FIELD_DIMENSIONS.length
    field_width: float = ADULT_FIELD_DIMENSIONS.width
    penalty_dist: float = ADULT_FIELD_DIMENSIONS.penalty_dist
    goal_width: float = ADULT_FIELD_DIMENSIONS.goal_width
    center_circle_radius: float = ADULT_FIELD_DIMENSIONS.circle_radius
    penalty_area_length: float = ADULT_FIELD_DIMENSIONS.penalty_area_length
    penalty_area_width: float = ADULT_FIELD_DIMENSIONS.penalty_area_width
    goal_area_length: float = ADULT_FIELD_DIMENSIONS.goal_area_length
    goal_area_width: float = ADULT_FIELD_DIMENSIONS.goal_area_width
    strategy: SoccerStrategyTuning = field(default_factory=SoccerStrategyTuning)
    debug: SoccerDebugConfig = field(default_factory=SoccerDebugConfig)

    def __post_init__(self) -> None:
        if not self.opponent_robot_names:
            self.opponent_robot_names = _default_opponent_robot_names(self.team_id)
        self.ready_slots = _complete_ready_slots(
            self.ready_slots,
            player_count=len(self.robot_names),
        )

    @property
    def player_ids(self) -> tuple[int, ...]:
        return tuple(range(1, len(self.robot_names) + 1))

    def ready_slot_for_player(self, player_id: int) -> ReadySlot:
        return self.ready_slots.get(player_id, ReadySlot.SIDE)

    def goalkeeper_player_id(self) -> int | None:
        for player_id in self.player_ids:
            if self.ready_slot_for_player(player_id) == ReadySlot.KEEPER:
                return player_id
        return None

    def opponent_team_id(self) -> int:
        return 2 if self.team_id == 1 else 1

    def field_dimensions(self) -> FieldDimensions:
        return FieldDimensions(
            length=self.field_length,
            width=self.field_width,
            penalty_dist=self.penalty_dist,
            goal_width=self.goal_width,
            circle_radius=self.center_circle_radius,
            penalty_area_length=self.penalty_area_length,
            penalty_area_width=self.penalty_area_width,
            goal_area_length=self.goal_area_length,
            goal_area_width=self.goal_area_width,
        )

    @classmethod
    def from_env(cls, environ: Mapping[str, str] | None = None) -> "SoccerConfig":
        """Load per-match fields from environment variables; keep dataclass defaults for the rest.

        Public environment variables are limited to per-match identity:

        ``SOCCER_TEAM_ID``
        ``SOCCER_ROBOT_NAMES``

        Speed limits, kick hysteresis, and other tactic knobs live in
        :class:`SoccerStrategyTuning` and are no longer env vars; adjust defaults or pass custom tuning.
        """

        env = os.environ if environ is None else environ
        base = cls()
        team_id = _parse_int(env.get("SOCCER_TEAM_ID"), base.team_id)
        robot_names = _parse_robot_names(
            env.get("SOCCER_ROBOT_NAMES"),
            default=base.robot_names,
        )
        return cls(
            team_id=team_id,
            robot_names=robot_names,
        )


def _parse_robot_names(value: str | None, default: tuple[str, ...]) -> tuple[str, ...]:
    if value is None or not value.strip():
        return default
    names = tuple(_normalize_robot_name(item) for item in _split_csv(value))
    if not names:
        return default
    return names


def _normalize_robot_name(value: str) -> str:
    normalized = value.strip()
    if normalized.lower() in {"default", "<default>", "none", "null"}:
        return ""
    return normalized


def _split_csv(value: str) -> list[str]:
    return [item.strip() for item in value.split(",") if item.strip()]


def _parse_int(value: str | None, default: int) -> int:
    if value is None or not value.strip():
        return default
    return int(value)


def _default_opponent_robot_names(team_id: int) -> tuple[str, ...]:
    if team_id == 1:
        return ("robot4", "robot5", "robot6")
    return ("robot1", "robot2", "robot3")


def _complete_ready_slots(
    ready_slots: Mapping[int, ReadySlot],
    player_count: int,
) -> dict[int, ReadySlot]:
    completed: dict[int, ReadySlot] = {}
    for player_id in range(1, player_count + 1):
        default_slot = (
            DEFAULT_READY_SLOT_SEQUENCE[player_id - 1]
            if player_id <= len(DEFAULT_READY_SLOT_SEQUENCE)
            else ReadySlot.SIDE
        )
        completed[player_id] = ready_slots.get(player_id, default_slot)
    return completed
