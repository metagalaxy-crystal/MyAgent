"""PLAY-stage strategy entry point; competitors usually edit this file first.

:class:`RoleAssignment` snapshots "who does what" once per tick and stores a
``player_id -> role_name`` mapping that can hold custom roles. :class:`Playbook`
centralizes competitor-overridable PLAY decisions and explicitly registers roles
through :meth:`register_role`.

:class:`DefaultPlaybook` is the template default. It registers the chaser,
supporter, and goalkeeper roles; fixed starting slots use ``ReadySlot`` for
non-PLAY branches. To change tactics, override ``assign_roles``, customize
``select_chaser`` or ``kick_target``, or register a new role after
``super().__init__(kit)``.
"""

from __future__ import annotations

import math

from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import TYPE_CHECKING

from ..soccer_framework import PlayContext, ReadySlot, RobotCommand
from ..runtime import SoccerKit

if TYPE_CHECKING:
    from .role import RoleRegistry, RoleStrategy


# Default role labels kept as constants for ``assign_roles``; they no longer restrict the string set.
ROLE_CHASER = "chaser"
ROLE_SUPPORTER = "supporter"
ROLE_GOALKEEPER = "goalkeeper"
ROLE_NONE = "none"


@dataclass(frozen=True)
class RoleAssignment:
    """Snapshot of this tick's dynamic role assignment.

    The storage is ``by_player: Mapping[int, str]`` where keys are player IDs
    and values are role labels. ``role_of`` returns :data:`ROLE_NONE` when absent.

    Construction is direct: ``RoleAssignment({1: "chaser", 2: "supporter"})``.

    Use :meth:`players_of` for reverse lookup by role; specialized attributes
    such as chaser/supporters are intentionally not provided.
    """

    by_player: Mapping[int, str] = field(default_factory=dict)

    def __post_init__(self) -> None:
        # Freeze as a read-only view so external by_player edits cannot change ``role_of`` behavior.
        object.__setattr__(self, "by_player", MappingProxyType(dict(self.by_player)))

    def role_of(self, player_id: int) -> str:
        return self.by_player.get(player_id, ROLE_NONE)

    def players_of(self, name: str) -> tuple[int, ...]:
        return tuple(pid for pid, role in self.by_player.items() if role == name)


class Playbook:
    """Entry point for all PLAY-stage decisions competitors may override.

    Leaf nodes hold both :class:`SoccerKit` for tools and :class:`Playbook`
    for decisions. In the PLAY subtree, ``AssignRoles`` writes
    :meth:`assign_roles` output, per-player branches choose by
    :class:`RoleAssignment` plus ``role_registry``, kick leaves call
    :meth:`kick_target`, hold-style roles own their targets, and
    ``WaitForBall`` calls :meth:`waiting_command`.

    Subclasses add or remove roles in ``__init__`` with :meth:`register_role` and
    override :meth:`assign_roles` to choose this tick's assignment.
    """

    def __init__(self, kit: SoccerKit):
        # Delayed import breaks the role -> kit.blackboard -> kit -> play -> playbook cycle.
        from .role import RoleRegistry

        self.kit = kit
        self._registry = RoleRegistry()

    # Role registry

    def register_role(self, role: RoleStrategy) -> "Playbook":
        """Register a role on this Playbook and return self for chaining.

        Subclasses call this in ``__init__`` after ``super().__init__(kit)``.
        Registration order determines PLAY Selector branch priority.
        """

        self._registry.register(role)
        return self

    @property
    def role_registry(self) -> RoleRegistry:
        return self._registry

    # Role assignment, the core strategy node

    def assign_roles(
        self,
        context: PlayContext,
    ) -> RoleAssignment:
        """Return one :class:`RoleAssignment` per tick; subclasses decide the actual assignment."""

        raise NotImplementedError

    # Cross-role cooperative targets

    def waiting_command(
        self,
        player_id: int,
        context: PlayContext,
    ) -> RobotCommand:
        """Fallback command when no role is assigned.

        The default is a stop tagged by ReadySlot. Competitors can override this
        for custom idle positioning; the node has already cleared :class:`KickHysteresis`.
        """

        slot = self.kit.config.ready_slot_for_player(player_id)
        return RobotCommand.stop(f"{slot.value} waiting for ball")


# ----------------------------------------------------------------------
# Default implementation: fixed ReadySlot starts plus PLAY dynamic roles
# ----------------------------------------------------------------------


class DefaultPlaybook(Playbook):
    """Default SoccerSim playbook: chaser/supporter/goalkeeper dynamic roles plus Targeting scores.

    Subclasses can selectively override one method, for example:

    .. code-block:: python

    class AggressivePlaybook(DefaultPlaybook):
    def assign_roles(self, context):
    base = super().assign_roles(context)
    Move more players to supporters when trailing.
    """

    def __init__(self, kit: SoccerKit):
        super().__init__(kit)
        # Explicitly register default PLAY dynamic roles; competitor subclasses can
        # call register_role(...) after super().__init__(kit). DefenderRole is reserved for explicit custom Playbook registration.
        from .default_roles import (
            ChaserRole,
            GoalkeeperRole,
            SupporterRole,
        )

        self.register_role(ChaserRole())
        self.register_role(SupporterRole())
        self.register_role(GoalkeeperRole())

    def assign_roles(self, context: PlayContext) -> RoleAssignment:
        """基于距离球的位置分配角色：距离球最近的非守门员球员成为chaser。
        
        规则：
        1. 守门员固定不变
        2. 距离球最近的非守门员球员成为chaser（追球者）
        3. 其他球员成为supporter（支援者）
        4. 当球距离supporter比距离chaser更近时，两者身份互换
        """
        ball = context.known_ball
        config = self.kit.config
        
        goalkeeper_id = self._configured_goalkeeper()
        if goalkeeper_id is None:
            goalkeeper_id = min(config.player_ids)
        
        # 获取所有非守门员球员
        field_players = [p for p in config.player_ids if p != goalkeeper_id]
        
        # 如果球信息无效，使用默认分配
        if ball is None:
            return self._default_role_assignment(goalkeeper_id, field_players)
        
        # 计算每个球员到球的距离
        player_distances: list[tuple[float, int]] = []
        for player_id in field_players:
            robot = context.teammates.get(player_id)
            if robot is None or robot.pose is None:
                player_distances.append((float('inf'), player_id))
                continue
            distance = math.hypot(robot.pose.x - ball.x, robot.pose.y - ball.y)
            player_distances.append((distance, player_id))
        
        # 按距离排序，选择最近的作为chaser
        player_distances.sort(key=lambda x: x[0])
        
        # 使用平局判定范围，避免角色频繁切换
        tie_margin = config.strategy.teammate_challenge_tie_margin_m
        closest_distance = player_distances[0][0]
        tied_ids = [
            player_id for distance, player_id in player_distances 
            if distance <= closest_distance + tie_margin
        ]
        chaser_id = min(tied_ids)
        
        # 构建角色映射
        mapping: dict[int, str] = {}
        for player_id in config.player_ids:
            if player_id == goalkeeper_id:
                mapping[player_id] = ROLE_GOALKEEPER
            elif player_id == chaser_id:
                mapping[player_id] = ROLE_CHASER
            else:
                mapping[player_id] = ROLE_SUPPORTER
        
        return RoleAssignment(mapping)
    
    def _default_role_assignment(self, goalkeeper_id: int, field_players: list[int]) -> RoleAssignment:
        """默认角色分配，当球信息无效时使用。"""
        chaser_id = min(field_players) if field_players else min(self.kit.config.player_ids)
        
        mapping: dict[int, str] = {}
        for player_id in self.kit.config.player_ids:
            if player_id == goalkeeper_id:
                mapping[player_id] = ROLE_GOALKEEPER
            elif player_id == chaser_id:
                mapping[player_id] = ROLE_CHASER
            else:
                mapping[player_id] = ROLE_SUPPORTER
        
        return RoleAssignment(mapping)

    # Internals

    def _configured_goalkeeper(self) -> int | None:
        return self.kit.config.goalkeeper_player_id()

    def select_chaser(self, context: PlayContext) -> int:
        """Select this tick's chaser from our team.

        Decision priority:
        1. ReadySlot eligibility: keeper only joins dangerous balls, side only challenges when suitable.
        2. ``ball_claim_score``: cost based on distance to ball plus ReadySlot preference.
        3. **Enhanced**: Add offensive position bonus - players closer to opponent goal get priority.
        4. Lowest player ID wins ties for predictable debugging.

        If no role is suitable, fall back to the smallest configured player ID so
        "nobody chases" does not become an extra ``None`` state. Override this method
        or call another score from :meth:`assign_roles` to change chase strategy.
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
            # 这样可以让处于进攻位置的球员优先追球，增加进攻效率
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

    def _slot_can_challenge(
        self,
        slot: ReadySlot,
        context: PlayContext,
    ) -> bool:
        targeting = self.kit.targeting
        ball = context.known_ball
        if slot == ReadySlot.KEEPER:
            return targeting.ball_in_own_defensive_area(ball)
        if slot == ReadySlot.SIDE:
            return targeting.side_should_challenge(context)
        return True
