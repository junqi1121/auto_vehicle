"""Combine collision, interaction, replanning and authorized override caps, in m/s."""

import math


class SpeedLimitArbiter:
    COLLISION_LIMITS = {7: 3.5, 3: 1.75, 0: 0.0, 1: 0.0}
    INTERACTION_LIMITS = {0: 3.5, 1: 1.75, 2: 0.0}
    REPLANNING_LIMIT = 1.75

    def __init__(self):
        self._collision_limit = None
        self._interaction_limit = None
        self._replanning_active = False
        self._collision_supported = False
        self._force_forward_limit = 0.0

    def update_collision(self, state):
        self._collision_limit = self.COLLISION_LIMITS.get(state, 0.0)
        self._collision_supported = state in self.COLLISION_LIMITS

    def update_interaction(self, state):
        self._interaction_limit = self.INTERACTION_LIMITS.get(state, 0.0)

    def update_replanning(self, active):
        self._replanning_active = bool(active)

    def update_force_forward_limit(self, limit):
        self._force_forward_limit = limit if math.isfinite(limit) and limit > 0 else 0.0

    @property
    def limit(self):
        if (self._collision_limit is None or self._interaction_limit is None
                or not self._collision_supported):
            return 0.0
        if self._force_forward_limit > 0:
            return min(self._force_forward_limit, self.non_obstacle_limit)
        limit = min(self._collision_limit, self._interaction_limit)
        return min(limit, self.REPLANNING_LIMIT) if self._replanning_active else limit

    @property
    def non_obstacle_limit(self):
        if self._interaction_limit is None:
            return 0.0
        return min(self._interaction_limit, self.REPLANNING_LIMIT) if self._replanning_active else self._interaction_limit
