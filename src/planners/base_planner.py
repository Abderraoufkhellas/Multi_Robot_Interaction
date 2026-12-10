from abc import ABC
import math
from typing import List, Tuple

from src.simulator.state import Odometry, Twist


class BasePlanner(ABC):
    """
    Shared base utilities for global and local navigation planners.
    """
    def __init__(self, robot_id: int):
        self.robot_id = robot_id
        self.predicted_path = [[], []]   # predicted [xs, ys], only filled by planners that predict

    def compute_safe_velocity(
        self,
        current_state: Odometry,
        global_path: List[Tuple[float, float]],
        dynamic_neighbors: list,
        static_obstacles: list,
    ) -> Twist:
        raise NotImplementedError(
            f"{type(self).__name__} does not implement local velocity planning"
        )

    def get_lookahead_point(
        self,
        current_state: Odometry,
        global_path: List[Tuple[float, float]],
        lookahead_distance: float,
    ) -> Tuple[float, float]:
        if not global_path:
            raise ValueError("global_path must contain at least one waypoint")

        distances = [
            math.hypot(wx - current_state.x, wy - current_state.y)
            for wx, wy in global_path
        ]
        # Search forward from the closest waypoint so points already passed
        # (e.g. the start of the path) are never chosen as the target.
        closest = min(range(len(distances)), key=distances.__getitem__)
        for i in range(closest, len(global_path)):
            if distances[i] > lookahead_distance:
                return global_path[i]

        return global_path[-1]
    