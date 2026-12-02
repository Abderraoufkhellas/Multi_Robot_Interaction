import math
from typing import List, Tuple

import rvo2

from src.planners.base_planner import BasePlanner
from src.simulator.state import Odometry, Twist

Point = Tuple[float, float]


class OrcaPlanner(BasePlanner):
    """Local planner using ORCA (the RVO2 library): picks the velocity closest to the
    preferred one that cannot collide with the neighbours within a time horizon.
    """

    def __init__(self, robot_id: int, dt: float = 0.1):
        super().__init__(robot_id)
        self.dt = dt
        self.max_speed = 1.0
        self.radius = 0.17
        self.k_w = 3.0   # gain turning the heading error into an angular velocity

    def add_agent(self, sim, state: Odometry):
        velocity = (state.v * math.cos(state.theta), state.v * math.sin(state.theta))
        sim.addAgent((state.x, state.y), neighborDist=4.0, maxNeighbors=10, timeHorizon=3.0,
                     timeHorizonObst=2.0, radius=self.radius, maxSpeed=self.max_speed,
                     velocity=velocity)

    def compute_safe_velocity(self, current_state: Odometry, global_path: List[Point],
                              neighbors: List[Odometry], static_points: List[Point]) -> Twist:
        # 1. Preferred velocity: full speed towards the lookahead point
        target = self.get_lookahead_point(current_state, global_path, lookahead_distance=0.5)
        dx = target[0] - current_state.x
        dy = target[1] - current_state.y
        distance = math.hypot(dx, dy)
        if distance > 0.05:
            pref_velocity = (dx / distance * self.max_speed, dy / distance * self.max_speed)
        else:
            pref_velocity = (0.0, 0.0)

        # 2. Build a fresh ORCA scene: this robot is agent 0, then the neighbours
        sim = rvo2.PyRVOSimulator(self.dt, 5.0, 10, 4.0, 4.0, self.radius * 1.5, self.max_speed)
        self.add_agent(sim, current_state)
        for neighbor in neighbors:
            self.add_agent(sim, neighbor)

        # 3. Each lidar point becomes a tiny 2 cm square obstacle
        e = 0.01
        for x, y in static_points:
            sim.addObstacle([(x - e, y - e), (x + e, y - e), (x + e, y + e), (x - e, y + e)])
        sim.processObstacles()

        # 4. Ask ORCA for the safe velocity closest to the preferred one
        sim.setAgentPrefVelocity(0, pref_velocity)
        sim.doStep()
        vx, vy = sim.getAgentVelocity(0)

        # 5. A differential robot cannot move sideways: convert (vx, vy) to (v, w)
        speed = math.hypot(vx, vy)
        if speed < 0.01:
            return Twist(0.0, 0.0)
        heading_error = math.atan2(vy, vx) - current_state.theta
        heading_error = (heading_error + math.pi) % (2 * math.pi) - math.pi   # wrap to [-pi, pi]
        v = max(0.0, speed * math.cos(heading_error))   # slow down when facing the wrong way
        w = self.k_w * heading_error
        return Twist(v, w)
