import math
from typing import List, Tuple

import casadi as ca
import numpy as np

from src.planners.base_planner import BasePlanner
from src.prediction.neighbor_predictor import NeighborPredictor
from src.simulator.state import Odometry, Twist

Point = Tuple[float, float]


class MpcPlanner(BasePlanner):
    """Local planner (controller): follows the global path while avoiding other robots
    and the closest static obstacle, by solving a small optimisation problem every step.
    """

    def __init__(self, robot_id: int, dt: float = 0.1):
        super().__init__(robot_id)
        self.N = 10        # horizon: number of predicted steps
        self.dt = 0.2      # time between predicted steps (not the simulation dt)

        self.v_max = 0.6   # m/s, no driving backwards
        self.w_max = 1.2   # rad/s
        self.robot_radius = 0.17
        self.d_safe_robots = 2 * self.robot_radius + 0.1   # centre-to-centre distance to other robots
        self.d_safe_static = self.robot_radius + 0.1       # distance to an obstacle surface point
        self.max_robots = 3          # how many neighbours the problem has room for

        self.Q_xy = 5.0              # weight: reach the lookahead point
        self.R = 0.1                 # weight: small v and w
        self.S = 0.1                 # weight: smooth changes of v and w
        self.slack_weight = 1.0e6    # weight: penalty for getting too close to a robot

        self.predictor = NeighborPredictor(self.N, self.dt)
        self.u_prev = np.zeros((2, self.N))   # last solution, used as the next starting guess
        self.build_problem()

    def build_problem(self):
        opti = ca.Opti()
        N, dt = self.N, self.dt

        # Decision variables
        self.X = opti.variable(3, N + 1)                 # predicted states [x, y, theta]
        self.U = opti.variable(2, N)                     # commands [v, w]
        self.Slack = opti.variable(self.max_robots, N)   # how much each robot constraint is violated

        # Parameters: values given at every call
        self.P_start = opti.parameter(3)                       # current pose
        self.P_ref = opti.parameter(2)                         # lookahead point to reach
        self.P_robots = opti.parameter(2 * self.max_robots, N)  # predicted neighbour positions
        self.P_static = opti.parameter(2)                      # closest obstacle surface point

        opti.subject_to(self.X[:, 0] == self.P_start)

        cost = 0
        for k in range(N):
            x, y, theta = self.X[0, k], self.X[1, k], self.X[2, k]
            v, w = self.U[0, k], self.U[1, k]

            # Unicycle model (differential drive robot)
            opti.subject_to(self.X[0, k + 1] == x + v * ca.cos(theta) * dt)
            opti.subject_to(self.X[1, k + 1] == y + v * ca.sin(theta) * dt)
            opti.subject_to(self.X[2, k + 1] == theta + w * dt)

            opti.subject_to(opti.bounded(0, v, self.v_max))
            opti.subject_to(opti.bounded(-self.w_max, w, self.w_max))

            x_next, y_next = self.X[0, k + 1], self.X[1, k + 1]

            # Other robots: soft constraint, the slack lets the solver violate it at a high cost
            for i in range(self.max_robots):
                rx, ry = self.P_robots[2 * i, k], self.P_robots[2 * i + 1, k]
                dist_sq = (x_next - rx) ** 2 + (y_next - ry) ** 2
                opti.subject_to(self.Slack[i, k] >= 0)
                opti.subject_to(dist_sq + self.Slack[i, k] >= self.d_safe_robots ** 2)
                cost += self.slack_weight * self.Slack[i, k] ** 2

            # Static obstacle: hard constraint
            dist_sq = (x_next - self.P_static[0]) ** 2 + (y_next - self.P_static[1]) ** 2
            opti.subject_to(dist_sq >= self.d_safe_static ** 2)

            cost += self.Q_xy * ((x_next - self.P_ref[0]) ** 2 + (y_next - self.P_ref[1]) ** 2)
            cost += self.R * (v ** 2 + w ** 2)
            if k < N - 1:
                cost += self.S * ((self.U[0, k + 1] - v) ** 2 + (self.U[1, k + 1] - w) ** 2)

        opti.minimize(cost)
        opti.solver("ipopt", {"expand": True},
                    {"max_iter": 500, "print_level": 0, "acceptable_tol": 1e-2,
                     "acceptable_obj_change_tol": 1e-3})
        self.opti = opti

    def compute_safe_velocity(self, current_state: Odometry, global_path: List[Point],
                              neighbors: List[Odometry], static_points: List[Point]) -> Twist:
        goal = global_path[-1]
        if math.hypot(goal[0] - current_state.x, goal[1] - current_state.y) < 0.1:
            return Twist(0.0, 0.0)   # arrived

        target = self.get_lookahead_point(current_state, global_path, lookahead_distance=0.8)
        self.opti.set_value(self.P_start, [current_state.x, current_state.y, current_state.theta])
        self.opti.set_value(self.P_ref, target)

        # Predicted neighbour paths; unused slots are put far away so they have no effect
        robots = np.full((2 * self.max_robots, self.N), 9999.0)
        for i, prediction in enumerate(self.predictor.predict_trajectory(neighbors)[:self.max_robots]):
            robots[2 * i:2 * i + 2, :] = prediction.expected_path
        self.opti.set_value(self.P_robots, robots)

        # Only the first lidar point is used (the closest obstacle surface point)
        static = static_points[0] if static_points else (9999.0, 9999.0)
        self.opti.set_value(self.P_static, static)

        # Starting guess: last solution for the commands, current pose for the states
        # (without it the solver starts all states at (0, 0), which can be inside an obstacle)
        self.opti.set_initial(self.U, self.u_prev)
        self.opti.set_initial(self.X, np.tile([[current_state.x], [current_state.y], [current_state.theta]],
                                              (1, self.N + 1)))
        self.opti.set_initial(self.Slack, 0.0)

        try:
            u = self.opti.solve().value(self.U)
        except RuntimeError:
            print(f"[MPC {self.robot_id}] solve failed: {self.opti.debug.return_status()}")
            return Twist(self.u_prev[0, 0], self.u_prev[1, 0])   # keep the previous plan

        # Shift the solution by one step to use it as the next starting guess
        self.u_prev[:, :-1] = u[:, 1:]
        self.u_prev[:, -1] = u[:, -1]
        return Twist(u[0, 0], u[1, 0])
