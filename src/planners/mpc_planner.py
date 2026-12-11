import casadi as ca
import numpy as np
from typing import List, Tuple
import math

from src.planners.base_planner import BasePlanner
from src.simulator.state import Odometry, Twist
from src.prediction.neighbor_predictor import NeighborPredictor

class MpcPlanner(BasePlanner):
    def __init__(self, robot_id: int, dt: float = 0.1):# change later
        super().__init__(robot_id)
        
        self.N = 15         
        self.dt = 0.1             
        
        self.predictor = NeighborPredictor(self.N, self.dt)
        
        self.v_max = 0.6            
        self.v_min = 0       
        self.w_max = 1.2            
        self.w_min = -1.2           
        self.robot_radius = 0.17    
        
        self.d_safe_dyn = (self.robot_radius)*2 + 0.1
        self.d_safe_static = self.robot_radius + 0.1   # distance to an obstacle surface point
        
        self.max_static_obs = 5  # 0 = ignore static obstacles (faster)
        self.max_dyn_obs = 3      
        
        self.Q_xy = 5.0            
        self.Q_theta = 0.1         
        self.R_v = 0.1              
        self.R_w = 0.1              
        self.S_v = 0.1              
        self.S_w = 0.1
        
        self.slack_weight = 1.0e6
        
        # Stuck recovery: when the MPC has not moved for 1 s, turn right slowly until it does
        self.stuck_limit = 25      # 1 s at the 0.04 s simulation step
        self.stuck_steps = 0       # how long the MPC has asked to stay still
        self.turn_speed = 0.3      # rad/s

        self.u_prev = np.zeros((2, self.N))
        self._setup_casadi_opti()

    def _setup_casadi_opti(self):
        self.opti = ca.Opti()
        
        self.X = self.opti.variable(3, self.N + 1)  
        self.U = self.opti.variable(2, self.N)
        # One slack per obstacle and horizon step
        self.Slack = self.opti.variable(self.max_dyn_obs, self.N)
        self.Slack_static = self.opti.variable(self.max_static_obs, self.N)
        
        self.P_start = self.opti.parameter(3)       
        self.P_ref = self.opti.parameter(2)         
        
        self.P_obs_dyn = self.opti.parameter(2 * self.max_dyn_obs, self.N) 
        self.P_obs_static = self.opti.parameter(2, self.max_static_obs) 
        
        self.opti.subject_to(self.X[:, 0] == self.P_start)
        
        cost = 0
        
        for k in range(self.N):
            x_next = self.X[0, k] + self.U[0, k] * ca.cos(self.X[2, k]) * self.dt
            y_next = self.X[1, k] + self.U[0, k] * ca.sin(self.X[2, k]) * self.dt
            theta_next = self.X[2, k] + self.U[1, k] * self.dt
            
            self.opti.subject_to(self.X[0, k+1] == x_next)
            self.opti.subject_to(self.X[1, k+1] == y_next)
            self.opti.subject_to(self.X[2, k+1] == theta_next)
            
            self.opti.subject_to(self.opti.bounded(self.v_min, self.U[0, k], self.v_max))
            self.opti.subject_to(self.opti.bounded(self.w_min, self.U[1, k], self.w_max))
            
            for i in range(self.max_dyn_obs):
                obs_x = self.P_obs_dyn[2 * i, k]      
                obs_y = self.P_obs_dyn[2 * i + 1, k]  
                
                dist_sq_dyn = (self.X[0, k+1] - obs_x)**2 + (self.X[1, k+1] - obs_y)**2
                self.opti.subject_to(self.Slack[i, k] >= 0)
                self.opti.subject_to(dist_sq_dyn + self.Slack[i, k] >= self.d_safe_dyn**2)
                cost += self.slack_weight * (self.Slack[i, k]**2)
            
            for i in range(self.max_static_obs):
                dist_sq_static = (self.X[0, k+1] - self.P_obs_static[0, i])**2 + (self.X[1, k+1] - self.P_obs_static[1, i])**2
                self.opti.subject_to(self.Slack_static[i, k] >= 0)
                self.opti.subject_to(dist_sq_static + self.Slack_static[i, k] >= self.d_safe_static**2)
                cost += self.slack_weight * (self.Slack_static[i, k]**2)
            
            cost += self.Q_xy * ((self.X[0, k+1] - self.P_ref[0])**2 + (self.X[1, k+1] - self.P_ref[1])**2)
            cost += self.R_v * (self.U[0, k]**2) + self.R_w * (self.U[1, k]**2)
            
            if k < self.N - 1:
                cost += self.S_v * ((self.U[0, k+1] - self.U[0, k])**2)
                cost += self.S_w * ((self.U[1, k+1] - self.U[1, k])**2)
                
        self.opti.minimize(cost)
        
        p_opts = {"expand": True}
        s_opts = {"max_iter": 500, "print_level": 0, "acceptable_tol": 1e-2, "acceptable_obj_change_tol": 1e-3}
        self.opti.solver("ipopt", p_opts, s_opts)

    def turn_if_stuck(self, cmd: Twist) -> Twist:
        """Keep the MPC command, unless it has stayed still for too long: then turn right slowly."""
        still = abs(cmd.linear_x) < 0.05 and abs(cmd.angular_z) < 0.1
        self.stuck_steps = self.stuck_steps + 1 if still else 0
        if self.stuck_steps > self.stuck_limit:
            return Twist(0.0, -self.turn_speed)
        return cmd

    def compute_safe_velocity(
        self,
        current_state: Odometry,
        global_path: List[Tuple[float, float]],
        neighbors: List[Odometry],
        static_points: List[Tuple[float, float]],
    ) -> Twist:
        self.predicted_path = [[], []]   # cleared so a failed solve never shows an old path

        carrot_x, carrot_y = self.get_lookahead_point(
            current_state, global_path, lookahead_distance=0.8
        )
        final_x, final_y = global_path[-1]
        if math.hypot(final_x - current_state.x, final_y - current_state.y) < 0.1:
            return Twist(0.0, 0.0)

        self.opti.set_value(self.P_start, [current_state.x, current_state.y, current_state.theta])
        self.opti.set_value(self.P_ref, [carrot_x, carrot_y])
        
        predicted_neighbors = self.predictor.predict_trajectory(neighbors)
        dyn_matrix = np.full((2 * self.max_dyn_obs, self.N), 9999.0)
        num_dyn_to_process = min(len(predicted_neighbors), self.max_dyn_obs)
        
        for i in range(num_dyn_to_process):
            dyn_matrix[2*i : 2*i+2, :] = predicted_neighbors[i].expected_path
            
        self.opti.set_value(self.P_obs_dyn, dyn_matrix)
            
        # Closest obstacle surface points; unused slots are put far away so they have no effect
        position = (current_state.x, current_state.y)
        closest = sorted(static_points, key=lambda point: math.dist(point, position))
        static_matrix = np.full((2, self.max_static_obs), 9999.0)
        for i, point in enumerate(closest[:self.max_static_obs]):
            static_matrix[:, i] = point

        self.opti.set_value(self.P_obs_static, static_matrix)
        # Starting guess: last solution for the commands, current pose for the states
        # (without it the solver starts all states at (0, 0))
        self.opti.set_initial(self.U, self.u_prev)
        self.opti.set_initial(self.X, np.tile([[current_state.x], [current_state.y], [current_state.theta]],
                                              (1, self.N + 1)))
        self.opti.set_initial(self.Slack, 0.0)
        self.opti.set_initial(self.Slack_static, 0.0)
        
        try:
            sol = self.opti.solve()
            u_opt = sol.value(self.U)
            self.predicted_path = sol.value(self.X)[:2]   # x and y rows
            
            self.u_prev[:, :-1] = u_opt[:, 1:]
            self.u_prev[:, -1] = u_opt[:, -1]
            
            return self.turn_if_stuck(Twist(linear_x=float(u_opt[0, 0]), angular_z=float(u_opt[1, 0])))
            
        except Exception as e:
            print(f"[MPC {self.robot_id}] solve failed: {e}")
            print("status:", self.opti.debug.return_status())
            # fa    llback: use the last iterate, or the shifted previous plan
            return self.turn_if_stuck(Twist(float(self.u_prev[0, 0]), float(self.u_prev[1, 0])))