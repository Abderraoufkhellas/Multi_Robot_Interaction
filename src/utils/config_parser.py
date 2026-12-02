import json
from typing import Tuple, Dict, Any
from src.simulator.world import World
from src.simulator.robot import DifferentialRobot
from src.simulator.obstacle import CircularObstacle
from src.mapping.occupancy_grid import build_map, inflate
from src.planners.astar_planner import AStarPlanner
from src.planners.go_to_goal import GoToGoalPlanner
from src.planners.orca_planner import OrcaPlanner
from src.planners.mpc_planner import MpcPlanner

ROBOT_CLASSES = {"DifferentialRobot": DifferentialRobot}

# --- ADDED MPC TO THE DICTIONARY ---
PLANNER_CLASSES = {
    "AStarPlanner": AStarPlanner,
    "GoToGoalPlanner": GoToGoalPlanner,
    "OrcaPlanner": OrcaPlanner,
    "MpcPlanner": MpcPlanner  
}

def setup_simulation(filepath: str) -> Tuple[World, Dict[int, Tuple[float, float]], dict]:
    with open(filepath, 'r') as f:
        data = json.load(f)
        
    sim_config = data.get("simulation", {"dt": 0.1, "max_time": 20.0})
    world = World(dt=sim_config["dt"])
    
    for obs in data.get('obstacles', []):
        world.add_obstacle(CircularObstacle(x=obs['x'], y=obs['y'], radius=obs['radius']))
        
    # Static map shared by all robots (the map server's job in ROS 2)
    static_map = build_map(
        room_width=sim_config.get("room_width", 6.0),
        room_height=sim_config.get("room_height", 6.0),
        resolution=sim_config.get("grid_resolution", 0.2),
        obstacles=world.obstacles,
    )

    targets = {}
    
    for r_data in data.get('robots', []):
        r_id = r_data['id']
        
        # 1. Instantiate the physical robot
        robot_class = ROBOT_CLASSES[r_data.get('type', 'DifferentialRobot')]
        robot = robot_class(
            robot_id=r_id,
            start_x=r_data['start']['x'],
            start_y=r_data['start']['y'],
            start_theta=r_data['start']['theta'],
            radius=r_data.get('radius', 0.17) # Updated default to Turtlebot 4 radius
        )
        
        # 2. Instantiate the navigation stack
        nav_config = r_data.get('navigation', {})
        global_class = PLANNER_CLASSES[nav_config.get('global', 'AStarPlanner')]
        local_class = PLANNER_CLASSES[nav_config.get('local', 'OrcaPlanner')]
        
        # 3. Mount the stack onto the robot
        if global_class is AStarPlanner:
            # Each robot gets its own costmap: obstacles grown by its radius + a safety margin
            costmap = inflate(static_map, robot.radius + sim_config.get("safety_margin", 0.15))
            global_planner = AStarPlanner(robot_id=r_id, costmap=costmap)
        else:
            global_planner = global_class(robot_id=r_id)
        robot.set_planners(
            global_planner=global_planner,
            local_planner=local_class(robot_id=r_id, dt=sim_config["dt"])
        )
        
        world.add_robot(robot)
        targets[r_id] = (r_data['target']['x'], r_data['target']['y'])
        
    return world, targets, sim_config