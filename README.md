# 2D Multi-Robot Simulator

A lightweight Python simulator for multi-robot navigation. Its structure mirrors ROS 2 and Nav2, to make it easier to move to real robots later.

Each robot plans a route around static obstacles with A*, then follows it with a local planner (MPC or ORCA) that avoids the other robots. Robots do not communicate with each other.

## Installation

Tested on Ubuntu 22.04 with Python 3.10.

1. Install the system packages. RVO2 (used by ORCA) is compiled during installation, and `python3-tk` is needed for the window.

   ```bash
   sudo apt update
   sudo apt install -y git cmake build-essential python3-dev python3-venv python3-tk
   ```

2. Get the code.

   ```bash
   git clone https://github.com/Abderraoufkhellas/Multi_Robot_Interaction.git
   cd Multi_Robot_Interaction
   ```

3. Create the virtual environment and install the Python packages.

   ```bash
   python3 -m venv venv
   source venv/bin/activate
   pip install --upgrade pip setuptools wheel Cython
   pip install --no-build-isolation -r requirements.txt
   ```

   `--no-build-isolation` is required: RVO2 needs Cython to build but does not declare it.


## Running

```bash
python main.py
```

Press `q` or `Esc`, or close the window, to stop.

At the top of `main.py`:
- `SHOW_VISUAL`: set it to `False` to run without the window.
- `scenario_file`: the scenario to run. The CSV name is set separately, near the end of `main()`.



### Results

Each run saves a CSV in `logs/` with each robot's status, time to goal, path length and smallest distance to another robot.

## Scenarios

Scenarios are JSON files in `configs/`:

```json
{
  "simulation": { "dt": 0.04, "max_time": 30.0, "grid_resolution": 0.05 },
  "obstacles": [ { "x": 0.5, "y": 0.0, "radius": 0.15 } ],
  "robots": [
    {
      "id": 1,
      "type": "DifferentialRobot",
      "radius": 0.17,
      "start": { "x": 2.0, "y": 0.0, "theta": 3.1416 },
      "target": { "x": -2.0, "y": 0.0 },
      "navigation": { "global": "AStarPlanner", "local": "MpcPlanner" }
    }
  ]
}
```

Units are metres, seconds and radians. `navigation.local` can be `MpcPlanner` or `OrcaPlanner`.

Optional `simulation` settings:

| Setting | Default | Meaning |
|---|---|---|
| `grid_resolution` | 0.2 | A* cell size. Use 0.05 with small obstacles, which a coarse grid can miss |
| `safety_margin` | 0.15 | Extra distance A* keeps from obstacles, on top of the robot radius |
| `room_width`, `room_height` | 6.0 | Map size, centred on (0, 0) |

## How it works

At every step, each robot senses, plans and computes a command. Then all robots move at the same time.

1. **Sensing** (`World.get_lidar_scan`): gives the state of the robots within 3 m, and the closest surface point of each obstacle in range.
2. **Global path** (`AStarPlanner`): runs A* on a grid where obstacles are inflated, straightens the result, then places a point about every 0.2 m. It is only recomputed when the target changes.
3. **Local planning**: follows a lookahead point on that path while avoiding collisions.

### MPC

The MPC predicts the robot's motion over a short horizon, picks the cheapest sequence of commands, applies the first one, and starts again at the next step. It is solved with CasADi and IPOPT.

- **Other robots:** predicted at constant speed and turn rate.
- **Safety distances:** soft constraints with a very high penalty, so the problem stays solvable when a robot gets too close.
- **No reversing:** the speed cannot be negative.
- **Stuck recovery:** if the MPC asks to stay still for 1 s before reaching the goal, the robot turns right slowly until the MPC asks to move again.

Main settings, in `MpcPlanner.__init__`:

| Setting | Meaning |
|---|---|
| `N`, `dt` | Number of predicted steps and time between them. The horizon is `N * dt` |
| `max_dyn_obs`, `max_static_obs` | How many robots and obstacles are considered. Fewer is faster |
| `Q_xy`, `R_*`, `S_*` | Cost weights: reaching the target, small commands, smooth commands |
| `stuck_limit`, `turn_speed` | Steps to wait before turning (25 = 1 s at `dt` 0.04), and turning speed |

## Project structure

```
main.py             Simulation loop
configs/            Scenarios
src/
  simulator/        World, robots, sensing, collisions, display
  mapping/          Occupancy grid and obstacle inflation
  planners/         A*, MPC, ORCA and go-to-goal
  prediction/       Prediction of the other robots' motion
  utils/            Scenario loading and CSV logging
```

