from typing import List

from pathfinding.core.diagonal_movement import DiagonalMovement
from pathfinding.core.grid import Grid
from pathfinding.finder.a_star import AStarFinder

from src.mapping.occupancy_grid import FREE, OccupancyGrid, Point
from src.planners.base_planner import BasePlanner


class AStarPlanner(BasePlanner):
    """Global planner: A* on an inflated occupancy grid, like Nav2's planner server.

    On a real robot, this whole class is replaced by a call to Nav2 (BasicNavigator.getPath).
    """

    def __init__(self, robot_id: int, costmap: OccupancyGrid):
        super().__init__(robot_id)
        self.costmap = costmap   # already inflated for this robot
        # diagonal moves allowed, but never squeezing between two blocked cells
        self.finder = AStarFinder(diagonal_movement=DiagonalMovement.only_when_no_obstacle)

    def plan(self, start: Point, goal: Point) -> List[Point]:
        # the library wants 1 = walkable, 0 = blocked
        walkable = (self.costmap.data == FREE).astype(int)
        grid = Grid(matrix=walkable)

        start_col, start_row = self.costmap.world_to_map(start)
        goal_col, goal_row = self.costmap.world_to_map(goal)
        nodes, _ = self.finder.find_path(grid.node(start_col, start_row),
                                         grid.node(goal_col, goal_row), grid)

        path = [self.costmap.map_to_world(n.x, n.y) for n in nodes]
        path[0] = start   # exact start and goal instead of the snapped grid points
        path[-1] = goal
        return path
